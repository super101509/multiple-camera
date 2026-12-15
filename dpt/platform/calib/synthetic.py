"""Synthetic calibration sessions with known X, Y and board poses (README sections 5 and 9).

No recordings exist yet, so the joint BA of M0.3 is tested on synthetic data: README section 9
asks for the "joint BA with bootstrap tested on recorded sample data" before the hardware
arrives; until recordings exist that test runs on sessions generated here instead.

A scene fixes the truth: ``X = T_E_W`` (default: the nominal D405 mount of
``hardware/so101/mount_d405.yaml`` perturbed by a known twist, est.), ``Y = T_G_B`` (G placed
as in README section 5: about 1 m from the workspace, pitched down 25 deg, optical axis 60
deg in azimuth from ``+x_B``; est.), the anchor board on a 30 deg wedge on the table facing G
and the flag board on the gripper (both est.). A session samples robot poses:

* W poses: look-at IK (:func:`dpt.platform.reach.sample_view_poses`) from 0.17-0.32 m and
  35-90 deg elevation at random points of the anchor board;
* G poses: joint angles uniform inside the limits (0.1 rad margin) with E in a box in front
  of the robot and the flag facing G;

then keeps the corners that are in the image (10 px margin), in front of the board face
(incidence <= 60 deg), inside a depth range and at least ``min_square_px`` apart (a crude
detectability model, est.). Self-occlusion by the arm is not modelled. Both cameras are
recorded at every pose, so some poses carry a W and a G view (they share the pose's joint
error). Corner noise is isotropic Gaussian (0.3 px, est.); optional outliers displace a
fraction of corners by 5-40 px (est.); optional joint errors model FK error:
``q_recorded = q_physical - delta_q - n_i`` with a constant pitch-joint offset ``delta_q``
(the BA's optional ``Delta q``, README section 5) and per-pose noise ``n_i``; optional bad
poses add a large error to one recorded joint (a sync or logging fault).

Intrinsics (UNVERIFIED vendor fields of view): W = D405 colour 848 x 480 at about 87 x 58
deg; G = D435i colour 1920 x 1080 at about 69 x 42 deg (README section 5).
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import lru_cache

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import exp_se3, exp_so3, inv_se3, make_pose, transform_points
from dpt.platform import reach
from dpt.platform.calib.boards import ANCHOR_BOARD, FLAG_BOARD, BoardSpec
from dpt.platform.calib.data import GA, GF, WA, BoardView, CalibData
from dpt.platform.so101 import SO101, default_so101, load_hand_eye

F64 = NDArray[np.float64]
BoolArray = NDArray[np.bool_]

# README section 5 (UNVERIFIED vendor figures): D405 RGB-D 848x480, about 87 x 58 deg;
# D435i RGB 1920x1080, about 69 x 42 deg.
CAMERA_W_D405 = PinholeCamera.from_fov(848, 480, 87.0, 58.0)
CAMERA_G_D435I = PinholeCamera.from_fov(1920, 1080, 69.0, 42.0)

# Known offset of the synthetic true X from the nominal mount (est.; larger than the 0.5 mm /
# 0.5 deg assembly tolerance guessed in mount_d405.yaml so tests cannot pass by accident).
X_OFFSET_TWIST = np.array([0.0015, -0.0010, 0.0020, *np.deg2rad([0.4, -0.3, 0.5])])


def look_at_pose(eye: ArrayLike, target: ArrayLike, up: ArrayLike = (0.0, 0.0, 1.0)) -> F64:
    """``T_B_cam`` of an OpenCV optical frame at ``eye`` looking at ``target`` (z forward,
    x right, y down with respect to ``up``)."""
    eye = np.asarray(eye, dtype=np.float64)
    z = np.asarray(target, dtype=np.float64) - eye
    z /= np.linalg.norm(z)
    x = np.cross(-np.asarray(up, dtype=np.float64), z)
    if np.linalg.norm(x) < 1e-9:
        raise ValueError("viewing direction parallel to up")
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return make_pose(np.column_stack([x, y, z]), eye)


@dataclass(frozen=True)
class GPlacement:
    """Global-camera placement (README section 5 placement rule; est.)."""

    distance_m: float = 1.0
    azimuth_deg: float = 60.0  # direction of the optical axis, from +x_B, CCW about +z_B
    pitch_down_deg: float = 25.0
    target_B: tuple[float, float, float] = (0.25, 0.0, 0.10)

    def T_B_G(self) -> F64:
        az, el = np.deg2rad(self.azimuth_deg), np.deg2rad(self.pitch_down_deg)
        d = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)])
        target = np.asarray(self.target_B, dtype=np.float64)
        return look_at_pose(target - self.distance_m * d, target)


def anchor_on_wedge(
    board: BoardSpec, centre_B: ArrayLike, toward_B: ArrayLike, tilt_deg: float, yaw: float = 0.0
) -> F64:
    """``T_B_anchor`` of a board lying on the table, tilted by ``tilt_deg`` about a horizontal
    axis so that its printed face turns toward ``toward_B`` (e.g. the G centre); ``yaw``
    rotates it about its own normal. The board z axis points into the board (OpenCV)."""
    c = np.asarray(centre_B, dtype=np.float64)
    h = np.asarray(toward_B, dtype=np.float64)[:2] - c[:2]
    h = np.array([h[0], h[1], 0.0]) / np.linalg.norm(h)
    a = np.deg2rad(tilt_deg)
    front = np.cos(a) * np.array([0.0, 0.0, 1.0]) + np.sin(a) * h
    z = -front
    x = np.cross(np.array([0.0, 0.0, 1.0]), h)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.column_stack([x, y, z]) @ exp_so3(np.array([0.0, 0.0, yaw]))
    return make_pose(R, c - R @ board.centre)


def flag_on_gripper(
    board: BoardSpec, centre_E: ArrayLike = (0.0, 0.035, -0.05), roll: float = 0.0
) -> F64:
    """``T_E_flag``: flag centred at ``centre_E`` with its printed face along ``+y_E`` (the
    side opposite the wrist camera, whose centre is at y_E = -0.07 m). Est."""
    R = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]]) @ exp_so3(
        np.array([0.0, 0.0, roll])
    )
    return make_pose(R, np.asarray(centre_E, dtype=np.float64) - R @ board.centre)


@dataclass(frozen=True)
class SyntheticScene:
    """Ground truth of a synthetic session (all poses 4 x 4, SI units)."""

    X: F64  # T_E_W
    Y: F64  # T_G_B
    T_B_anchor: F64
    T_E_flag: F64
    camera_W: PinholeCamera = CAMERA_W_D405
    camera_G: PinholeCamera = CAMERA_G_D435I
    anchor: BoardSpec = ANCHOR_BOARD
    flag: BoardSpec = FLAG_BOARD

    @property
    def T_G_anchor(self) -> F64:
        return self.Y @ self.T_B_anchor


def default_scene(
    g: GPlacement | None = None,
    *,
    X: ArrayLike | None = None,
    anchor_centre_B: ArrayLike = (0.22, 0.14, 0.03),
    anchor_tilt_deg: float = 30.0,
    anchor_yaw: float = 0.0,
    flag_centre_E: ArrayLike = (0.0, 0.035, -0.05),
    flag_roll: float = 0.0,
) -> SyntheticScene:
    """The default synthetic scene (every number est.)."""
    g = GPlacement() if g is None else g
    T_B_G = g.T_B_G()
    Xt = load_hand_eye() @ exp_se3(X_OFFSET_TWIST) if X is None else np.asarray(X, np.float64)
    return SyntheticScene(
        X=Xt,
        Y=inv_se3(T_B_G),
        T_B_anchor=anchor_on_wedge(
            ANCHOR_BOARD, anchor_centre_B, T_B_G[:3, 3], anchor_tilt_deg, anchor_yaw
        ),
        T_E_flag=flag_on_gripper(FLAG_BOARD, flag_centre_E, flag_roll),
    )


def random_scene(rng: np.random.Generator, *, X: ArrayLike | None = None) -> SyntheticScene:
    """A new board placement and G placement around the defaults (for independent
    re-calibrations, README section 5: "new board placements and poses"). Est."""
    g = GPlacement(
        distance_m=rng.uniform(0.8, 1.2),
        azimuth_deg=rng.uniform(45.0, 75.0),
        pitch_down_deg=rng.uniform(20.0, 32.0),
    )
    return default_scene(
        g,
        X=X,
        anchor_centre_B=(rng.uniform(0.19, 0.25), rng.uniform(0.10, 0.17), 0.03),
        anchor_tilt_deg=rng.uniform(20.0, 35.0),
        anchor_yaw=rng.uniform(-0.3, 0.3),
        flag_centre_E=(rng.uniform(-0.01, 0.01), 0.035, rng.uniform(-0.06, -0.04)),
        flag_roll=rng.uniform(-0.3, 0.3),
    )


@dataclass(frozen=True)
class SyntheticConfig:
    """Session settings (every default est.; README section 5 G0-lite asks for >= 20 W and
    >= 12 G flag views, the full calibration for 25-40 W and 15-25 G views)."""

    n_w: int = 36  # poses sampled for a W view of the anchor
    n_g: int = 24  # poses sampled for a G view of the flag
    n_g_anchor: int = 3  # static G frames of the anchor
    simultaneous: bool = True  # record both cameras at every pose
    sigma_W_px: float = 0.3
    sigma_G_px: float = 0.3
    outlier_rate: float = 0.0  # fraction of corners displaced
    outlier_px: tuple[float, float] = (5.0, 40.0)
    sigma_q_rad: float = 0.0  # per-pose joint noise of the recorded q (all joints)
    delta_q_rad: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    n_bad_poses: int = 0
    bad_pose_rad: float = float(np.deg2rad(3.0))
    w_distance: tuple[float, float] = (0.17, 0.32)
    w_elevation_deg: tuple[float, float] = (35.0, 90.0)
    w_azimuth_rel_deg: tuple[float, float] = (-120.0, 120.0)
    max_incidence_deg: float = 60.0
    margin_px: float = 10.0
    min_corners: int = 8
    min_square_px: float = 8.0
    w_depth_range: tuple[float, float] = (0.07, 0.6)
    g_depth_range: tuple[float, float] = (0.2, 3.0)
    e_box: tuple[tuple[float, float], ...] = ((0.05, 0.45), (-0.30, 0.30), (0.04, 0.45))
    min_height: float = 0.02
    joint_margin: float = 0.1
    max_rounds: int = 20


@dataclass(frozen=True)
class SyntheticTruth:
    """What generated a :class:`CalibData` (never an input of the calibration)."""

    scene: SyntheticScene
    q_physical: F64  # (N, 5) configuration the images were rendered at
    delta_q: F64  # (5,) constant offset: q_recorded = q_physical - delta_q - noise
    joint_noise: F64  # (N, 5)
    sampled_for: tuple[str, ...]  # "W" or "G" per pose
    bad_poses: NDArray[np.int64]
    outliers: tuple[BoolArray, ...]  # per view, True where a corner was displaced
    uv_true: tuple[F64, ...]  # per view, noise-free pixels


def visible_corners(
    T_cam_board: ArrayLike,
    board: BoardSpec,
    camera: PinholeCamera,
    *,
    margin_px: float,
    max_incidence_deg: float,
    depth_range: tuple[float, float],
    min_square_px: float,
) -> tuple[BoolArray, F64]:
    """Visibility of every board corner in every view and its pixel, ``(V, K)``, ``(V, K, 2)``.

    A corner counts if it lies in the depth range and inside the image with the margin, the
    camera sees the printed face at an incidence angle (between the viewing ray and the board
    normal) of at most ``max_incidence_deg``, and neighbouring corners are at least
    ``min_square_px`` apart in the image.
    """
    T = np.asarray(T_cam_board, dtype=np.float64).reshape(-1, 4, 4)
    obj = board.corners
    R = T[:, :3, :3]
    p = np.einsum("vij,kj->vki", R, obj) + T[:, None, :3, 3]
    z = p[..., 2]
    ok = (z > depth_range[0]) & (z < depth_range[1])
    zs = np.where(ok, z, 1.0)
    ps = np.concatenate([p[..., :2], zs[..., None]], axis=-1)
    uv = camera.project(ps)
    ok &= camera.in_image(uv, margin_px)
    ray = ps / np.linalg.norm(ps, axis=-1, keepdims=True)
    cos_inc = np.einsum("vki,vi->vk", ray, R[:, :, 2])
    ok &= cos_inc >= np.cos(np.deg2rad(max_incidence_deg))
    s = board.square_m
    for axis in (0, 1):
        q = ps + s * R[:, None, :, axis]
        qz = np.where(q[..., 2] > 1e-6, q[..., 2], 1e-6)
        q = np.concatenate([q[..., :2], qz[..., None]], axis=-1)
        ok &= np.linalg.norm(camera.project(q) - uv, axis=-1) >= min_square_px
    return ok, np.where(ok[..., None], uv, np.nan)


@lru_cache(maxsize=8)
def _robot_with_X(X_bytes: bytes) -> SO101:
    return default_so101().with_hand_eye(np.frombuffer(X_bytes, dtype=np.float64).reshape(4, 4))


def robot_for(X: ArrayLike) -> SO101:
    """The pinned SO-101 with a given hand-eye ``X`` (cached, so seed libraries are reused)."""
    return _robot_with_X(np.ascontiguousarray(X, dtype=np.float64).tobytes())


def _arm_above(robot: SO101, q: F64, X: F64, min_height: float) -> BoolArray:
    T_BE, frames = robot.chain.fk_frames(q)
    ok = np.all(frames[..., 2, 3] >= min_height, axis=-1)
    ok &= T_BE[..., 2, 3] >= min_height
    ok &= (T_BE @ X)[..., 2, 3] >= min_height
    return ok


def _sample_w_poses(
    robot: SO101, scene: SyntheticScene, cfg: SyntheticConfig, rng: np.random.Generator
) -> F64:
    """Look-at poses whose W image shows at least ``min_corners`` anchor corners."""
    view_cfg = reach.ViewSampling(
        distance=cfg.w_distance,
        elevation_deg=cfg.w_elevation_deg,
        azimuth_rel_deg=cfg.w_azimuth_rel_deg,
        depth_range=cfg.w_depth_range,
        min_height=cfg.min_height,
    )
    w, h = scene.anchor.size_m
    found: list[F64] = []
    n_found = 0
    for _ in range(cfg.max_rounds):
        m = 2 * (cfg.n_w - n_found) + 4
        local = np.column_stack(
            [rng.uniform(0.2 * w, 0.8 * w, m), rng.uniform(0.2 * h, 0.8 * h, m), np.zeros(m)]
        )
        aims = transform_points(scene.T_B_anchor, local)
        vp = reach.sample_view_poses(robot, aims, rng, config=view_cfg, camera=scene.camera_W)
        q = vp.q[vp.success]
        if len(q) == 0:
            continue
        q = q[_arm_above(robot, q, scene.X, cfg.min_height)]
        T_W_anchor = inv_se3(robot.fk(q) @ scene.X) @ scene.T_B_anchor
        vis, _ = _visible(T_W_anchor, scene.anchor, scene.camera_W, cfg, "W")
        q = q[vis.sum(1) >= cfg.min_corners]
        found.append(q)
        n_found += len(q)
        if n_found >= cfg.n_w:
            break
    q = np.concatenate(found) if found else np.zeros((0, 5))
    if len(q) < cfg.n_w:
        raise RuntimeError(f"found only {len(q)} of {cfg.n_w} W poses on the anchor board")
    return q[: cfg.n_w]


def _flag_corners_above(scene: SyntheticScene, T_BE: F64, min_height: float) -> BoolArray:
    p = transform_points((T_BE @ scene.T_E_flag)[:, None], scene.flag.corners[None])
    return np.all(p[..., 2] >= min_height, axis=-1)


def _sample_g_poses(
    robot: SO101, scene: SyntheticScene, cfg: SyntheticConfig, rng: np.random.Generator
) -> F64:
    """Random in-limit poses with E in the box and the flag visible to G."""
    box = np.asarray(cfg.e_box, dtype=np.float64)
    found: list[F64] = []
    n_found = 0
    for _ in range(cfg.max_rounds):
        q = robot.sample_q(4000, rng, margin=cfg.joint_margin)
        T_BE = robot.fk(q)
        e = T_BE[:, :3, 3]
        ok = np.all((e >= box[:, 0]) & (e <= box[:, 1]), axis=1)
        ok &= _arm_above(robot, q, scene.X, cfg.min_height)
        ok &= _flag_corners_above(scene, T_BE, cfg.min_height)
        q, T_BE = q[ok], T_BE[ok]
        vis, _ = _visible(scene.Y @ T_BE @ scene.T_E_flag, scene.flag, scene.camera_G, cfg, "G")
        q = q[vis.sum(1) >= cfg.min_corners]
        found.append(q)
        n_found += len(q)
        if n_found >= cfg.n_g:
            break
    q = np.concatenate(found) if found else np.zeros((0, 5))
    if len(q) < cfg.n_g:
        raise RuntimeError(f"found only {len(q)} of {cfg.n_g} G poses that show the flag")
    return q[: cfg.n_g]


def _visible(
    T: F64, board: BoardSpec, camera: PinholeCamera, cfg: SyntheticConfig, cam: str
) -> tuple[BoolArray, F64]:
    return visible_corners(
        T,
        board,
        camera,
        margin_px=cfg.margin_px,
        max_incidence_deg=cfg.max_incidence_deg,
        depth_range=cfg.w_depth_range if cam == "W" else cfg.g_depth_range,
        min_square_px=cfg.min_square_px,
    )


def _noisy(
    uv: F64, sigma: float, cfg: SyntheticConfig, rng: np.random.Generator
) -> tuple[F64, BoolArray]:
    out = uv + rng.normal(0.0, sigma, uv.shape)
    bad = rng.uniform(size=len(uv)) < cfg.outlier_rate
    if bad.any():
        mag = rng.uniform(*cfg.outlier_px, bad.sum())
        ang = rng.uniform(0.0, 2.0 * np.pi, bad.sum())
        out[bad] += mag[:, None] * np.column_stack([np.cos(ang), np.sin(ang)])
    return out, bad


def generate_synthetic(
    scene: SyntheticScene | None = None,
    config: SyntheticConfig | None = None,
    rng: np.random.Generator | int = 0,
) -> tuple[CalibData, SyntheticTruth]:
    """Sample one synthetic calibration session (see the module docstring)."""
    scene = default_scene() if scene is None else scene
    cfg = SyntheticConfig() if config is None else config
    rng = np.random.default_rng(rng) if not isinstance(rng, np.random.Generator) else rng
    robot = robot_for(scene.X)
    q_w = _sample_w_poses(robot, scene, cfg, rng)
    q_g = _sample_g_poses(robot, scene, cfg, rng)
    q_phys = np.concatenate([q_w, q_g])
    sampled_for = ("W",) * len(q_w) + ("G",) * len(q_g)
    n = len(q_phys)

    T_BE = robot.fk(q_phys)
    vis_w, uv_w = _visible(
        inv_se3(T_BE @ scene.X) @ scene.T_B_anchor, scene.anchor, scene.camera_W, cfg, "W"
    )
    vis_g, uv_g = _visible(scene.Y @ T_BE @ scene.T_E_flag, scene.flag, scene.camera_G, cfg, "G")
    vis_ga, uv_ga = _visible(scene.T_G_anchor, scene.anchor, scene.camera_G, cfg, "G")
    if vis_ga[0].sum() < cfg.min_corners and cfg.n_g_anchor > 0:
        raise RuntimeError("G does not see enough of the anchor board in this scene")

    views: list[BoardView] = []
    outliers: list[BoolArray] = []
    uv_true: list[F64] = []

    def add(kind: tuple[str, str], pose: int, mask: BoolArray, uv: F64, sigma: float) -> None:
        ids = np.flatnonzero(mask)
        meas, bad = _noisy(uv[ids], sigma, cfg, rng)
        views.append(BoardView.make(kind[0], kind[1], pose, ids, meas))
        outliers.append(bad)
        uv_true.append(uv[ids])

    for i in range(n):
        want_w = sampled_for[i] == "W" or cfg.simultaneous
        want_g = sampled_for[i] == "G" or cfg.simultaneous
        if want_w and vis_w[i].sum() >= cfg.min_corners:
            add(WA, i, vis_w[i], uv_w[i], cfg.sigma_W_px)
        if want_g and vis_g[i].sum() >= cfg.min_corners:
            add(GF, i, vis_g[i], uv_g[i], cfg.sigma_G_px)
    for _ in range(cfg.n_g_anchor):
        add(GA, -1, vis_ga[0], uv_ga[0], cfg.sigma_G_px)

    delta_q = np.asarray(cfg.delta_q_rad, dtype=np.float64)
    noise = rng.normal(0.0, cfg.sigma_q_rad, (n, 5)) if cfg.sigma_q_rad > 0 else np.zeros((n, 5))
    q_rec = q_phys - delta_q - noise
    bad_poses = np.sort(rng.choice(n, size=min(cfg.n_bad_poses, n), replace=False))
    for i in bad_poses:
        q_rec[i, rng.integers(0, 4)] += rng.choice([-1.0, 1.0]) * cfg.bad_pose_rad

    data = CalibData(
        q=q_rec,
        views=tuple(views),
        camera_W=scene.camera_W,
        camera_G=scene.camera_G,
        anchor=scene.anchor,
        flag=scene.flag,
        sigma_W_px=cfg.sigma_W_px,
        sigma_G_px=cfg.sigma_G_px,
        meta={"synthetic": True, "generator": "dpt.platform.calib.synthetic"},
    )
    truth = SyntheticTruth(
        scene=scene,
        q_physical=q_phys,
        delta_q=delta_q,
        joint_noise=noise,
        sampled_for=sampled_for,
        bad_poses=bad_poses.astype(np.int64),
        outliers=tuple(outliers),
        uv_true=tuple(uv_true),
    )
    return data, truth


def with_noise_free(data: CalibData, truth: SyntheticTruth) -> CalibData:
    """The same session with noise-free pixels and exact recorded joints (for unit tests)."""
    views = tuple(replace(v, uv=u.copy()) for v, u in zip(data.views, truth.uv_true, strict=True))
    return replace(data, q=truth.q_physical - truth.delta_q, views=views)


@dataclass(frozen=True)
class SessionSummary:
    """Counts of a session, for logs."""

    n_poses: int
    counts: dict[str, int] = field(default_factory=dict)
    corners: dict[str, int] = field(default_factory=dict)


def summarize(data: CalibData) -> SessionSummary:
    corners: dict[str, int] = {}
    for kind, name in ((WA, "W_anchor"), (GF, "G_flag"), (GA, "G_anchor")):
        corners[name] = int(sum(len(data.views[i].ids) for i in data.view_indices(kind)))
    return SessionSummary(data.n_poses, data.counts(), corners)
