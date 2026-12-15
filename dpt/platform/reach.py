"""Wrist view poses, straight-line approaches and the WP0.3 reach report (README sections 9, 11).

README section 9 (simulator specification): "The wrist starts from an IK-feasible pre-pose
with the target inside the W field of view and moves to a 0.15 m standoff, aimed at the G
estimate. Pre-poses are sampled from the reachable set ... with the real mount offset and
tilt; with the nominal mount and the plant at 0.25-0.30 m they lie 0.17-0.32 m from the
fruit (est.; 95 % within 0.25 m), mostly from above (about 88 % of reachable views look down,
est.), and the handoff distance is recorded as a factor." WP0.3 (section 11)
asks for "IK-feasible pre-poses and the reachable azimuth and elevation spread of wrist views
per layout position with the real mount"; M0.1 (section 5) repeats the check on the rig.

* :func:`evaluate_views` solves given candidate views (aim point, viewing direction,
  distance) and checks them; :func:`sample_view_poses` turns it into rejection sampling
  from the reachable set, with a default proposal or a caller-supplied one (for example
  directions drawn to give a uniform angle to the G optical axis).
* :func:`plan_approach`: the W optical centre moves on a straight line from the pre-pose to
  a standoff (default 0.15 m) on the ray from the pre-pose to the aim point (the G
  estimate) while looking at the aim point. IK is solved at a few knots on the line (default
  5, both ends included), each warm-started from the previous knot; between knots the joint
  path is a cubic Hermite spline in the path parameter with exact tangents ``dq/ds`` (from
  the implicit-function theorem on the look-at residual). The interpolated path is checked
  at the knots and at points between them (default 3 per interval) and a plan is infeasible
  if it leaves the line or the aim beyond tolerance, a joint limit or the height floor, or
  if IK fails or jumps branch at a knot. Time follows a constant Cartesian speed ``v``;
  :meth:`ApproachPlan.frames` samples it at a frame rate and :meth:`ApproachPlan.q_at` at any
  time (for example ``t - delta`` for latency). The geometry does not depend on ``v``:
  :meth:`ApproachPlan.with_speed` reuses a plan at another speed. Joint speeds are not
  limited by default; ``ApproachPlan.joint_rate`` (rad per m of path) gives the peak joint
  speed ``v * joint_rate``, and ``ApproachConfig.max_joint_speed`` turns it into a check
  (some approaches pass close to singular arm poses: at 0.10 m/s the peak joint speed was
  about 1.1 rad/s at the median and 2.5 rad/s at P99, but up to 13-17 rad/s in runs of
  2000-5000 episodes, est.).
* :func:`sample_approaches`: both steps, resampling pre-poses whose approach fails.
* ``python -m dpt.platform.reach``: the WP0.3 reach table for plant positions in front of
  the base (nominal mount; every number is an estimate until the rig exists).

Conventions (base frame B, see :mod:`dpt.platform.so101` for its axes): ``view_dir`` is the
unit vector from the W optical centre to the aim point; ``elevation = asin(-view_dir_z)``
(positive when looking down); ``azimuth = atan2(view_dir_y, view_dir_x)`` (from ``+x_B``,
counter-clockwise about ``+z_B``); ``azimuth_rel`` is the azimuth minus the bearing of the
aim point seen from the shoulder-pan axis, so 0 means looking radially outward (the camera
between the base and the fruit) and +-180 deg looking back towards the base.

Defaults of the pre-pose proposal come from this module's own reach study with the nominal
mount (est.): for 3000 aims uniform in x = 0.25-0.30 m, |y| <= 0.05 m, z = 0.05-0.25 m and a
broad proposal (distance 0.15-0.45 m, elevation -30 to 90 deg, all azimuths), accepted views
had distances P5/median/P95/max of 0.15/0.18/0.25/0.33 m (0.2 % beyond 0.30 m), elevations
P5/median/P95 of -9/35/72 deg (12 % looking up) and relative azimuths P5-P95 of -33 to 36
deg (2.8 % beyond +-60 deg, 1.0 % beyond +-90 deg). The default proposal therefore covers
0.17-0.32 m (0.17 m = the 0.15 m standoff plus a 0.02 m minimum approach), 0-90 deg and
+-90 deg. These figures are the source of the README section 9 sentence quoted above, which
said "at most about 0.30-0.40 m" before the 2026-12-15 edit: 95 % of reachable pre-poses are
within 0.25 m, 0.2 % beyond 0.30 m, none was found beyond 0.33 m, and no view at 0.35 or
0.40 m was reachable in the reach report (``python -m dpt.platform.reach``); 88 % look down.
"""

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass, field, fields, replace
from typing import TextIO

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import inv_se3, transform_points
from dpt.platform.so101 import (
    SO101,
    LookAtOptions,
    default_so101,
    look_at_residual,
    solve_look_at,
    unit,
)

F64 = NDArray[np.float64]
BoolArray = NDArray[np.bool_]

# D405 colour at 848 x 480 with the vendor field of view of about 87 x 58 deg
# (UNVERIFIED, README section 5); fx is about 447 px. Est. until M0.2.
W_CAMERA_D405 = PinholeCamera.from_fov(848, 480, 87.0, 58.0)

# Bit flags of ApproachPlan.reason.
START_OUTSIDE_LIMITS = 1
TOO_CLOSE = 2  # the aim point is not farther than the standoff from the start centre
IK_FAILED = 4  # IK did not converge at some knot
BRANCH_JUMP = 8  # a joint moved more than max_knot_step between neighbouring knots
PATH_DEVIATION = 16  # the interpolated path left the line or the aim beyond tolerance
JOINT_LIMIT = 32  # the interpolated path left the joint limits
TOO_LOW = 64  # the W centre or E went below min_height
NO_PREPOSE = 128  # sample_approaches found no pre-pose for this aim
JOINT_SPEED = 256  # a joint would exceed max_joint_speed at the plan's speed
REASONS = {
    START_OUTSIDE_LIMITS: "start outside joint limits",
    TOO_CLOSE: "aim within standoff",
    IK_FAILED: "IK failed at a knot",
    BRANCH_JUMP: "IK branch jump",
    PATH_DEVIATION: "path deviation",
    JOINT_LIMIT: "joint limit",
    TOO_LOW: "below height floor",
    NO_PREPOSE: "no pre-pose found",
    JOINT_SPEED: "joint speed",
}

# (rng, aim (m, 3), pan_xy (2,), config) -> (view_dir (m, 3) unit, distance (m,))
Proposal = Callable[[np.random.Generator, F64, F64, "ViewSampling"], tuple[F64, F64]]


def pan_axis_xy(robot: SO101) -> F64:
    """(x, y) of the shoulder-pan axis in B (0.0388, 0.0 m for the pinned URDF)."""
    _, _, origins = robot.chain.joint_axes(np.zeros(robot.n_dof))
    return origins[0, :2].copy()


def view_angles(view_dir: ArrayLike, aim: ArrayLike, pan_xy: ArrayLike) -> tuple[F64, F64, F64]:
    """``(azimuth, azimuth_rel, elevation)`` in rad of unit viewing directions (module docs)."""
    v = np.asarray(view_dir, dtype=np.float64)
    aim = np.asarray(aim, dtype=np.float64)
    az = np.arctan2(v[..., 1], v[..., 0])
    bearing = np.arctan2(aim[..., 1] - pan_xy[1], aim[..., 0] - pan_xy[0])
    rel = np.mod(az - bearing + np.pi, 2.0 * np.pi) - np.pi
    el = np.arcsin(np.clip(-v[..., 2], -1.0, 1.0))
    return az, rel, el


def direction_from_angles(azimuth: ArrayLike, elevation: ArrayLike) -> F64:
    """Unit viewing direction in B from azimuth (from +x_B) and elevation (looking down)."""
    az = np.asarray(azimuth, dtype=np.float64)
    el = np.asarray(elevation, dtype=np.float64)
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)], axis=-1)


@dataclass(frozen=True)
class ViewSampling:
    """Proposal and acceptance settings of :func:`sample_view_poses` (configurable; est.)."""

    distance: tuple[float, float] = (0.17, 0.32)  # m, W centre to aim (reach study, module doc)
    elevation_deg: tuple[float, float] = (0.0, 90.0)  # looking down ("mostly from above")
    azimuth_rel_deg: tuple[float, float] = (-90.0, 90.0)  # relative to the aim's bearing
    max_offaxis_deg: float = 0.0  # aim up to this far off the optical axis (0: centred)
    fov_margin_px: float = 20.0  # the target must project this far inside the image
    depth_range: tuple[float, float] = (0.07, 0.5)  # m, target depth in W (D405, UNVERIFIED)
    min_height: float = 0.02  # m, floor for the W centre and E in B (table at z = -0.0024 m)
    prefilter: float = 0.07  # skip candidates farther than this from every seed (heuristic)
    oversample: int = 4  # candidates per missing sample in the first round, doubled per round
    max_candidates: int = 256  # cap on candidates per aim and round
    max_rounds: int = 8
    proposal: Proposal | None = None  # None: default_proposal
    ik: LookAtOptions = field(default_factory=lambda: LookAtOptions(n_seeds=3, max_iter=12))


def default_proposal(
    rng: np.random.Generator, aim: F64, pan_xy: F64, cfg: ViewSampling
) -> tuple[F64, F64]:
    """Elevation area-uniform, relative azimuth and distance uniform in the config ranges."""
    m = len(aim)
    s_lo, s_hi = np.sin(np.deg2rad(cfg.elevation_deg[0])), np.sin(np.deg2rad(cfg.elevation_deg[1]))
    el = np.arcsin(rng.uniform(s_lo, s_hi, m))
    bearing = np.arctan2(aim[:, 1] - pan_xy[1], aim[:, 0] - pan_xy[0])
    az = bearing + np.deg2rad(rng.uniform(*cfg.azimuth_rel_deg, m))
    return direction_from_angles(az, el), rng.uniform(*cfg.distance, m)


@dataclass(frozen=True)
class ViewPoses:
    """Wrist poses, one row per sample; row ``i`` belongs to aim ``index[i]``.

    Rows without a feasible pose have ``success = False`` and NaN entries.
    """

    index: NDArray[np.int64]
    success: BoolArray
    q: F64  # (N, 5) rad
    T_B_W: F64  # (N, 4, 4)
    view_dir: F64  # (N, 3) unit, W centre -> aim, in B
    azimuth: F64  # (N,) rad
    azimuth_rel: F64  # (N,) rad
    elevation: F64  # (N,) rad, positive looking down
    aim_distance: F64  # (N,) m, W centre to the aim point
    distance: F64  # (N,) m, W centre to the target (the handoff distance at the pre-pose)
    target_px: F64  # (N, 2) target pixel in W
    target_depth: F64  # (N,) m, target z in W


def _offaxis(v: F64, max_deg: float, rng: np.random.Generator) -> F64:
    """Rotate unit vectors by a random angle up to ``max_deg`` (area-uniform in the cone)."""
    if max_deg <= 0.0:
        return v
    n = len(v)
    cos_a = 1.0 - rng.uniform(0.0, 1.0, n) * (1.0 - np.cos(np.deg2rad(max_deg)))
    sin_a = np.sqrt(np.maximum(0.0, 1.0 - cos_a**2))
    ref = np.where(np.abs(v[:, 2:3]) < 0.9, [[0.0, 0.0, 1.0]], [[1.0, 0.0, 0.0]])
    e1 = unit(np.cross(v, ref))
    e2 = np.cross(v, e1)
    phi = rng.uniform(0.0, 2.0 * np.pi, n)[:, None]
    return cos_a[:, None] * v + sin_a[:, None] * (np.cos(phi) * e1 + np.sin(phi) * e2)


def check_view(
    robot: SO101,
    q: F64,
    target: F64,
    camera: PinholeCamera,
    *,
    fov_margin_px: float,
    depth_range: tuple[float, float],
    min_height: float,
) -> tuple[BoolArray, F64, F64, F64]:
    """Target inside the image and depth range, W centre and E above the floor.

    Returns ``(ok, T_B_W, target_px, target_depth)``.
    """
    T_BE = robot.fk(q)
    T_BW = T_BE @ robot.X
    p_W = transform_points(inv_se3(T_BW), target)
    z = p_W[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = camera.project(p_W)
    ok = (z >= depth_range[0]) & (z <= depth_range[1]) & camera.in_image(uv, fov_margin_px)
    ok &= (T_BW[:, 2, 3] >= min_height) & (T_BE[:, 2, 3] >= min_height)
    return ok, T_BW, uv, z


def evaluate_views(
    robot: SO101,
    aim: ArrayLike,
    view_dir: ArrayLike,
    distance: ArrayLike,
    *,
    targets: ArrayLike | None = None,
    config: ViewSampling | None = None,
    camera: PinholeCamera = W_CAMERA_D405,
    rng: np.random.Generator | None = None,
) -> ViewPoses:
    """Solve and check candidate views, one per row (no sampling).

    The W centre is placed at ``aim - distance * view_dir`` and the optical axis points at
    the aim (rotated off-axis by up to ``config.max_offaxis_deg`` if that is positive, which
    needs ``rng``). A row succeeds if it passes the seed-library prefilter, the look-at IK
    converges inside the joint limits and ``targets`` (default: the aim points) lie in the
    image and depth range with W and E above the floor.
    """
    cfg = ViewSampling() if config is None else config
    aim = np.asarray(aim, dtype=np.float64).reshape(-1, 3)
    v = unit(np.asarray(view_dir, dtype=np.float64).reshape(-1, 3))
    dist = np.asarray(distance, dtype=np.float64).reshape(-1)
    (m,) = np.broadcast_shapes((len(aim),), (len(v),), (len(dist),))
    aim, v, dist = (
        np.broadcast_to(aim, (m, 3)),
        np.broadcast_to(v, (m, 3)),
        np.broadcast_to(dist, (m,)),
    )
    targets = aim if targets is None else np.broadcast_to(np.asarray(targets, np.float64), (m, 3))
    centre = aim - dist[:, None] * v
    if cfg.max_offaxis_deg > 0.0:
        if rng is None:
            raise ValueError("max_offaxis_deg > 0 needs an rng")
        look = centre + dist[:, None] * _offaxis(v, cfg.max_offaxis_deg, rng)
    else:
        look = aim
    out = {
        "q": np.full((m, robot.n_dof), np.nan),
        "T_B_W": np.full((m, 4, 4), np.nan),
        "target_px": np.full((m, 2), np.nan),
        "target_depth": np.full(m, np.nan),
    }
    lib = robot.seed_library(cfg.ik.library_size, cfg.ik.joint_margin)
    axis = unit(look - centre)
    if np.isfinite(cfg.prefilter):
        cand = np.flatnonzero(lib.nearest_distance(centre, axis) <= cfg.prefilter)
    else:
        cand = np.arange(m)
    success = np.zeros(m, dtype=bool)
    if cand.size:
        res = solve_look_at(robot, centre[cand], look[cand], options=cfg.ik)
        good = cand[res.success]
        if good.size:
            ok, T_BW, uv, z = check_view(
                robot,
                res.q[res.success],
                targets[good],
                camera,
                fov_margin_px=cfg.fov_margin_px,
                depth_range=cfg.depth_range,
                min_height=cfg.min_height,
            )
            rows = good[ok]
            success[rows] = True
            out["q"][rows] = res.q[res.success][ok]
            out["T_B_W"][rows] = T_BW[ok]
            out["target_px"][rows] = uv[ok]
            out["target_depth"][rows] = z[ok]
    vd = np.where(success[:, None], v, np.nan)
    az, rel, el = view_angles(vd, aim, pan_axis_xy(robot))
    return ViewPoses(
        index=np.arange(m),
        success=success,
        view_dir=vd,
        azimuth=az,
        azimuth_rel=rel,
        elevation=el,
        aim_distance=np.where(success, dist, np.nan),
        distance=np.linalg.norm(targets - out["T_B_W"][:, :3, 3], axis=1),
        **out,
    )


def sample_view_poses(
    robot: SO101,
    aim: ArrayLike,
    rng: np.random.Generator,
    n_per_aim: int = 1,
    *,
    targets: ArrayLike | None = None,
    config: ViewSampling | None = None,
    camera: PinholeCamera = W_CAMERA_D405,
) -> ViewPoses:
    """Rejection-sample IK-feasible wrist poses that look at ``aim`` (``(A, 3)`` in B).

    Candidates come from ``config.proposal`` (default :func:`default_proposal`) and are
    accepted by :func:`evaluate_views`, so accepted views are distributed like the proposal
    restricted to the reachable set (up to the IK's false-negative rate, about 2 % with the
    default screening options). ``targets`` (default: the aims; in the simulator the true
    fruit centres) must be inside the W image. Rows are ordered aim by aim, ``n_per_aim``
    each; the number of candidates per missing sample doubles every round, and aims still
    short after ``config.max_rounds`` keep ``success = False`` rows.
    """
    cfg = ViewSampling() if config is None else config
    proposal = default_proposal if cfg.proposal is None else cfg.proposal
    aim = np.atleast_2d(np.asarray(aim, dtype=np.float64))
    targets = aim if targets is None else np.atleast_2d(np.asarray(targets, dtype=np.float64))
    n_aim = len(aim)
    n = n_aim * n_per_aim
    pan_xy = pan_axis_xy(robot)
    keys = ("q", "T_B_W", "view_dir", "aim_distance", "distance", "target_px", "target_depth")
    shapes = {"q": (robot.n_dof,), "T_B_W": (4, 4), "view_dir": (3,), "target_px": (2,)}
    out = {k: np.full((n,) + shapes.get(k, ()), np.nan) for k in keys}
    filled = np.zeros(n_aim, dtype=np.int64)
    for r in range(cfg.max_rounds):
        need = n_per_aim - filled
        if not need.any():
            break
        per = np.minimum(need * cfg.oversample * 2**r, cfg.max_candidates)
        idx = np.repeat(np.arange(n_aim), np.where(need > 0, per, 0))
        v, dist = proposal(rng, aim[idx], pan_xy, cfg)
        ev = evaluate_views(
            robot, aim[idx], v, dist, targets=targets[idx], config=cfg, camera=camera, rng=rng
        )
        good = np.flatnonzero(ev.success)
        a = idx[good]  # sorted by aim because idx is
        rank = np.arange(len(a)) - np.searchsorted(a, a, side="left")
        keep = rank < need[a]
        rows = a[keep] * n_per_aim + filled[a[keep]] + rank[keep]
        for k in keys:
            out[k][rows] = getattr(ev, k)[good[keep]]
        filled += np.bincount(a[keep], minlength=n_aim)
    index = np.repeat(np.arange(n_aim), n_per_aim)
    az, rel, el = view_angles(out["view_dir"], aim[index], pan_xy)
    return ViewPoses(
        index=index,
        success=np.isfinite(out["q"][:, 0]),
        azimuth=az,
        azimuth_rel=rel,
        elevation=el,
        **out,
    )


@dataclass(frozen=True)
class ApproachConfig:
    """Settings of :func:`plan_approach` (configurable; tolerances are engineering choices)."""

    standoff: float = 0.15  # m, W centre to aim at the end (README section 9)
    n_knots: int = 5  # IK knots on the line, both ends included
    n_check: int = 3  # verification points inside every knot interval
    reaim_fraction: float = 0.25  # share of the path over which the look point moves to the aim
    tol_path_pos: float = 1e-3  # m, max distance of the interpolated W centre from the line
    tol_path_ang: float = float(np.deg2rad(0.5))  # rad, max axis error of the interpolated path
    max_knot_step: float = 0.5  # rad, max joint change between neighbouring knots
    limit_tol: float = 1e-3  # rad, tolerated overshoot of the spline beyond a joint limit
    min_height: float = 0.02  # m, floor for the W centre and E in B
    max_joint_speed: float | None = None  # rad/s at the plan's speed; None: not checked
    ik: LookAtOptions = field(default_factory=lambda: LookAtOptions(max_iter=15))


@dataclass(frozen=True)
class ApproachPlan:
    """Straight-line approaches of the W centre (batch of N); see :func:`plan_approach`."""

    feasible: BoolArray  # (N,)
    reason: NDArray[np.int64]  # (N,) bit flags (START_OUTSIDE_LIMITS, ...)
    speed: float  # m/s, Cartesian speed of the W centre
    s_knots: F64  # (K,) path parameter of the knots, 0..1
    q_knots: F64  # (N, K, 5)
    dq_ds: F64  # (N, K, 5) tangents at the knots
    start_centre: F64  # (N, 3) W centre at the pre-pose
    end_centre: F64  # (N, 3) W centre at the standoff
    look_start: F64  # (N, 3) point the pre-pose looks at (on its axis, at the aim distance)
    aim: F64  # (N, 3)
    length: F64  # (N,) m
    duration: F64  # (N,) s
    max_pos_dev: F64  # (N,) m, worst distance of the checked W centres from the line
    max_ang_dev: F64  # (N,) rad, worst axis error at the checked points
    joint_rate: F64  # (N,) rad per m of path, peak |dq/dl| over joints and checked points

    @property
    def peak_qdot(self) -> F64:
        """Peak joint speed (N,) in rad/s at the plan's speed (over the checked points)."""
        return self.speed * self.joint_rate

    def with_speed(self, speed: float, max_joint_speed: float | None = None) -> ApproachPlan:
        """The same paths at another Cartesian speed (m/s).

        The ``JOINT_SPEED`` flag is re-evaluated for the new speed against
        ``max_joint_speed`` (rad/s; None: not checked); the other flags do not depend on it.
        """
        if speed <= 0.0:
            raise ValueError("speed must be positive")
        reason = self.reason & ~JOINT_SPEED
        if max_joint_speed is not None:
            reason = np.where(
                speed * self.joint_rate > max_joint_speed, reason | JOINT_SPEED, reason
            )
        return replace(
            self,
            speed=float(speed),
            duration=self.length / speed,
            reason=reason,
            feasible=reason == 0,
        )

    def path_s(self, t: ArrayLike) -> F64:
        """Path parameter ``s(t) = clip(v t / L, 0, 1)``; ``t`` is ``(M,)`` or ``(N, M)`` s."""
        t = np.asarray(t, dtype=np.float64)
        t = np.broadcast_to(t, (len(self.length),) + t.shape[-1:])
        with np.errstate(divide="ignore", invalid="ignore"):
            s = self.speed * t / self.length[:, None]
        return np.clip(np.nan_to_num(s, nan=1.0), 0.0, 1.0)

    def _hermite(self, s: F64) -> tuple[F64, F64]:
        """Joint path and ``dq/ds`` at path parameters ``s`` (N, M)."""
        K = len(self.s_knots)
        k = np.clip(np.searchsorted(self.s_knots, s, side="right") - 1, 0, K - 2)
        h = self.s_knots[k + 1] - self.s_knots[k]
        tau = ((s - self.s_knots[k]) / h)[..., None]
        rows = np.arange(len(s))[:, None]
        q0, q1 = self.q_knots[rows, k], self.q_knots[rows, k + 1]
        m0, m1 = self.dq_ds[rows, k] * h[..., None], self.dq_ds[rows, k + 1] * h[..., None]
        t2, t3 = tau**2, tau**3
        q = (
            (2 * t3 - 3 * t2 + 1) * q0
            + (t3 - 2 * t2 + tau) * m0
            + (-2 * t3 + 3 * t2) * q1
            + (t3 - t2) * m1
        )
        dq = (
            (6 * t2 - 6 * tau) * q0
            + (3 * t2 - 4 * tau + 1) * m0
            + (-6 * t2 + 6 * tau) * q1
            + (3 * t2 - 2 * tau) * m1
        ) / h[..., None]
        return q, dq

    def q_at(self, t: ArrayLike) -> F64:
        """Joint positions ``(N, M, 5)`` at times ``t`` (``(M,)`` or ``(N, M)``, s from start).

        Before 0 the arm holds the pre-pose and after ``duration`` the standoff pose.
        """
        return self._hermite(self.path_s(t))[0]

    def qdot_at(self, t: ArrayLike) -> F64:
        """Joint velocities ``(N, M, 5)`` in rad/s (zero outside the motion)."""
        t = np.asarray(t, dtype=np.float64)
        s = self.path_s(t)
        _, dq = self._hermite(s)
        tt = np.broadcast_to(t, s.shape)
        moving = (tt >= 0.0) & (tt < self.duration[:, None])
        with np.errstate(divide="ignore", invalid="ignore"):
            ds_dt = np.where(moving, self.speed / self.length[:, None], 0.0)
        return dq * ds_dt[..., None]

    def frames(self, fps: float, n_frames: int | None = None) -> tuple[F64, F64, F64, BoolArray]:
        """Dense trajectory at a frame rate: ``(t (F,), q (N, F, 5), qdot (N, F, 5), moving)``.

        ``F`` covers the longest feasible approach (``n_frames`` overrides it); frames after
        a plan's arrival hold its standoff pose with zero velocity.
        """
        if n_frames is None:
            dur = self.duration[self.feasible] if self.feasible.any() else self.duration
            longest = float(np.nanmax(dur)) if np.isfinite(dur).any() else 0.0
            n_frames = int(np.ceil(longest * fps)) + 1
        t = np.arange(n_frames) / fps
        moving = t[None, :] < self.duration[:, None]
        return t, self.q_at(t), self.qdot_at(t), moving

    def take(self, rows: ArrayLike) -> ApproachPlan:
        """Subset of plans."""
        rows = np.asarray(rows)
        kw = {}
        for f in fields(self):
            val = getattr(self, f.name)
            kw[f.name] = val if f.name in ("speed", "s_knots") else val[rows]
        return ApproachPlan(**kw)


def _smoothstep(x: F64) -> F64:
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def _desired(s: F64, c0: F64, c1: F64, l0: F64, aim: F64, frac: float) -> tuple[F64, F64]:
    """Desired W centre and look point at path parameters ``s`` (N,) or (N, M)."""
    s = np.asarray(s, dtype=np.float64)
    w = _smoothstep(s / frac) if frac > 0.0 else (s > 0.0).astype(np.float64)
    sl = (slice(None),) + (None,) * (s.ndim - 1)
    centre = c0[sl] + s[..., None] * (c1 - c0)[sl]
    look = l0[sl] + w[..., None] * (aim - l0)[sl]
    return centre, look


def plan_approach(
    robot: SO101,
    q_start: ArrayLike,
    aim: ArrayLike,
    speed: float,
    *,
    config: ApproachConfig | None = None,
) -> ApproachPlan:
    """Plan straight-line approaches of the W optical centre from ``q_start`` (N, 5).

    The end point is ``aim - standoff * unit(aim - c0)``, on the ray from the start centre
    ``c0`` to the aim point; the look point moves from the start pose's own look point (on
    its optical axis at the aim distance) to ``aim`` over the first ``reaim_fraction`` of
    the path (smoothstep) and stays there. IK runs at ``n_knots`` points, each warm-started
    from the previous knot (one seed, ``config.ik.max_iter`` iterations). See the module
    docstring for the interpolation and checks; ``reason`` explains infeasible plans.
    """
    cfg = ApproachConfig() if config is None else config
    if speed <= 0.0:
        raise ValueError("speed must be positive")
    q_start = np.atleast_2d(np.asarray(q_start, dtype=np.float64))
    aim = np.atleast_2d(np.asarray(aim, dtype=np.float64))
    n = len(q_start)
    K = cfg.n_knots
    s_knots = np.linspace(0.0, 1.0, K)
    reason = np.zeros(n, dtype=np.int64)
    reason[~robot.within_limits(q_start, -1e-9)] |= START_OUTSIDE_LIMITS
    T0 = robot.camera_pose(q_start)
    c0, z0 = T0[:, :3, 3], T0[:, :3, 2]
    to_aim = aim - c0
    d_aim = np.linalg.norm(to_aim, axis=1)
    reason[d_aim <= cfg.standoff] |= TOO_CLOSE
    c1 = aim - cfg.standoff * to_aim / np.maximum(d_aim, 1e-12)[:, None]
    l0 = c0 + d_aim[:, None] * z0
    length = np.linalg.norm(c1 - c0, axis=1)
    geo = (c0, c1, l0, aim)

    q_knots = np.empty((n, K, robot.n_dof))
    q_knots[:, 0] = q_start
    for k in range(1, K):
        centre, look = _desired(np.full(n, s_knots[k]), *geo, cfg.reaim_fraction)
        res = solve_look_at(robot, centre, look, q_knots[:, k - 1], options=cfg.ik)
        q_knots[:, k] = res.q
        reason[~res.success] |= IK_FAILED
    steps = np.abs(np.diff(q_knots, axis=1)).max(axis=(1, 2))
    reason[steps > cfg.max_knot_step] |= BRANCH_JUMP

    # tangents at the knots: J_q dq/ds = -dr/ds (dr/ds by central differences in s)
    L, h = cfg.ik.angle_scale, 1e-6
    qf = q_knots.reshape(n * K, -1)
    s_rep = np.tile(s_knots, n)
    rep = tuple(np.repeat(a, K, axis=0) for a in geo)
    cen, lk = _desired(s_rep, *rep, cfg.reaim_fraction)
    _, Jq, _, _ = look_at_residual(robot, qf, cen, unit(lk - cen), L)
    s_p, s_m = np.minimum(s_rep + h, 1.0), np.maximum(s_rep - h, 0.0)
    cp, lp = _desired(s_p, *rep, cfg.reaim_fraction)
    cm, lm = _desired(s_m, *rep, cfg.reaim_fraction)
    rp = look_at_residual(robot, qf, cp, unit(lp - cp), L)[0]
    rm = look_at_residual(robot, qf, cm, unit(lm - cm), L)[0]
    dr_ds = (rp - rm) / (s_p - s_m)[:, None]
    JtJ = np.swapaxes(Jq, 1, 2) @ Jq + 1e-12 * np.eye(robot.n_dof)
    dq_ds = -np.linalg.solve(JtJ, np.swapaxes(Jq, 1, 2) @ dr_ds[..., None])[..., 0]

    plan = ApproachPlan(
        feasible=np.zeros(n, dtype=bool),
        reason=reason,
        speed=float(speed),
        s_knots=s_knots,
        q_knots=q_knots,
        dq_ds=dq_ds.reshape(n, K, -1),
        start_centre=c0,
        end_centre=c1,
        look_start=l0,
        aim=aim,
        length=length,
        duration=length / speed,
        max_pos_dev=np.zeros(n),
        max_ang_dev=np.zeros(n),
        joint_rate=np.zeros(n),
    )
    # verify at the knots and at n_check points inside every interval
    j = np.arange(1, cfg.n_check + 1) / (cfg.n_check + 1)
    s_chk = np.sort(np.concatenate([s_knots, (s_knots[:-1, None] + j / (K - 1)).ravel()]))
    s_all = np.broadcast_to(s_chk, (n, len(s_chk)))
    q_chk, dq_chk = plan._hermite(s_all)
    with np.errstate(divide="ignore", invalid="ignore"):
        rate = np.abs(dq_chk).max(axis=(1, 2)) / length
    T_BE = robot.fk(q_chk)
    T_BW = T_BE @ robot.X
    cen, lk = _desired(s_all, *geo, cfg.reaim_fraction)
    pos_dev = np.linalg.norm(T_BW[..., :3, 3] - cen, axis=-1).max(axis=1)
    cosang = np.einsum("nmi,nmi->nm", T_BW[..., :3, 2], unit(lk - cen))
    ang_dev = np.arccos(np.clip(cosang, -1.0, 1.0)).max(axis=1)
    reason[(pos_dev > cfg.tol_path_pos) | (ang_dev > cfg.tol_path_ang)] |= PATH_DEVIATION
    reason[~robot.within_limits(q_chk, -cfg.limit_tol).all(axis=1)] |= JOINT_LIMIT
    low = (T_BW[..., 2, 3] < cfg.min_height) | (T_BE[..., 2, 3] < cfg.min_height)
    reason[low.any(axis=1)] |= TOO_LOW
    if cfg.max_joint_speed is not None:
        reason[speed * rate > cfg.max_joint_speed] |= JOINT_SPEED
    return replace(
        plan,
        feasible=reason == 0,
        reason=reason,
        max_pos_dev=pos_dev,
        max_ang_dev=ang_dev,
        joint_rate=rate,
    )


def sample_approaches(
    robot: SO101,
    aim: ArrayLike,
    rng: np.random.Generator,
    speed: float,
    *,
    targets: ArrayLike | None = None,
    view: ViewSampling | None = None,
    approach: ApproachConfig | None = None,
    camera: PinholeCamera = W_CAMERA_D405,
    max_rounds: int = 5,
) -> tuple[ViewPoses, ApproachPlan]:
    """One pre-pose and approach per aim point, resampling pre-poses whose approach fails.

    Returns aligned ``(ViewPoses, ApproachPlan)`` with one row per aim. Rows that found no
    feasible pair after ``max_rounds`` have ``plan.feasible = False`` and keep the last
    attempt (``NO_PREPOSE`` and NaN if no pre-pose was ever found).

    Resampling biases accepted episodes towards short pre-pose distances: with the nominal
    mount one approach attempt succeeds for about 98 % of pre-poses at 0.17-0.20 m but about
    18 % at 0.29-0.32 m (est., aims at x 0.25-0.30, |y| <= 0.05, z 0.05-0.25 m); failures
    are mostly genuine (the arm's branch at the pre-pose cannot follow the line inside the
    joint limits; more IK iterations or knots did not change the rate).
    """
    view = ViewSampling() if view is None else view
    approach = ApproachConfig() if approach is None else approach
    aim = np.atleast_2d(np.asarray(aim, dtype=np.float64))
    targets = aim if targets is None else np.atleast_2d(np.asarray(targets, dtype=np.float64))
    n, K, nd = len(aim), approach.n_knots, robot.n_dof
    vp_store = {
        "index": np.arange(n),
        "success": np.zeros(n, dtype=bool),
        "q": np.full((n, nd), np.nan),
        "T_B_W": np.full((n, 4, 4), np.nan),
        "view_dir": np.full((n, 3), np.nan),
        "azimuth": np.full(n, np.nan),
        "azimuth_rel": np.full(n, np.nan),
        "elevation": np.full(n, np.nan),
        "aim_distance": np.full(n, np.nan),
        "distance": np.full(n, np.nan),
        "target_px": np.full((n, 2), np.nan),
        "target_depth": np.full(n, np.nan),
    }
    plan_store = {
        "feasible": np.zeros(n, dtype=bool),
        "reason": np.full(n, NO_PREPOSE, dtype=np.int64),
        "q_knots": np.full((n, K, nd), np.nan),
        "dq_ds": np.full((n, K, nd), np.nan),
        "start_centre": np.full((n, 3), np.nan),
        "end_centre": np.full((n, 3), np.nan),
        "look_start": np.full((n, 3), np.nan),
        "aim": aim.copy(),
        "length": np.full(n, np.nan),
        "duration": np.full(n, np.nan),
        "max_pos_dev": np.full(n, np.nan),
        "max_ang_dev": np.full(n, np.nan),
        "joint_rate": np.full(n, np.nan),
    }
    pending = np.arange(n)
    for _ in range(max_rounds):
        if pending.size == 0:
            break
        vp = sample_view_poses(
            robot, aim[pending], rng, 1, targets=targets[pending], config=view, camera=camera
        )
        ok = np.flatnonzero(vp.success)
        if ok.size == 0:
            continue
        rows = pending[ok]
        for f in fields(vp):
            if f.name != "index":
                vp_store[f.name][rows] = getattr(vp, f.name)[ok]
        plan = plan_approach(robot, vp.q[ok], aim[rows], speed, config=approach)
        for f in fields(plan):
            if f.name not in ("speed", "s_knots"):
                plan_store[f.name][rows] = getattr(plan, f.name)
        pending = pending[~plan_store["feasible"][pending]]
    return ViewPoses(**vp_store), ApproachPlan(
        speed=float(speed), s_knots=np.linspace(0.0, 1.0, K), **plan_store
    )


# ----------------------------------------------------------------------------- reach report


def _spread(deg: F64) -> str:
    if deg.size == 0:
        return "none"
    p = np.percentile(deg, [0, 5, 50, 95, 100])
    return f"{p[0]:6.1f} [{p[1]:6.1f}, {p[2]:6.1f}, {p[3]:6.1f}] {p[4]:6.1f}"


def reach_report(
    robot: SO101,
    xs: ArrayLike,
    zs: ArrayLike,
    *,
    y: float = 0.0,
    n_dirs: int = 2000,
    standoff: float = 0.15,
    elevation_deg: tuple[float, float] = (-30.0, 90.0),
    distances: tuple[float, ...] = (0.20, 0.25, 0.30, 0.35, 0.40),
    min_height: float = 0.02,
    seed: int = 0,
    out: TextIO = sys.stdout,
) -> list[dict[str, float]]:
    """Print the WP0.3 table: feasible wrist views of plant points (B) at the standoff.

    For every point ``(x, y, z)``, ``n_dirs`` viewing directions are drawn area-uniformly
    over elevations ``elevation_deg`` and uniformly over all azimuths. A direction is
    feasible at a distance if the look-at IK (default :class:`LookAtOptions`, no prefilter)
    puts the W centre at that distance with the optical axis through the point, inside the
    joint limits and with W and E above ``min_height`` (the point is then at the image
    centre, inside the D405 depth range for distances of 0.07-0.5 m). The IK misses about
    1 % of reachable problems (est.), so shares are slight underestimates. Prints, per
    point, the feasible share, the elevation and relative-azimuth spread at the standoff,
    the share per 30-deg relative-azimuth bin and the feasible share at the other
    ``distances`` (pre-pose distances), then a summary table. Returns one dict per point.
    """
    rng = np.random.default_rng(seed)
    xs, zs = np.atleast_1d(xs), np.atleast_1d(zs)
    pan_xy = pan_axis_xy(robot)
    bins = np.arange(-180, 181, 30)
    s_lo, s_hi = np.sin(np.deg2rad(elevation_deg[0])), np.sin(np.deg2rad(elevation_deg[1]))
    print(
        "# WP0.3 reach study (README sections 9, 11), nominal D405 mount "
        "(hardware/so101/mount_d405.yaml); every number is an estimate (est.)",
        file=out,
    )
    print(
        f"# {n_dirs} viewing directions per point: elevation {elevation_deg[0]:.0f} to "
        f"{elevation_deg[1]:.0f} deg area-uniform, all azimuths; feasible = look-at IK "
        f"converged inside the joint limits, W and E above {min_height:.2f} m",
        file=out,
    )
    print(
        "# B = base_link: x forward, y left, z up; azimuth_rel 0 = looking radially outward "
        "from the shoulder-pan axis; elevation > 0 = looking down",
        file=out,
    )
    print("# spreads: min [P5, median, P95] max over feasible directions, deg", file=out)
    rows: list[dict[str, float]] = []
    for x in xs:
        for z in zs:
            p = np.array([x, y, z], dtype=np.float64)
            el = np.arcsin(rng.uniform(s_lo, s_hi, n_dirs))
            bearing = np.arctan2(p[1] - pan_xy[1], p[0] - pan_xy[0])
            rel = rng.uniform(-np.pi, np.pi, n_dirs)
            v = direction_from_angles(bearing + rel, el)
            row: dict[str, float] = {"x": float(x), "y": float(y), "z": float(z)}
            print(f"\nplant point x={x:.3f} y={y:.3f} z={z:.3f} m", file=out)
            for dist in (standoff, *distances):
                centre = p - dist * v
                res = solve_look_at(robot, centre, np.broadcast_to(p, centre.shape))
                ok = res.success.copy()
                if ok.any():
                    T_BE = robot.fk(res.q[ok])
                    T_BW = T_BE @ robot.X
                    high = (T_BW[:, 2, 3] >= min_height) & (T_BE[:, 2, 3] >= min_height)
                    ok[np.flatnonzero(ok)[~high]] = False
                row[f"share_{dist:.2f}"] = float(ok.mean())
                if dist != standoff:
                    print(f"  distance {dist:.2f} m: feasible share {ok.mean():.3f}", file=out)
                    continue
                el_ok, rel_ok = np.rad2deg(el[ok]), np.rad2deg(rel[ok])
                n_all, _ = np.histogram(np.rad2deg(rel), bins)
                n_ok, _ = np.histogram(rel_ok, bins)
                share = n_ok / np.maximum(n_all, 1)
                pct = (5, 50, 95)
                for name, vals in (("el", el_ok), ("az_rel", rel_ok)):
                    q_ = np.percentile(vals, pct) if vals.size else np.full(3, np.nan)
                    row.update({f"{name}_p{k}": float(val) for k, val in zip(pct, q_, strict=True)})
                print(f"  standoff {dist:.2f} m: feasible share {ok.mean():.3f}", file=out)
                print(f"    elevation   {_spread(el_ok)}", file=out)
                print(f"    azimuth_rel {_spread(rel_ok)}", file=out)
                cells = " ".join(f"{b:+d}:{s_:.2f}" for b, s_ in zip(bins[:-1], share, strict=True))
                print(f"    share per azimuth_rel bin (deg, bin start): {cells}", file=out)
            rows.append(row)
    head = f" | share at {' '.join(f'{d:.2f}' for d in distances)} m" if distances else ""
    print(f"\n# summary at standoff {standoff:.2f} m (shares of all sampled directions)", file=out)
    print(f"#     x      z  share  el P5..P95  az_rel P5..P95{head}", file=out)
    for r in rows:
        tail = " ".join(f"{r[f'share_{d:.2f}']:.2f}" for d in distances)
        tail = f"    | {tail}" if distances else ""
        el_span = f"{r['el_p5']:4.0f}..{r['el_p95']:3.0f}"
        az_span = f"{r['az_rel_p5']:5.0f}..{r['az_rel_p95']:4.0f}"
        share = r[f"share_{standoff:.2f}"]
        print(
            f"  {r['x']:.3f}  {r['z']:.3f}  {share:.3f}  {el_span}  {az_span}{tail}",
            file=out,
        )
    return rows


def main(argv: list[str] | None = None) -> int:
    """CLI entry point: ``python -m dpt.platform.reach``."""
    ap = argparse.ArgumentParser(description="WP0.3 reach study for the SO-101 wrist camera.")
    ap.add_argument(
        "--x",
        type=float,
        nargs="+",
        default=[0.25, 0.275, 0.30],
        help="plant distances in front of the base along +x_B from base_link, m (README s5)",
    )
    ap.add_argument("--y", type=float, default=0.0, help="lateral offset along +y_B, m")
    ap.add_argument(
        "--z",
        type=float,
        nargs="+",
        default=[0.05, 0.10, 0.15, 0.20, 0.25],
        help="fruit heights above base_link, m (est.)",
    )
    ap.add_argument("--n", type=int, default=2000, help="viewing directions per point")
    ap.add_argument("--standoff", type=float, default=0.15)
    ap.add_argument("--elevation", type=float, nargs=2, default=[-30.0, 90.0])
    ap.add_argument(
        "--distances",
        type=float,
        nargs="*",
        default=[0.20, 0.25, 0.30, 0.35, 0.40],
        help="further (pre-pose) distances to report, m",
    )
    ap.add_argument("--floor", type=float, default=0.02, help="min height of W and E, m")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)
    t0 = time.perf_counter()
    reach_report(
        default_so101(),
        args.x,
        args.z,
        y=args.y,
        n_dirs=args.n,
        standoff=args.standoff,
        elevation_deg=(args.elevation[0], args.elevation[1]),
        distances=tuple(args.distances),
        min_height=args.floor,
        seed=args.seed,
    )
    print(f"\n# done in {time.perf_counter() - t0:.1f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
