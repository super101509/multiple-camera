"""SO-101 arm kinematics, the nominal D405 wrist mount and look-at IK.

Implements, for the pinned ``so101_new_calib.urdf`` (README section 5; ADR-032):

* the arm chain ``B = base_link -> E = gripper_frame_link`` with
  ``q = (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll)`` in URDF
  radians (README section 4); the gripper joint is not part of ``q``;
* ``fk(q) = T_B_E``, the 6 x 5 body Jacobian ``J_b(q)`` of E (``[v; omega]`` in E,
  right perturbations) and the wrist-camera pose ``T_B_W = fk(q) @ X`` with
  ``X = T_E_W`` (README section 4, "Notation and frames");
* a sha256 check of the URDF against ``hardware/so101/README.md``;
* the nominal ``X`` of the official D405 wrist mount from ``hardware/so101/mount_d405.yaml``
  (an estimate; the measured X comes from the G0 day 5-7 BA, README sections 5 and 9);
* batched damped-least-squares (Levenberg-Marquardt) IK for a wrist look-at: the W optical
  centre at a point and the W optical axis through a target point (5 constraints; the roll
  about the optical axis is left free), with joint limits enforced by projection.

Base frame (read from the URDF and its base meshes): ``z_B`` points up, normal to the table
(the shoulder-pan axis is vertical at x = 0.0388 m, y = 0; the bottom of the base meshes is
at z = -0.0024 m); ``x_B`` points forward, the direction the arm reaches at
``shoulder_pan = 0`` (the controller-board plate sits at the back, x < 0); ``y_B = z_B x x_B``
points to the robot's left. At ``q = 0`` (the middle of every joint range in this
calibration except ``wrist_roll``, whose range [-2.74385, 2.84121] rad is centred at
0.0487 rad) the arm is stretched horizontally along ``+x_B`` with E at about
(0.391, 0, 0.227) m.
"""

from __future__ import annotations

import copy
import hashlib
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml
from numpy.typing import ArrayLike, NDArray
from scipy.spatial import cKDTree

from dpt.core.se3 import adjoint_se3, inv_se3, make_pose
from dpt.core.urdf import SerialChain, load_chain

F64 = NDArray[np.float64]
BoolArray = NDArray[np.bool_]

REPO_ROOT = Path(__file__).resolve().parents[2]
HARDWARE_DIR = REPO_ROOT / "hardware" / "so101"
URDF_PATH = HARDWARE_DIR / "so101_new_calib.urdf"
PIN_README_PATH = HARDWARE_DIR / "README.md"
MOUNT_D405_PATH = HARDWARE_DIR / "mount_d405.yaml"

BASE_LINK = "base_link"
EE_LINK = "gripper_frame_link"
ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


class ChecksumError(RuntimeError):
    """The URDF on disk does not match the pinned sha256 (hardware/so101/README.md)."""


def file_sha256(path: str | Path) -> str:
    """Hex sha256 of a file."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def pinned_urdf_sha256(readme: str | Path = PIN_README_PATH) -> str:
    """The sha256 pinned in the table of ``hardware/so101/README.md``."""
    text = Path(readme).read_text(encoding="utf-8")
    m = re.search(r"^\|\s*sha256\s*\|\s*`([0-9a-f]{64})`\s*\|", text, flags=re.MULTILINE)
    if m is None:
        raise ChecksumError(f"no '| sha256 | `...` |' row found in {readme}")
    return m.group(1)


def verify_urdf(path: str | Path = URDF_PATH, expected: str | None = None) -> str:
    """Check the URDF's sha256 against ``expected`` (default: the pinned value); return it."""
    expected = pinned_urdf_sha256() if expected is None else expected.lower()
    actual = file_sha256(path)
    if actual != expected:
        raise ChecksumError(
            f"{path}: sha256 {actual} does not match the pinned {expected}; a deliberate update "
            "must change both the file and hardware/so101/README.md"
        )
    return actual


def as_pose(T: ArrayLike, tol: float = 1e-6) -> F64:
    """Validate a 4x4 rigid transform and re-orthonormalise its rotation (SVD projection)."""
    T = np.array(T, dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError(f"pose must be 4x4, got {T.shape}")
    if not np.allclose(T[3], [0.0, 0.0, 0.0, 1.0], atol=tol):
        raise ValueError(f"last row must be [0, 0, 0, 1], got {T[3]}")
    R = T[:3, :3]
    if np.abs(R.T @ R - np.eye(3)).max() > tol or np.linalg.det(R) <= 0.0:
        raise ValueError("rotation block is not a proper rotation")
    U, _, Vt = np.linalg.svd(R)
    return make_pose(U @ Vt, T[:3, 3])


def load_hand_eye(path: str | Path = MOUNT_D405_PATH) -> F64:
    """Nominal ``X = T_E_W`` (4x4) from a mount YAML such as ``mount_d405.yaml`` (est.)."""
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "T_E_W" not in data:
        raise ValueError(f"{path}: no T_E_W entry")
    return as_pose(data["T_E_W"])


class SO101:
    """SO-101 follower arm (5 arm joints) with a wrist camera W at ``X = T_E_W``.

    ``q`` is ``(..., 5)`` in URDF radians, ordered as :data:`ARM_JOINTS`. ``X`` defaults
    to the nominal D405 mount (est.); pass a measured or perturbed X where needed, or use
    :meth:`with_hand_eye`.
    """

    def __init__(
        self,
        urdf_path: str | Path = URDF_PATH,
        X: ArrayLike | None = None,
        *,
        verify: bool = True,
        expected_sha256: str | None = None,
    ):
        self.urdf_path = Path(urdf_path)
        self.urdf_sha256 = verify_urdf(self.urdf_path, expected_sha256) if verify else None
        self.chain: SerialChain = load_chain(self.urdf_path, BASE_LINK, EE_LINK)
        if self.chain.joint_names != ARM_JOINTS:
            raise ValueError(f"unexpected arm joints {self.chain.joint_names}")
        self._set_hand_eye(load_hand_eye() if X is None else X)

    def _set_hand_eye(self, X: ArrayLike) -> None:
        self.X = as_pose(X)
        self.X_inv = inv_se3(self.X)
        self._Ad_X_inv = adjoint_se3(self.X_inv)
        self._seed_libraries: dict[tuple[int, float, int], SeedLibrary] = {}

    def with_hand_eye(self, X: ArrayLike) -> SO101:
        """A copy with another ``X`` that shares the parsed chain."""
        other = copy.copy(self)
        other._set_hand_eye(X)
        return other

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self.chain.joint_names

    @property
    def n_dof(self) -> int:
        return self.chain.n_dof

    @property
    def lower(self) -> F64:
        """Lower joint limits from the URDF (rad)."""
        return self.chain.lower.copy()

    @property
    def upper(self) -> F64:
        """Upper joint limits from the URDF (rad)."""
        return self.chain.upper.copy()

    def fk(self, q: ArrayLike) -> F64:
        """``T_B_E(q)``, ``(..., 4, 4)``."""
        return self.chain.fk(q)

    def body_jacobian(self, q: ArrayLike) -> F64:
        """``J_b(q)`` of E, ``(..., 6, 5)``, ``[v; omega]`` in E; ``fk(q+dq) ~ fk(q) exp(J_b dq)``.

        This is the 6 x 5 body Jacobian ``J_b(q)`` of README section 4.
        """
        return self.chain.body_jacobian(q)

    def fk_and_body_jacobian(self, q: ArrayLike) -> tuple[F64, F64]:
        """``(T_B_E, J_b)`` in one pass."""
        return self.chain.fk_and_body_jacobian(q)

    def camera_pose(self, q: ArrayLike, X: ArrayLike | None = None) -> F64:
        """``T_B_W = fk(q) @ X``, ``(..., 4, 4)``; ``X`` defaults to this robot's X."""
        return self.fk(q) @ (self.X if X is None else np.asarray(X, dtype=np.float64))

    def camera_pose_and_jacobian(self, q: ArrayLike) -> tuple[F64, F64]:
        """``(T_B_W, J_W)`` with ``J_W = Ad(X^-1) J_b``: ``T_B_W(q+dq) ~ T_B_W exp(J_W dq)``."""
        T, J = self.chain.fk_and_body_jacobian(q)
        return T @ self.X, self._Ad_X_inv @ J

    def within_limits(self, q: ArrayLike, margin: float = 0.0) -> BoolArray:
        """True where every joint lies in ``[lower + margin, upper - margin]``."""
        q = np.asarray(q, dtype=np.float64)
        return np.all((q >= self.chain.lower + margin) & (q <= self.chain.upper - margin), -1)

    def clip(self, q: ArrayLike, margin: float = 0.0) -> F64:
        """Clip to ``[lower + margin, upper - margin]``."""
        return np.clip(
            np.asarray(q, dtype=np.float64), self.chain.lower + margin, self.chain.upper - margin
        )

    def sample_q(self, n: int, rng: np.random.Generator, margin: float = 0.0) -> F64:
        """``n`` configurations uniform inside the limits shrunk by ``margin``."""
        return rng.uniform(self.chain.lower + margin, self.chain.upper - margin, size=(n, 5))

    def seed_library(self, size: int = 20000, margin: float = 0.0, seed: int = 0) -> SeedLibrary:
        """Cached :class:`SeedLibrary` of random configurations (for IK initial guesses)."""
        key = (int(size), float(margin), int(seed))
        if key not in self._seed_libraries:
            self._seed_libraries[key] = SeedLibrary(self, size, margin, seed)
        return self._seed_libraries[key]


class SeedLibrary:
    """Nearest-neighbour IK seeds: random ``q`` indexed by camera centre and optical axis.

    The feature of a pose is ``[c; s * z]`` (optical centre in m, optical axis scaled by
    ``s = 0.1`` m per unit), searched with a k-d tree.
    """

    axis_scale = 0.1

    def __init__(self, robot: SO101, size: int, margin: float, seed: int):
        self.q = robot.sample_q(size, np.random.default_rng(seed), margin)
        T = robot.camera_pose(self.q)
        self._tree = cKDTree(np.concatenate([T[:, :3, 3], self.axis_scale * T[:, :3, 2]], 1))

    def _features(self, centre: ArrayLike, direction: ArrayLike) -> F64:
        centre = np.asarray(centre, dtype=np.float64).reshape(-1, 3)
        direction = np.asarray(direction, dtype=np.float64).reshape(-1, 3)
        return np.concatenate([centre, self.axis_scale * direction], 1)

    def query(self, centre: ArrayLike, direction: ArrayLike, k: int) -> F64:
        """Seeds ``(N, k, 5)`` for ``N`` desired optical centres and axis directions."""
        feat = self._features(centre, direction)
        _, idx = self._tree.query(feat, k=k)
        return self.q[np.asarray(idx).reshape(len(feat), k)]

    def nearest_distance(self, centre: ArrayLike, direction: ArrayLike) -> F64:
        """Feature distance ``(N,)`` to the nearest library pose (a cheap reachability hint)."""
        dist, _ = self._tree.query(self._features(centre, direction), k=1)
        return np.asarray(dist, dtype=np.float64).reshape(-1)


@dataclass(frozen=True)
class LookAtOptions:
    """Settings of :func:`solve_look_at` (all configurable; defaults are engineering choices)."""

    tol_pos: float = 1e-4  # m, optical-centre error at convergence
    tol_ang: float = 1e-3  # rad, optical-axis angle error at convergence
    max_iter: int = 25  # converged seeds need about 4-6 iterations (p90 6)
    angle_scale: float = 0.1  # m per rad: weight of the axis residual against position
    lambda_init: float = 1e-4
    lambda_min: float = 1e-7
    lambda_max: float = 1e3
    joint_margin: float = 0.0  # rad kept inside the URDF limits
    n_seeds: int = 4  # seeds per problem from the seed library when no q0 is given
    library_size: int = 100000
    stop_at_first: bool = True  # stop a problem's other seeds once one has converged
    stall_rel: float = 1e-3  # two accepted steps in a row with a smaller relative gain stop a seed
    prefer: str = "centre"  # among converged seeds: "centre" (q nearest mid-range) or "residual"


@dataclass(frozen=True)
class LookAtResult:
    """Batched IK result; arrays have the problem batch shape (plus ``5`` for ``q``)."""

    q: F64
    success: BoolArray
    pos_err: F64  # m
    ang_err: F64  # rad
    n_iter: NDArray[np.int64]


def unit(v: ArrayLike) -> F64:
    """Normalise vectors along the last axis."""
    v = np.asarray(v, dtype=np.float64)
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def look_at_residual(
    robot: SO101, q: F64, centre: F64, direction: F64, angle_scale: float
) -> tuple[F64, F64, F64, F64]:
    """Weighted look-at residual ``r`` (M, 5), its Jacobian (M, 5, 5) and the raw errors.

    ``r = [c(q) - c*; s * 2 (a, b) / (1 + c_z)]`` where ``(a, b, c_z) = R_B_W^T d*`` is the
    desired axis direction in W: the axis part equals ``2 tan(theta / 2)`` in size, so it is
    zero only when the optical axis points along ``d*`` (never at the anti-aligned pose).
    Derivatives use the spatial joint axes ``w_i`` through ``o_i`` (all revolute):
    ``dc/dq_i = w_i x (c - o_i)`` and ``d(R^T d*)/dq_i = R^T (d* x w_i)``.
    Returns ``(r, J, pos_err [m], ang_err [rad])``.
    """
    T_BE, w, o = robot.chain.joint_axes(q)
    T = T_BE @ robot.X
    R, c = T[:, :3, :3], T[:, :3, 3]
    e_pos = c - centre
    Rt = np.swapaxes(R, 1, 2)
    dW = (Rt @ direction[:, :, None])[..., 0]
    den = np.maximum(1.0 + dW[:, 2], 1e-9)
    r_dir = 2.0 * dW[:, :2] / den[:, None]
    J_pos = np.swapaxes(np.cross(w, c[:, None, :] - o), 1, 2)
    D = Rt @ np.swapaxes(np.cross(direction[:, None, :], w), 1, 2)
    J_dir = 2.0 * D[:, :2, :] / den[:, None, None] - (
        2.0 * dW[:, :2, None] * D[:, 2:3, :] / (den**2)[:, None, None]
    )
    r = np.concatenate([e_pos, angle_scale * r_dir], axis=1)
    J = np.concatenate([J_pos, angle_scale * J_dir], axis=1)
    ang = np.arctan2(np.linalg.norm(dW[:, :2], axis=1), dW[:, 2])
    return r, J, np.linalg.norm(e_pos, axis=1), ang


def _lm(
    robot: SO101, q: F64, centre: F64, direction: F64, opt: LookAtOptions, group: int = 1
) -> tuple[F64, BoolArray, F64, F64, F64, NDArray[np.int64]]:
    """Projected Levenberg-Marquardt over a flat batch; returns q, conv, pos, ang, cost, iters.

    Consecutive blocks of ``group`` rows are seeds of one problem; with
    ``opt.stop_at_first`` a block stops as soon as one of its seeds has converged.
    """
    q = robot.clip(q, opt.joint_margin)
    r, J, pe, ae = look_at_residual(robot, q, centre, direction, opt.angle_scale)
    cost = np.einsum("mi,mi->m", r, r)
    lam = np.full(len(q), opt.lambda_init)
    conv = (pe < opt.tol_pos) & (ae < opt.tol_ang)
    stalled = np.zeros(len(q), dtype=bool)
    n_slow = np.zeros(len(q), dtype=np.int64)
    n_iter = np.zeros(len(q), dtype=np.int64)
    eye = np.eye(robot.n_dof)
    for _ in range(opt.max_iter):
        act = np.flatnonzero(~conv & ~stalled)
        if act.size == 0:
            break
        Ja, ra = J[act], r[act]
        JtJ = np.swapaxes(Ja, 1, 2) @ Ja
        g = np.einsum("mji,mj->mi", Ja, ra)
        dq = -np.linalg.solve(JtJ + lam[act, None, None] * eye, g[..., None])[..., 0]
        qn = robot.clip(q[act] + dq, opt.joint_margin)
        rn, Jn, pen, aen = look_at_residual(robot, qn, centre[act], direction[act], opt.angle_scale)
        cn = np.einsum("mi,mi->m", rn, rn)
        cost_prev = cost[act]
        better = cn < cost_prev
        idx = act[better]
        q[idx], r[idx], J[idx] = qn[better], rn[better], Jn[better]
        pe[idx], ae[idx], cost[idx] = pen[better], aen[better], cn[better]
        # an accepted step that lowers the cost by less than stall_rel marks a stagnating seed
        slow = better & (cn > (1.0 - opt.stall_rel) * cost_prev)
        n_slow[act] = np.where(slow, n_slow[act] + 1, 0)
        lam[act] = np.where(
            better,
            np.maximum(lam[act] * 0.3, opt.lambda_min),
            np.minimum(lam[act] * 10.0, opt.lambda_max),
        )
        n_iter[act] += 1
        conv[act] = (pe[act] < opt.tol_pos) & (ae[act] < opt.tol_ang)
        stalled[act] = (~better & (lam[act] >= opt.lambda_max)) | (n_slow[act] >= 2)
        if opt.stop_at_first and group > 1:
            stalled |= np.repeat(conv.reshape(-1, group).any(1), group)
    return q, conv, pe, ae, cost, n_iter


def solve_look_at(
    robot: SO101,
    centre: ArrayLike,
    target: ArrayLike,
    q0: ArrayLike | None = None,
    *,
    options: LookAtOptions | None = None,
) -> LookAtResult:
    """Batched IK: W optical centre at ``centre`` and W optical axis through ``target`` (in B).

    ``centre`` and ``target`` are ``(..., 3)``. ``q0`` is ``None`` (seeds from the robot's
    seed library), ``(..., 5)`` (one warm start per problem) or ``(..., k, 5)`` (k seeds).
    The roll about the optical axis is free. Joint limits (shrunk by
    ``options.joint_margin``) are enforced by projection at every step. ``success`` is set
    where the centre error is below ``tol_pos`` and the axis angle below ``tol_ang``; among
    several converged seeds the one preferred by ``options.prefer`` is returned.
    """
    opt = LookAtOptions() if options is None else options
    centre = np.asarray(centre, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    batch = np.broadcast_shapes(centre.shape[:-1], target.shape[:-1])
    c = np.broadcast_to(centre, batch + (3,)).reshape(-1, 3)
    d = unit(np.broadcast_to(target, batch + (3,)).reshape(-1, 3) - c)
    n = len(c)
    if q0 is None:
        seeds = robot.seed_library(opt.library_size, opt.joint_margin).query(c, d, opt.n_seeds)
    else:
        q0 = np.asarray(q0, dtype=np.float64)
        if q0.shape[-1] != robot.n_dof:
            raise ValueError(f"q0 must end in {robot.n_dof}, got {q0.shape}")
        if q0.ndim <= len(batch) + 1:
            seeds = np.broadcast_to(q0, batch + (robot.n_dof,)).reshape(n, 1, robot.n_dof)
        else:
            seeds = np.broadcast_to(q0, batch + q0.shape[-2:]).reshape(n, -1, robot.n_dof)
    k = seeds.shape[1]
    q, conv, pe, ae, cost, it = _lm(
        robot, seeds.reshape(n * k, -1).copy(), np.repeat(c, k, 0), np.repeat(d, k, 0), opt, k
    )
    q, conv = q.reshape(n, k, -1), conv.reshape(n, k)
    pe, ae, cost, it = (a.reshape(n, k) for a in (pe, ae, cost, it))
    if opt.prefer == "centre":
        mid = 0.5 * (robot.chain.lower + robot.chain.upper)
        half = 0.5 * (robot.chain.upper - robot.chain.lower)
        score = np.sum(((q - mid) / half) ** 2, axis=-1)
    elif opt.prefer == "residual":
        score = cost.copy()
    else:
        raise ValueError(f"unknown prefer={opt.prefer!r}")
    best = np.where(conv.any(1), np.argmin(np.where(conv, score, np.inf), 1), np.argmin(cost, 1))
    rows = np.arange(n)
    return LookAtResult(
        q=q[rows, best].reshape(batch + (robot.n_dof,)),
        success=conv[rows, best].reshape(batch),
        pos_err=pe[rows, best].reshape(batch),
        ang_err=ae[rows, best].reshape(batch),
        n_iter=it.sum(1).reshape(batch),
    )


_DEFAULT_ROBOT: SO101 | None = None


def default_so101() -> SO101:
    """Process-wide SO-101 with the pinned URDF (checksum-verified) and the nominal mount."""
    global _DEFAULT_ROBOT
    if _DEFAULT_ROBOT is None:
        _DEFAULT_ROBOT = SO101()
    return _DEFAULT_ROBOT
