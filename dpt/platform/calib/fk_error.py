"""FK chain residuals and the tier-0 FK covariance (README section 5, M0.5; ADR-029, ADR-063,
ADR-071).

README section 5, "FK chain error and the Lite 6 trigger": the measured wrist pose is
``T_G_W,i = Y fk(q_i) X Exp(eps_i)``, i.e.
``eps_i = Log((Y fk(q_i) X)^-1 T_G_W_measured,i)`` (right perturbation, twist in W), with the
wrist pose measured inside-out (anchor board seen by W and G) or outside-in (flag seen by G).
Where the FK tier parameters are not fitted jointly in the BA, the tier-0 estimate is (README
section 5 with the centred Y term of ADR-071)

    Sigma_FK = Cov(eps) - 1/(n-1) sum_i (Ad_i - Ad_bar) Sigma_Y (Ad_i - Ad_bar)^T - Sigma_meas,

with ``Ad_i`` mapping a Y perturbation into W at pose i, ``Ad_bar`` their mean over the n
poses and ``Sigma_meas`` propagated from the PnP covariances, "checked to be positive
semi-definite"; the mean of eps belongs to the tier-1 offsets, not to ``Sigma_FK``.

Derivations used here (right perturbations, README section 4):

* A Y perturbation ``Y Exp(xi)`` moves the chain to ``Y fk X Exp(Ad((fk X)^-1) xi)``, so
  ``Ad_i = Ad(T_W_B,i)`` with ``T_W_B,i = (fk(q_i) X)^-1``.
* Inside-out: ``T_G_W = T_G_anchor T_W_anchor,i^-1``. With PnP errors ``T_G_anchor =
  T_hat Exp(a)`` and ``T_W_anchor,i = T_hat Exp(b_i)`` (both in the anchor frame),
  ``T_G_W = T_hat_G_W Exp(Ad(T_W_anchor,i)(a - b_i))``, so
  ``Sigma_meas,i = Ad(T_W_anchor,i) (Sigma_a + Sigma_b,i) Ad(T_W_anchor,i)^T``. ``T_G_anchor``
  comes from a PnP over the static G views of the anchor (FK-free). Its error ``a`` is one
  draw shared by all poses, so (like the Y error) it is subtracted with the ``y_term`` rule;
  ``b_i`` is independent between poses.
* Outside-in: ``T_G_W = T_G_flag,j T_E_flag^-1 X``; with ``T_G_flag,j = T_hat Exp(c_j)``,
  ``Sigma_meas,j = Ad(T_W_flag) Sigma_c,j Ad(T_W_flag)^T`` with ``T_W_flag = X^-1 T_E_flag``
  (this measurement depends on the calibrated X and flag pose, but not on FK).

Shared terms (``y_term``). Within one session the Y error is a single draw ``xi_Y``: its
constant part ``Ad_bar xi_Y`` moves the mean of eps, and only the centred part
``(Ad_i - Ad_bar) xi_Y`` enters the sample covariance, whose expectation it raises by exactly
the centred term above. ``y_term="centred"`` (the default) subtracts that term, the form
README section 5 gives since ADR-071. ``y_term="mean"`` subtracts the former README form
``mean_i(Ad_i Sigma_Y Ad_i^T) = Ad_bar Sigma_Y Ad_bar^T + (n-1)/n * (centred term)``, kept for
comparison: it removes about ``Ad_bar Sigma_Y Ad_bar^T`` too much, so ``Sigma_FK`` comes out
too small. The static-anchor PnP error ``a`` of the inside-out method, also one draw shared by
all poses, is subtracted with the same rule (README: "treated the same way in Sigma_meas").
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.se3 import adjoint_se3, inv_se3, log_se3
from dpt.platform.calib.boards import PnPResult, solve_pnp
from dpt.platform.calib.data import GA, GF, WA, CalibData
from dpt.platform.so101 import SO101

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]


def chain_poses(
    robot: SO101, q: ArrayLike, X: ArrayLike, Y: ArrayLike, delta_q: ArrayLike | None = None
) -> F64:
    """``T_G_W = Y fk(q + delta_q) X``, ``(n, 4, 4)`` (README section 4, "Wrist pose")."""
    q = np.asarray(q, dtype=np.float64).reshape(-1, 5)
    dq = np.zeros(5) if delta_q is None else np.asarray(delta_q, dtype=np.float64)
    return np.asarray(Y) @ robot.fk(q + dq) @ np.asarray(X)


def fk_residuals(
    robot: SO101,
    q: ArrayLike,
    T_G_W_measured: ArrayLike,
    X: ArrayLike,
    Y: ArrayLike,
    delta_q: ArrayLike | None = None,
) -> F64:
    """``eps_i = Log((Y fk(q_i + delta_q) X)^-1 T_G_W_measured,i)``, ``(n, 6)`` twists in W."""
    T_chain = chain_poses(robot, q, X, Y, delta_q)
    return log_se3(inv_se3(T_chain) @ np.asarray(T_G_W_measured, dtype=np.float64))


def y_adjoints(robot: SO101, q: ArrayLike, X: ArrayLike, delta_q: ArrayLike | None = None) -> F64:
    """``Ad_i = Ad((fk(q_i) X)^-1)``: maps a right perturbation of Y (in B) into W."""
    q = np.asarray(q, dtype=np.float64).reshape(-1, 5)
    dq = np.zeros(5) if delta_q is None else np.asarray(delta_q, dtype=np.float64)
    return adjoint_se3(inv_se3(robot.fk(q + dq) @ np.asarray(X)))


@dataclass(frozen=True)
class WristPoseMeasurements:
    """FK-free wrist poses ``T_G_W`` per robot pose with their 6 x 6 covariances (in W).

    ``Sigma_meas`` is the part of the measurement error that is independent between poses;
    an error shared by all poses (inside-out: the one static ``T_G_anchor``) enters pose ``i``
    as ``Ad_common[i] a`` with ``a ~ N(0, Sigma_common)`` and is subtracted like the Y term of
    :func:`fk_tier0`, centred by default (README section 5 counts it in ``Sigma_meas`` and,
    since ADR-071, treats it the same way as the Y term).
    """

    method: str
    pose: I64
    T_G_W: F64 = field(repr=False)
    Sigma_meas: F64 = field(repr=False)
    Ad_common: F64 | None = field(default=None, repr=False)
    Sigma_common: F64 | None = field(default=None, repr=False)


def _pnp(data: CalibData, i: int, pnp: dict[int, PnPResult] | None) -> PnPResult:
    if pnp is not None and i in pnp:
        return pnp[i]
    v = data.views[i]
    return solve_pnp(
        data.board_spec(v.board).corners[v.ids],
        v.uv,
        data.camera(v.camera),
        sigma_px=data.sigma_px(v.camera),
    )


def static_anchor_pose(data: CalibData, sigma_px: float | None = None) -> tuple[F64, F64] | None:
    """``(T_G_anchor, covariance)`` from one PnP over all static G views of the anchor;
    ``None`` without views.

    The camera and the board do not move, so each corner's pixels are averaged over the
    frames and the PnP noise is ``sigma / sqrt(mean frames per corner)``. That assumes the
    frames' corner noise is independent; real frames of a static scene share part of it, so
    the covariance is a lower bound there.
    """
    idx = data.view_indices(GA)
    if len(idx) == 0:
        return None
    ids = np.concatenate([data.views[i].ids for i in idx])
    uv = np.concatenate([data.views[i].uv for i in idx])
    uniq, inv, counts = np.unique(ids, return_inverse=True, return_counts=True)
    uv_mean = np.stack([np.bincount(inv, uv[:, k]) for k in (0, 1)], axis=1) / counts[:, None]
    sig = data.sigma_G_px if sigma_px is None else sigma_px
    res = solve_pnp(
        data.anchor.corners[uniq],
        uv_mean,
        data.camera_G,
        sigma_px=sig / np.sqrt(counts.mean()),
    )
    if not res.ok:
        return None
    return res.T_cam_board, res.cov


def inside_out_wrist_poses(
    data: CalibData,
    pnp: dict[int, PnPResult] | None = None,
    *,
    T_G_anchor: tuple[F64, F64] | None = None,
) -> WristPoseMeasurements:
    """Inside-out wrist poses ``T_G_anchor T_W_anchor,i^-1`` for every W view of the anchor
    (``T_G_anchor`` default: :func:`static_anchor_pose`; ``pnp``: per-view results by view
    index, solved here when missing)."""
    ga = static_anchor_pose(data) if T_G_anchor is None else T_G_anchor
    if ga is None:
        raise ValueError("inside-out wrist poses need a static G view of the anchor")
    T_GA, S_GA = ga
    poses, T_out, S_out, Ad_out = [], [], [], []
    for i in data.view_indices(WA):
        r = _pnp(data, int(i), pnp)
        if not r.ok:
            continue
        Ad = adjoint_se3(r.T_cam_board)
        poses.append(data.views[i].pose)
        T_out.append(T_GA @ inv_se3(r.T_cam_board))
        S_out.append(Ad @ r.cov @ Ad.T)
        Ad_out.append(Ad)
    return WristPoseMeasurements(
        "inside_out",
        np.asarray(poses, dtype=np.int64),
        np.asarray(T_out).reshape(-1, 4, 4),
        np.asarray(S_out).reshape(-1, 6, 6),
        np.asarray(Ad_out).reshape(-1, 6, 6),
        np.asarray(S_GA, dtype=np.float64),
    )


def outside_in_wrist_poses(
    data: CalibData,
    X: ArrayLike,
    T_E_flag: ArrayLike,
    pnp: dict[int, PnPResult] | None = None,
) -> WristPoseMeasurements:
    """Outside-in wrist poses ``T_G_flag,j T_E_flag^-1 X`` for every G view of the flag."""
    X = np.asarray(X, dtype=np.float64)
    T_E_flag = np.asarray(T_E_flag, dtype=np.float64)
    Ad = adjoint_se3(inv_se3(X) @ T_E_flag)
    poses, T_out, S_out = [], [], []
    for i in data.view_indices(GF):
        r = _pnp(data, int(i), pnp)
        if not r.ok:
            continue
        poses.append(data.views[i].pose)
        T_out.append(r.T_cam_board @ inv_se3(T_E_flag) @ X)
        S_out.append(Ad @ r.cov @ Ad.T)
    return WristPoseMeasurements(
        "outside_in",
        np.asarray(poses, dtype=np.int64),
        np.asarray(T_out).reshape(-1, 4, 4),
        np.asarray(S_out).reshape(-1, 6, 6),
    )


@dataclass(frozen=True)
class FKTier0:
    """Tier-0 FK covariance (6 x 6, right perturbation of ``T_G_W`` in W; m and rad).

    ``Sigma_FK = cov_eps - y_term - meas_term``: ``y_term`` is the subtracted Y term and
    ``meas_term`` the mean independent measurement covariance plus the shared measurement
    term, both built with the rule named by ``y_term_mode`` ("centred", the README section 5
    form since ADR-071, or "mean", the former README form; see the module docstring).

    ``Sigma_FK`` is the raw difference and may be indefinite. Two PSD checks (README section 5:
    "checked to be positive semi-definite"):

    * ``psd_strict``: the smallest eigenvalue is above ``-rel_tol * lambda_max(Cov(eps))``;
    * ``psd``: every eigenvalue is above ``-psd_z`` times its sampling standard error
      ``eig_se = sqrt(2 / (n - 1)) v^T Cov(eps) v`` (Gaussian residuals, the subtracted terms
      taken as known). Five joints give a rank-5 FK covariance in 6-D, so the smallest true
      eigenvalue can be about zero and the strict check then fails on sampling noise alone.

    ``Sigma_FK_psd`` clips negative eigenvalues to zero (use it only together with ``psd``:
    a clipped estimate means the FK error is not resolved by these data in that direction).
    """

    n: int
    mean_eps: F64
    cov_eps: F64 = field(repr=False)
    y_term: F64 = field(repr=False)
    meas_term: F64 = field(repr=False)  # independent part plus the shared measurement term
    Sigma_FK: F64 = field(repr=False)
    eigvals: F64
    eig_se: F64
    psd: bool
    psd_strict: bool
    Sigma_FK_psd: F64 = field(repr=False)
    y_term_mode: str = "centred"


def fk_tier0(
    eps: ArrayLike,
    Ad_Y: ArrayLike,
    Sigma_Y: ArrayLike,
    Sigma_meas: ArrayLike,
    *,
    y_term: str = "centred",
    rel_tol: float = 1e-9,
    psd_z: float = 2.0,
    Ad_common: ArrayLike | None = None,
    Sigma_common: ArrayLike | None = None,
) -> FKTier0:
    """``Sigma_FK = Cov(eps) - Y term - mean_i(Sigma_meas,i) - shared term`` with PSD checks
    (README section 5, "FK chain error"; ADR-071).

    ``y_term="centred"`` (default) subtracts ``1/(n-1) sum_i (Ad_i - Ad_bar) Sigma_Y
    (Ad_i - Ad_bar)^T``, the form README section 5 gives since ADR-071 and the exact
    expectation of the Y error's contribution to ``Cov(eps)``; ``y_term="mean"`` subtracts
    ``mean_i(Ad_i Sigma_Y Ad_i^T)``, the former README form kept for comparison, which biases
    ``Sigma_FK`` low (see the module docstring). A measurement error shared by all poses
    (``Ad_common``, ``Sigma_common``) is subtracted with the same rule. ``psd_z`` (est.) sets
    the sampling tolerance of :attr:`FKTier0.psd`. Raises ``ValueError`` for fewer than two
    residuals, mismatched shapes or an unknown ``y_term``."""
    eps = np.asarray(eps, dtype=np.float64).reshape(-1, 6)
    Ad = np.asarray(Ad_Y, dtype=np.float64).reshape(-1, 6, 6)
    S_Y = np.asarray(Sigma_Y, dtype=np.float64)
    S_m = np.asarray(Sigma_meas, dtype=np.float64).reshape(-1, 6, 6)
    n = len(eps)
    if n < 2 or len(Ad) != n or len(S_m) != n:
        raise ValueError("need >= 2 residuals with matching adjoints and covariances")
    if y_term not in ("mean", "centred"):
        raise ValueError(f"unknown y_term {y_term!r}")
    cov = np.cov(eps, rowvar=False, ddof=1)
    yt = _shared_term(Ad, S_Y, y_term)
    mt = S_m.mean(axis=0)
    if Ad_common is not None and Sigma_common is not None:
        A_c = np.asarray(Ad_common, dtype=np.float64).reshape(-1, 6, 6)
        if len(A_c) != n:
            raise ValueError("Ad_common needs one adjoint per residual")
        mt = mt + _shared_term(A_c, np.asarray(Sigma_common, dtype=np.float64), y_term)
    S = cov - yt - mt
    S = 0.5 * (S + S.T)
    lam, V = np.linalg.eigh(S)
    lam_ref = max(float(np.linalg.eigvalsh(cov).max()), 1e-300)
    psd_strict = bool(lam.min() >= -rel_tol * lam_ref)
    se = np.sqrt(2.0 / (n - 1)) * np.einsum("ij,ik,kj->j", V, cov, V)
    psd = bool(np.all(lam >= -psd_z * se))
    S_psd = (V * np.maximum(lam, 0.0)) @ V.T
    return FKTier0(n, eps.mean(axis=0), cov, yt, mt, S, lam, se, psd, psd_strict, S_psd, y_term)


def _shared_term(Ad: F64, S: F64, mode: str) -> F64:
    """Contribution of one error shared by all poses, ``Ad_i a``, to ``Cov(eps)``: its
    expectation ``sum_i D_i S D_i^T / (n - 1)`` with ``D_i = Ad_i - mean(Ad)`` (``mode``
    "centred", README section 5 since ADR-071) or the former README form
    ``mean_i Ad_i S Ad_i^T`` (``mode`` "mean")."""
    if mode == "mean":
        return np.mean(Ad @ S @ np.swapaxes(Ad, 1, 2), axis=0)
    D = Ad - Ad.mean(axis=0)
    return np.sum(D @ S @ np.swapaxes(D, 1, 2), axis=0) / (len(Ad) - 1)


def fk_tier0_from_measurements(
    robot: SO101,
    data: CalibData,
    meas: WristPoseMeasurements,
    X: ArrayLike,
    Y: ArrayLike,
    Sigma_Y: ArrayLike,
    delta_q: ArrayLike | None = None,
    *,
    y_term: str = "centred",
) -> tuple[FKTier0, F64]:
    """Residuals of measured wrist poses against the chain and the tier-0 estimate
    (:func:`fk_tier0`; ``y_term`` "centred" by default, README section 5 since ADR-071, or
    "mean", the former README form); returns ``(FKTier0, eps)``."""
    q = data.q[meas.pose]
    eps = fk_residuals(robot, q, meas.T_G_W, X, Y, delta_q)
    Ad = y_adjoints(robot, q, X, delta_q)
    tier0 = fk_tier0(
        eps,
        Ad,
        Sigma_Y,
        meas.Sigma_meas,
        y_term=y_term,
        Ad_common=meas.Ad_common,
        Sigma_common=meas.Sigma_common,
    )
    return tier0, eps
