"""Joint Huber-robust bundle adjustment of X, Y and the board poses (README section 5, M0.3).

README section 5, "Joint BA objective, acceptance and per-session checks" (intrinsics fixed;
``Delta q`` holds only the three pitch-joint offsets and is optional)::

    min_{X, Y, T_B_brd, T_E_flag, Delta q}
        sum_{i,k} psi(|| u^W_ik  - pi_W(X^-1 fk(q_i + Delta q)^-1 T_B_brd p_k) ||^2_{R_W^-1})
      + sum_{j,k} psi(|| u^G_jk  - pi_G(Y fk(q_j + Delta q) T_E_flag p_k)    ||^2_{R_G^-1})
      + sum_{k}   psi(|| u^G0_k  - pi_G(Y T_B_brd p_k)                       ||^2_{R_G^-1})

Implementation (README section 12: "OpenCV calib3d plus own BA on scipy.optimize.least_squares"):

* Parameters are right-perturbation twists ``xi = [rho; theta]`` (README section 4) of X, Y,
  ``T_B_anchor`` and ``T_E_flag`` around reference poses, ``T = T_ref @ exp_se3(xi)``, plus
  ``Delta q`` for the pitch joints (shoulder_lift, elbow_flex, wrist_flex; indices 1-3).
  Twists of X live in W and twists of Y in B (README notation table: "Sigma_X (in W),
  Sigma_Y (in B)"). After convergence the references are moved to the solution, so the
  reported Jacobian and covariance are taken at ``xi = 0``.
* Residuals are whitened pixel errors ``(pi(p) - u) / sigma`` per corner; ``psi`` is the
  Huber function of the corner's squared Mahalanobis norm, as in the README (not of each
  pixel coordinate separately), applied through a ``least_squares`` loss callable with
  IRLS weights. The default threshold is ``k = sqrt(chi2_2(0.95)) = 2.448``: 5 % of inlier
  corners are down-weighted.
* The Jacobian is analytic and dense: with 24 parameters (27 with ``Delta q``) a dense
  ``m x 27`` matrix is cheapest for the exact trust-region solver. The block sparsity
  (W rows touch X, the anchor and ``Delta q``; G flag rows Y, the flag and ``Delta q``; G
  anchor rows Y and the anchor) is used where it helps: ``jacobian="2-point"`` passes it as
  ``jac_sparsity`` so finite differences need about half the function evaluations (used
  to cross-check the analytic Jacobian, and ready for per-pose parameters later).
* The analytic Jacobian is the derivative for a right perturbation at the current estimate.
  During the iterations it differs from ``d r / d x`` (``x`` accumulates from the reference)
  by the SE(3) right Jacobian of ``x``; that changes the path, not the stationary point
  (``J^T r = 0`` either way), and after re-centring (``x = 0``) it is exact.
* Bootstrap multiplicities enter as per-corner weights of the loss (equivalent to repeating
  the views), so a resample never copies arrays.
* The Gauss-Newton covariance is ``s^2 (J^T W J)^-1`` with the IRLS weights ``W`` and the
  reduced chi-square ``s^2`` (README section 5, cross-check of the bootstrap).
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy import sparse, stats
from scipy.optimize import least_squares

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import exp_se3, inv_se3, skew
from dpt.platform.calib.data import GA, GF, KIND_NAMES, WA, CalibData
from dpt.platform.so101 import ARM_JOINTS, SO101

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]

PITCH_JOINTS = (1, 2, 3)  # shoulder_lift, elbow_flex, wrist_flex (README section 5)
HUBER_K_95 = float(np.sqrt(stats.chi2.ppf(0.95, 2)))  # 2.448
_BLOCKS = ("X", "Y", "anchor", "flag")
_AXES = ("rho_x", "rho_y", "rho_z", "theta_x", "theta_y", "theta_z")


@dataclass(frozen=True)
class CalibParams:
    """The BA unknowns. ``delta_q`` is a full 5-vector added to the recorded joints."""

    X: F64  # T_E_W
    Y: F64  # T_G_B
    T_B_anchor: F64
    T_E_flag: F64
    delta_q: F64 = field(default_factory=lambda: np.zeros(5))

    def __post_init__(self) -> None:
        for name in ("X", "Y", "T_B_anchor", "T_E_flag"):
            object.__setattr__(self, name, np.asarray(getattr(self, name), dtype=np.float64))
        object.__setattr__(self, "delta_q", np.asarray(self.delta_q, dtype=np.float64).copy())
        if self.delta_q.shape != (5,):
            raise ValueError("delta_q must have 5 entries")

    def retract(self, x: ArrayLike, dq_joints: tuple[int, ...] = ()) -> CalibParams:
        """Apply a parameter vector ``[xi_X, xi_Y, xi_anchor, xi_flag, dq]`` (right
        perturbations, then additive joint offsets)."""
        x = np.asarray(x, dtype=np.float64)
        dq = self.delta_q.copy()
        if dq_joints:
            dq[list(dq_joints)] += x[24 : 24 + len(dq_joints)]
        return CalibParams(
            X=self.X @ exp_se3(x[0:6]),
            Y=self.Y @ exp_se3(x[6:12]),
            T_B_anchor=self.T_B_anchor @ exp_se3(x[12:18]),
            T_E_flag=self.T_E_flag @ exp_se3(x[18:24]),
            delta_q=dq,
        )


def param_labels(dq_joints: tuple[int, ...] = ()) -> tuple[str, ...]:
    """Labels of the BA parameter vector."""
    labels = [f"{b}.{a}" for b in _BLOCKS for a in _AXES]
    labels += [f"dq.{ARM_JOINTS[j]}" for j in dq_joints]
    return tuple(labels)


@dataclass(frozen=True)
class BAOptions:
    """Settings of :func:`solve_ba` (README section 5)."""

    fit_delta_q: bool = False
    delta_q_joints: tuple[int, ...] = PITCH_JOINTS
    loss: str = "huber"  # "huber" or "linear"
    huber_k: float = HUBER_K_95  # threshold on the whitened corner norm
    use_g_anchor: bool = True  # the third sum (loop through the G anchor board)
    jacobian: str = "analytic"  # "analytic" or "2-point" (finite differences + sparsity)
    max_nfev: int = 100
    tol: float = 1e-8
    tr_solver: str = "exact"  # least_squares trust-region solver ("exact" or "lsmr")
    # Parameters are in m and rad and the initial guess is close: a unit trust-region scale
    # lets Gauss-Newton steps through at once ("jac" scaling needed about twice the steps).
    x_scale: float | str = 1.0
    # Whitening scales R_W = sigma_W^2 I, R_G = sigma_G^2 I in px; None: the data's values.
    sigma_W_px: float | None = None
    sigma_G_px: float | None = None

    @property
    def dq_joints(self) -> tuple[int, ...]:
        return tuple(self.delta_q_joints) if self.fit_delta_q else ()

    def sigma(self, data: CalibData, camera: str) -> float:
        """Whitening scale of a camera's corners (px)."""
        own = self.sigma_W_px if camera == "W" else self.sigma_G_px
        return data.sigma_px(camera) if own is None else float(own)


@dataclass
class _Group:
    kind: tuple[str, str]
    camera: PinholeCamera
    sigma: float
    obj: F64  # (n, 3)
    uv: F64  # (n, 2)
    pose: I64  # (n,) index into the problem's unique poses (-1 for G anchor)
    view: I64  # (n,) index into data.views
    mult: F64  # (n,)


class _Problem:
    """Flattened residuals and analytic Jacobian of the joint BA."""

    def __init__(
        self,
        data: CalibData,
        robot: SO101,
        options: BAOptions,
        view_weights: ArrayLike | None = None,
        *,
        corner_weights: dict[int, ArrayLike] | None = None,
        require_both: bool = True,
    ):
        self.data = data
        self.robot = robot
        self.options = options
        self.dq_joints = options.dq_joints
        self.n_par = 24 + len(self.dq_joints)
        w = np.ones(len(data.views)) if view_weights is None else np.asarray(view_weights, float)
        if w.shape != (len(data.views),):
            raise ValueError("view_weights must have one entry per view")
        cw = {} if corner_weights is None else dict(corner_weights)
        per_corner = []
        for i, v in enumerate(data.views):
            m = np.asarray(cw[i], dtype=np.float64) if i in cw else np.full(len(v.ids), w[i])
            if m.shape != (len(v.ids),):
                raise ValueError(f"corner_weights[{i}] needs one entry per corner")
            per_corner.append(m)
        active = np.array([bool(np.any(m > 0)) for m in per_corner])
        kinds = (WA, GF, GA) if options.use_g_anchor else (WA, GF)
        used = sorted(
            {v.pose for v, a in zip(data.views, active, strict=True) if a and v.pose >= 0}
        )
        self.poses = np.asarray(used, dtype=np.int64)
        local = {p: i for i, p in enumerate(used)}
        self.groups: list[_Group] = []
        for kind in kinds:
            idx = [i for i in data.view_indices(kind) if active[i]]
            if not idx:
                continue
            spec = data.board_spec(kind[1])
            obj = np.concatenate([spec.corners[data.views[i].ids] for i in idx])
            uv = np.concatenate([data.views[i].uv for i in idx])
            counts = [len(data.views[i].ids) for i in idx]
            pose = np.repeat([local.get(data.views[i].pose, -1) for i in idx], counts)
            view = np.repeat(idx, counts)
            mult = np.concatenate([per_corner[i] for i in idx])
            cam = data.camera(kind[0])
            sig = options.sigma(data, kind[0])
            self.groups.append(_Group(kind, cam, sig, obj, uv, pose, view, mult))
        self.n_corners = sum(len(g.obj) for g in self.groups)
        has = {g.kind for g in self.groups}
        if require_both and (WA not in has or GF not in has):
            raise ValueError("the joint BA needs W views of the anchor and G views of the flag")
        self.mult = np.concatenate([g.mult for g in self.groups]) if self.groups else np.zeros(0)

    # ----------------------------------------------------------------------- evaluation
    def evaluate(self, x: F64, ref: CalibParams, want_jac: bool) -> tuple[F64, F64 | None]:
        p = ref.retract(x, self.dq_joints)
        q = self.data.q[self.poses] + p.delta_q
        if want_jac:
            F, Jb = self.robot.chain.fk_and_body_jacobian(q)
        else:
            F, Jb = self.robot.chain.fk(q), None
        X_inv = inv_se3(p.X)
        res, jacs = [], []
        for g in self.groups:
            if g.kind == WA:
                T_cam_board = X_inv @ inv_se3(F) @ p.T_B_anchor  # (P, 4, 4) T_W_anchor
            elif g.kind == GF:
                T_cam_board = p.Y @ F @ p.T_E_flag  # T_G_flag
            else:
                T_cam_board = (p.Y @ p.T_B_anchor)[None]  # T_G_anchor
            idx = np.maximum(g.pose, 0)
            R = T_cam_board[idx, :3, :3]
            pc = np.einsum("nij,nj->ni", R, g.obj) + T_cam_board[idx, :3, 3]
            e = (g.camera.project(pc) - g.uv) / g.sigma
            res.append(e.reshape(-1))
            if want_jac:
                jacs.append(self._jac_group(g, p, F, Jb, R, pc, idx))
        r = np.concatenate(res)
        J = np.concatenate(jacs) if want_jac else None
        return r, J

    def _jac_group(
        self, g: _Group, p: CalibParams, F: F64, Jb: F64 | None, R: F64, pc: F64, idx: I64
    ) -> F64:
        """Rows of one group: ``J_pi(p_cam) dp_cam/dparams / sigma``, assembled per block.

        Right perturbations (README section 4) give, with ``Exp(xi) p ~ p + rho - [p]x theta``:
        ``d p_W / d xi_X = [-I, [p_W]x]``; ``d p_cam / d xi_board = R_cam_board [I, -[p_k]x]``;
        ``d p_G / d xi_Y = R_Y [I, -[p_B]x]``; for ``fk(q + dq) ~ fk(q) Exp(J_b dq)``,
        ``d p_W / d dq = R_W_E [-I, [p_E]x] J_b`` and ``d p_G / d dq = R_G_E [I, -[p_E]x] J_b``.
        """
        n = len(g.obj)
        Jpi = g.camera.jacobian(pc) / g.sigma  # (n, 2, 3)
        out = np.zeros((n, 2, self.n_par))
        JR = Jpi @ R  # (n, 2, 3)
        board = np.concatenate([JR, -JR @ skew(g.obj)], axis=2)  # J_pi R [I, -[p_k]x]
        dq = list(self.dq_joints)
        if g.kind == WA:
            out[:, :, 0:3] = -Jpi
            out[:, :, 3:6] = Jpi @ skew(pc)
            out[:, :, 12:18] = board
            if dq:
                assert Jb is not None
                T_E_anchor = inv_se3(F) @ p.T_B_anchor
                pE = (
                    np.einsum("nij,nj->ni", T_E_anchor[idx, :3, :3], g.obj) + T_E_anchor[idx, :3, 3]
                )
                JRwe = Jpi @ p.X[:3, :3].T  # (n, 2, 3)
                A = np.concatenate([-JRwe, JRwe @ skew(pE)], axis=2)  # (n, 2, 6)
                out[:, :, 24:] = A @ Jb[idx][:, :, dq]
        elif g.kind == GF:
            pE = g.obj @ p.T_E_flag[:3, :3].T + p.T_E_flag[:3, 3]
            pB = np.einsum("nij,nj->ni", F[idx, :3, :3], pE) + F[idx, :3, 3]
            JRy = Jpi @ p.Y[:3, :3]
            out[:, :, 6:9] = JRy
            out[:, :, 9:12] = -JRy @ skew(pB)
            out[:, :, 18:24] = board
            if dq:
                assert Jb is not None
                JRge = JRy @ F[idx, :3, :3]
                A = np.concatenate([JRge, -JRge @ skew(pE)], axis=2)
                out[:, :, 24:] = A @ Jb[idx][:, :, dq]
        else:
            pB = g.obj @ p.T_B_anchor[:3, :3].T + p.T_B_anchor[:3, 3]
            JRy = Jpi @ p.Y[:3, :3]
            out[:, :, 6:9] = JRy
            out[:, :, 9:12] = -JRy @ skew(pB)
            out[:, :, 12:18] = board
        return out.reshape(2 * n, self.n_par)

    def sparsity(self) -> sparse.csr_matrix:
        """Block structure of the Jacobian (README objective: which sums touch which block)."""
        cols = {
            WA: [*range(0, 6), *range(12, 18)],
            GF: [*range(6, 12), *range(18, 24)],
            GA: [*range(6, 12), *range(12, 18)],
        }
        blocks = []
        for g in self.groups:
            S = np.zeros((2 * len(g.obj), self.n_par), dtype=np.int8)
            S[:, cols[g.kind]] = 1
            if g.kind != GA:
                S[:, 24:] = 1
            blocks.append(S)
        return sparse.csr_matrix(np.concatenate(blocks))

    # ------------------------------------------------------------------------- loss
    def loss(self) -> object:
        """Huber of the corner's squared whitened norm, IRLS weights, bootstrap multiplicity."""
        mult = self.mult
        huber = self.options.loss == "huber"

        def rho(z: F64) -> F64:
            zp = z[0::2] + z[1::2]
            out = np.empty((3, z.size))
            if huber:
                inl = zp <= 1.0
                r0 = np.where(inl, zp, 2.0 * np.sqrt(np.maximum(zp, 1.0)) - 1.0)
                r1 = np.where(inl, 1.0, 1.0 / np.sqrt(np.maximum(zp, 1.0)))
            else:
                r0, r1 = zp, np.ones_like(zp)
            out[0, 0::2] = out[0, 1::2] = 0.5 * mult * r0
            out[1, 0::2] = out[1, 1::2] = mult * r1
            out[2] = 0.0
            return out

        return rho

    def irls_weights(self, r: F64) -> F64:
        """Per-corner weights ``m_c psi'(z_c)`` at whitened residuals ``r``."""
        zn = np.sqrt(r[0::2] ** 2 + r[1::2] ** 2)
        if self.options.loss != "huber":
            return self.mult.copy()
        k = self.options.huber_k
        return self.mult * np.where(zn <= k, 1.0, k / np.maximum(zn, 1e-300))


@dataclass(frozen=True)
class ReprojStats:
    """Per-corner Euclidean pixel errors of one group of views.

    ``robust_rms = sqrt(median(|e|^2) / ln 2)`` equals the RMS for isotropic Gaussian
    errors and ignores up to half of the corners as outliers.
    """

    n: int
    rms: float
    robust_rms: float
    median: float
    p95: float
    max: float

    @staticmethod
    def of(err_px: F64) -> ReprojStats:
        e = np.linalg.norm(np.asarray(err_px, dtype=np.float64).reshape(-1, 2), axis=1)
        if e.size == 0:
            return ReprojStats(0, np.nan, np.nan, np.nan, np.nan, np.nan)
        return ReprojStats(
            int(e.size),
            float(np.sqrt(np.mean(e**2))),
            float(np.sqrt(np.median(e**2) / np.log(2.0))),
            float(np.median(e)),
            float(np.percentile(e, 95)),
            float(e.max()),
        )

    def as_dict(self) -> dict[str, float]:
        return {
            "n": self.n,
            "rms_px": self.rms,
            "robust_rms_px": self.robust_rms,
            "median_px": self.median,
            "p95_px": self.p95,
            "max_px": self.max,
        }


@dataclass(frozen=True)
class BAResult:
    """Output of :func:`solve_ba`; ``Sigma_GN`` follows :func:`param_labels` order."""

    params: CalibParams
    options: BAOptions
    success: bool
    message: str
    nfev: int
    cost: float
    n_corners: int
    n_params: int
    reduced_chi2: float
    Sigma_GN: F64 = field(repr=False)
    labels: tuple[str, ...] = ()
    errors_px: dict[str, F64] = field(default_factory=dict, repr=False)  # per kind (n, 2)
    error_views: dict[str, I64] = field(default_factory=dict, repr=False)  # per kind (n,)
    weights: dict[str, F64] = field(default_factory=dict, repr=False)  # IRLS weight per corner
    sigma_px: dict[str, float] = field(default_factory=dict)  # whitening scale per camera

    def robust_sigma(self) -> dict[str, float]:
        """Per-camera robust scale of the corner errors, ``sqrt(median(|e|^2) / (2 ln 2))``
        (the per-axis sigma of isotropic Gaussian errors; FK error included)."""
        out = {}
        for cam, kinds in (("W", ("W_anchor",)), ("G", ("G_flag", "G_anchor"))):
            e = [self.errors_px[k] for k in kinds if k in self.errors_px]
            if e:
                e2 = np.sum(np.concatenate(e) ** 2, axis=1)
                out[cam] = float(np.sqrt(np.median(e2) / (2.0 * np.log(2.0))))
        return out

    def stats(self, kind: str | None = None, inliers: bool = False) -> ReprojStats:
        """Pixel-error statistics of the fitted views (all kinds if ``kind`` is None);
        ``inliers=True`` keeps corners with full Huber weight."""
        keys = list(self.errors_px) if kind is None else [kind]
        errs = []
        for k in keys:
            e = self.errors_px.get(k, np.zeros((0, 2)))
            if inliers:
                e = e[self.weights[k] >= 1.0 - 1e-12]
            errs.append(e)
        return ReprojStats.of(np.concatenate(errs) if errs else np.zeros((0, 2)))

    def marginal(self, names: tuple[str, ...] = ("X", "Y", "dq")) -> tuple[F64, tuple[str, ...]]:
        """Sub-covariance of the named blocks (``X``, ``Y``, ``anchor``, ``flag``, ``dq``)."""
        sel = [i for i, lab in enumerate(self.labels) if lab.split(".")[0] in names]
        return self.Sigma_GN[np.ix_(sel, sel)], tuple(self.labels[i] for i in sel)


def solve_ba(
    data: CalibData,
    init: CalibParams,
    robot: SO101,
    options: BAOptions | None = None,
    *,
    view_weights: ArrayLike | None = None,
    corner_weights: dict[int, ArrayLike] | None = None,
) -> BAResult:
    """Solve the joint BA from ``init`` (README section 5); see the module docstring.

    ``view_weights`` are bootstrap multiplicities (0 drops a view); ``corner_weights`` maps a
    view index to per-corner multiplicities that replace its view weight. ``robot`` provides
    ``fk`` and the body Jacobian; its own X is not used.
    """
    opt = BAOptions() if options is None else options
    if opt.loss not in ("huber", "linear"):
        raise ValueError(f"unknown loss {opt.loss!r}")
    prob = _Problem(data, robot, opt, view_weights, corner_weights=corner_weights)
    ref = init
    if not opt.fit_delta_q:
        ref = replace(init, delta_q=init.delta_q.copy())
    f_scale = opt.huber_k if opt.loss == "huber" else 1.0
    x0 = np.zeros(prob.n_par)

    def fun(x: F64) -> F64:
        return prob.evaluate(x, ref, False)[0]

    def jac(x: F64) -> F64:
        J = prob.evaluate(x, ref, True)[1]
        assert J is not None
        return J

    common = {
        "loss": prob.loss(),
        "f_scale": f_scale,
        "ftol": opt.tol,
        "xtol": opt.tol,
        "gtol": opt.tol,
        "max_nfev": opt.max_nfev,
        "x_scale": opt.x_scale,
        "method": "trf",
    }
    if opt.jacobian == "analytic":
        sol = least_squares(fun, x0, jac=jac, tr_solver=opt.tr_solver, **common)
    elif opt.jacobian in ("2-point", "3-point"):
        sol = least_squares(
            fun, x0, jac=opt.jacobian, jac_sparsity=prob.sparsity(), tr_solver="lsmr", **common
        )
    else:
        raise ValueError(f"unknown jacobian mode {opt.jacobian!r}")
    params = ref.retract(sol.x, prob.dq_joints)
    # Re-centre at the solution: the Jacobian of the local perturbation is exact at xi = 0.
    r, J = prob.evaluate(np.zeros(prob.n_par), params, True)
    assert J is not None
    w = prob.irls_weights(r)
    wr = np.repeat(w, 2)
    H = J.T @ (wr[:, None] * J)
    dof = max(2.0 * prob.mult.sum() - prob.n_par, 1.0)
    s2 = float(np.sum(wr * r**2) / dof)
    Sigma = s2 * np.linalg.pinv(H)
    errors, views, weights = {}, {}, {}
    start = 0
    for g in prob.groups:
        n = len(g.obj)
        name = KIND_NAMES[g.kind]
        errors[name] = r[2 * start : 2 * (start + n)].reshape(n, 2) * g.sigma
        views[name] = g.view
        weights[name] = w[start : start + n] / np.maximum(g.mult, 1e-300)
        start += n
    return BAResult(
        params=params,
        options=opt,
        success=bool(sol.success),
        message=str(sol.message),
        nfev=int(sol.nfev),
        cost=float(sol.cost),
        n_corners=prob.n_corners,
        n_params=prob.n_par,
        reduced_chi2=s2,
        Sigma_GN=Sigma,
        labels=param_labels(prob.dq_joints),
        errors_px=errors,
        error_views=views,
        weights=weights,
        sigma_px={c: opt.sigma(data, c) for c in ("W", "G")},
    )


def reprojection_errors(
    data: CalibData, params: CalibParams, robot: SO101, *, use_g_anchor: bool = True
) -> dict[str, tuple[F64, I64]]:
    """Pixel errors ``pi(p) - u`` of every view under ``params`` (no fitting), per kind:
    ``{kind name: (errors (n, 2), view index (n,))}``; kinds without views are absent."""
    opt = BAOptions(fit_delta_q=False, use_g_anchor=use_g_anchor)
    prob = _Problem(data, robot, opt, require_both=False)
    out: dict[str, tuple[F64, I64]] = {}
    if not prob.groups:
        return out
    r, _ = prob.evaluate(np.zeros(prob.n_par), params, False)
    start = 0
    for g in prob.groups:
        n = len(g.obj)
        out[KIND_NAMES[g.kind]] = (r[2 * start : 2 * (start + n)].reshape(n, 2) * g.sigma, g.view)
        start += n
    return out
