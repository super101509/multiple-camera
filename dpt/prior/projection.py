"""M2 kinematic projection prior with first-order propagated covariance (README section 6, M2).

For every ledger entry ``i`` (fruit centre ``mu_i`` with covariance ``Sigma_i`` in G) M2
predicts the wrist-camera point ``p_W = X^-1 T_E_B Y^-1 mu_i``, the pixel
``u_hat = pi_W(p_W)``, the predicted surface depth ``z_hat_s = e3^T p_W - kappa_W r_i``
and the innovation covariance

    S_i = J_mu Sigma_i J_mu^T + A_i Sigma_c A_i^T + R (+ depth-row terms with RGB-D),

where ``A_i = [J_X J_Y J_E|J_q J_t v J_mu mu_i]`` is the shared-error Jacobian and
``Sigma_c`` the covariance of ``c = [xi_X; xi_Y; xi_E|dq; d_delta; s_G]`` (README M2,
"Shared errors", ADR-037, ADR-063). With ``Sigma_c`` block diagonal apart from the X-Y
block, ``A_i Sigma_c A_i^T`` equals the README display
``[J_X J_Y] Sigma_XY [J_X J_Y]^T + J_q Sigma_q J_q^T (or J_E Sigma_EE J_E^T)
+ sigma_delta^2 (J_t v)(J_t v)^T + sigma_s^2 (J_mu mu)(J_mu mu)^T``.

Jacobians (README M2, "Jacobians and derivation"), with ``[a]_x`` the skew matrix:

* ``J_mu = J_pi R_WG``
* ``J_X = J_pi [-I  [p_W]_x]`` (right perturbation of X, twist in W)
* ``J_E = J_pi R_WE [-I  [p_E]_x]`` (right perturbation of ``T_B_E``, twist in E)
* ``J_q = J_E J_b(q)`` (``J_b`` the 6x5 body Jacobian of E, rows ``[v; omega]``)
* ``J_Y = J_pi R_WB [-I  [p_B]_x]`` (right perturbation of Y, twist in B)
* ``J_t v = -J_E J_b(q) q_dot`` (latency error ``d_delta``)
* ``d u / d s_G = J_mu mu`` (true centre ``(1 + s_G) mu``)

With wrist depth ``J_pi`` is replaced by ``H = [J_pi; e3^T]`` and the depth entry adds
``kappa_W^2 sigma_r^2 + sigma_zW(z_hat_s)^2``; ``sigma_zW`` is evaluated at the predicted
surface depth because the D405 measures the surface.

Everything is batched: frame-level inputs (``T_B_E``, ``J_b``, ``q_dot``, ``X``, ``Y``) have
shape ``(..., 4, 4)`` etc., entry-level inputs (``mu_G``, ``Sigma_G``, ``radius``) have
shape ``(..., N, 3)`` etc., and leading dimensions broadcast. Robot-specific code
(``fk``, ``body_jacobian``) is supplied by the caller (``dpt.platform``).

First order only: README M2 switches to the unscented transform when
``eta = sigma_z / z_hat > 0.1`` or near the image border (ADR-037, test M2-A5); that switch
is not implemented here (planned, WP2.8), so B5p and ``W*_prop`` are first order at G0
(README section 9, ADR-070). :mod:`dpt.prior.montecarlo` gives the Monte Carlo reference.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import inv_se3, skew, transform_points
from dpt.prior.errors import ErrorModel

F64 = NDArray[np.float64]


def _f64(x: ArrayLike) -> F64:
    return np.asarray(x, dtype=np.float64)


def _point_perturbation_jacobian(p: F64) -> F64:
    """``d p / d xi = [-I  [p]_x]`` for ``p -> Exp(-xi) p`` (README M2), shape ``(..., 3, 6)``."""
    out = np.zeros(p.shape[:-1] + (3, 6))
    out[..., :, :3] = -np.eye(3)
    out[..., :, 3:] = skew(p)
    return out


def _mT(a: F64) -> F64:
    return np.swapaxes(a, -1, -2)


@dataclass(frozen=True, eq=False)
class Projection:
    """Output of :func:`project_entries`; ``m`` is 2 (RGB) or 3 (RGB-D) innovation rows.

    Attributes:
        with_depth: True if the innovation is ``(u, v, z^s)``.
        p_W, p_E, p_B: fruit centre in W, E and B, shape ``(..., N, 3)``.
        u_hat: predicted pixel centre, ``(..., N, 2)``.
        z_hat: predicted centre depth ``e3^T p_W``, ``(..., N)``.
        z_hat_s: predicted surface depth ``z_hat - kappa_W r`` (NaN without radius).
        r_px: predicted apparent radius ``f_x r / z_hat`` in px (NaN without radius).
        J_mu: ``(..., N, m, 3)``; J_X, J_Y, J_E: ``(..., N, m, 6)``; J_q: ``(..., N, m, 5)``.
        Jtv: ``J_t v``, ``(..., N, m)``; J_s: ``J_mu mu``, ``(..., N, m)``.
        A: shared-error Jacobian, ``(..., N, m, n_c)``.
        Sigma_c: ``(n_c, n_c)``; c_slices: group name -> slice of ``c``.
        S_ledger: ``J_mu Sigma_i J_mu^T``, ``(..., N, m, m)``.
        S_extra: depth-row terms ``kappa_W^2 sigma_r^2 + sigma_zW^2`` (zero for RGB).
        R: detection noise padded to ``(m, m)`` (depth row zero).
        S: full innovation covariance ``S_ledger + S_extra + A Sigma_c A^T + R``.
    """

    with_depth: bool
    p_W: F64
    p_E: F64
    p_B: F64
    u_hat: F64
    z_hat: F64
    z_hat_s: F64
    r_px: F64
    J_mu: F64
    J_X: F64
    J_Y: F64
    J_E: F64
    J_q: F64
    Jtv: F64
    J_s: F64
    A: F64
    Sigma_c: F64
    c_slices: dict[str, slice]
    S_ledger: F64
    S_extra: F64
    R: F64
    S: F64

    @property
    def m(self) -> int:
        """Innovation dimension (2 for RGB, 3 for RGB-D)."""
        return 3 if self.with_depth else 2

    @property
    def S_indep(self) -> F64:
        """Entry-specific, independent part ``J_mu Sigma_i J_mu^T`` + depth-row terms (no R).

        Plus the detection noise ``R_k``, this is ``E_k``: M5's common-correction GLS weights a
        matched pair by ``E_k^-1`` (README M5, ADR-071;
        :func:`dpt.assoc.per_frame.gls_common_correction`).
        """
        return self.S_ledger + self.S_extra

    @property
    def S_shared(self) -> F64:
        """Shared part ``A_i Sigma_c A_i^T``."""
        return self.A @ self.Sigma_c @ _mT(self.A)


def predict_exact(
    mu_G: ArrayLike,
    T_B_E: ArrayLike,
    X: ArrayLike,
    Y: ArrayLike,
    cam: PinholeCamera,
    radius: ArrayLike | None = None,
    kappa_W: ArrayLike = 1.0,
) -> tuple[F64, F64, F64]:
    """Exact nonlinear chain ``u = pi_W(X^-1 T_E_B Y^-1 mu)`` (README M2; test M2-A1 reference).

    Returns ``(u, z_s, p_W)`` with ``z_s = e3^T p_W - kappa_W r`` (``z_s`` is the centre
    depth when ``radius`` is None). Frame-level poses broadcast over the entry axis.
    """
    mu_G = _f64(mu_G)
    T_W_G = inv_se3(_f64(Y) @ _f64(T_B_E) @ _f64(X))
    p_W = transform_points(T_W_G[..., None, :, :], mu_G)
    z_s = p_W[..., 2].copy()
    if radius is not None:
        z_s = z_s - _f64(kappa_W) * _f64(radius)
    return cam.project(p_W), z_s, p_W


def project_entries(
    mu_G: ArrayLike,
    Sigma_G: ArrayLike,
    T_B_E: ArrayLike,
    X: ArrayLike,
    Y: ArrayLike,
    cam: PinholeCamera,
    model: ErrorModel,
    *,
    J_b: ArrayLike,
    q_dot: ArrayLike,
    radius: ArrayLike | None = None,
    with_depth: bool = False,
) -> Projection:
    """Predict every ledger entry in the wrist frame with first-order covariance (README M2).

    Args:
        mu_G: ledger means in G, ``(..., N, 3)`` (m).
        Sigma_G: ledger covariances in G, ``(..., N, 3, 3)`` (m^2), fruit-specific part only
            when ``model.sigma_s > 0`` (README M2, ADR-063).
        T_B_E: flange pose ``fk(q(t - delta_W))``, ``(..., 4, 4)``.
        X: hand-eye ``T_E_W``, ``(..., 4, 4)``.
        Y: robot-world ``T_G_B``, ``(..., 4, 4)``.
        cam: W intrinsics after undistortion.
        model: error model (``Sigma_XY``, FK tier, latency, depth scale, noise terms).
        J_b: 6x5 body Jacobian of E at ``q``, rows ``[v; omega]``, ``(..., 6, 5)``;
            ``fk(q + dq) ~ fk(q) Exp(J_b dq)``.
        q_dot: joint rates in rad/s, ``(..., 5)``.
        radius: fruit radii ``r_i`` in m, ``(..., N)``; required with ``with_depth``.
        with_depth: RGB-D innovation ``(u, v, z^s)`` with ``H = [J_pi; e3^T]``.

    Returns:
        A :class:`Projection` with every Jacobian, ``A_i``, ``Sigma_c`` and ``S_i``.
    """
    mu_G = _f64(mu_G)
    Sigma_G = _f64(Sigma_G)
    T_B_E = _f64(T_B_E)
    J_b = _f64(J_b)
    q_dot = _f64(q_dot)
    if mu_G.shape[-1] != 3 or Sigma_G.shape[-2:] != (3, 3):
        raise ValueError("mu_G must be (..., N, 3) and Sigma_G (..., N, 3, 3)")
    if J_b.shape[-2:] != (6, 5) or q_dot.shape[-1] != 5:
        raise ValueError("J_b must be (..., 6, 5) and q_dot (..., 5)")
    if with_depth and radius is None:
        raise ValueError("with_depth needs the fruit radius (z_hat_s = z - kappa_W r)")

    T_E_B = inv_se3(T_B_E)
    T_W_E = inv_se3(_f64(X))
    T_B_G = inv_se3(_f64(Y))
    T_W_B = T_W_E @ T_E_B
    T_W_G = T_W_B @ T_B_G

    # Points along the chain; frame-level poses get an entry axis.
    p_B = transform_points(T_B_G[..., None, :, :], mu_G)
    p_E = transform_points(T_E_B[..., None, :, :], p_B)
    p_W = transform_points(T_W_E[..., None, :, :], p_E)

    m = 3 if with_depth else 2
    H = cam.jacobian_with_depth(p_W)[..., :m, :]  # J_pi or [J_pi; e3^T]
    J_mu = H @ T_W_G[..., None, :3, :3]
    J_X = H @ _point_perturbation_jacobian(p_W)
    J_E = H @ T_W_E[..., None, :3, :3] @ _point_perturbation_jacobian(p_E)
    J_Y = H @ T_W_B[..., None, :3, :3] @ _point_perturbation_jacobian(p_B)
    J_q = J_E @ J_b[..., None, :, :]
    v_E = (J_b @ q_dot[..., None])[..., 0]  # body twist rate of E, [v; omega]
    Jtv = -(J_E @ v_E[..., None, :, None])[..., 0]
    J_s = (J_mu @ mu_G[..., None])[..., 0]

    blocks = [J_X, J_Y]
    if model.Sigma_EE is not None:
        blocks.append(J_E)
    if model.Sigma_q is not None:
        blocks.append(J_q)
    batch = np.broadcast_shapes(*(b.shape[:-1] for b in blocks), Jtv.shape, J_s.shape)
    blocks = [np.broadcast_to(b, batch + b.shape[-1:]) for b in blocks]
    blocks += [np.broadcast_to(Jtv, batch)[..., None], np.broadcast_to(J_s, batch)[..., None]]
    A = np.concatenate(blocks, axis=-1)
    Sigma_c = model.Sigma_c()

    S_ledger = J_mu @ Sigma_G @ _mT(J_mu)
    R = np.zeros((m, m))
    R[:2, :2] = model.R_det
    u_hat = cam.project(p_W)
    z_hat = p_W[..., 2]
    if radius is not None:
        r = _f64(radius)
        z_hat_s = z_hat - model.kappa_W * r
        r_px = cam.fx * r / z_hat
    else:
        z_hat_s = np.full(z_hat.shape, np.nan)
        r_px = np.full(z_hat.shape, np.nan)
    entry_batch = np.broadcast_shapes(S_ledger.shape[:-2], A.shape[:-2], z_hat_s.shape)
    S_extra = np.zeros(entry_batch + (m, m))
    if with_depth:
        S_extra[..., 2, 2] = (model.kappa_W * model.sigma_r) ** 2 + model.w_depth_sigma(
            z_hat_s
        ) ** 2
    S = S_ledger + S_extra + A @ Sigma_c @ _mT(A) + R
    S = 0.5 * (S + _mT(S))
    return Projection(
        with_depth=with_depth,
        p_W=p_W,
        p_E=p_E,
        p_B=p_B,
        u_hat=u_hat,
        z_hat=z_hat,
        z_hat_s=z_hat_s,
        r_px=r_px,
        J_mu=J_mu,
        J_X=J_X,
        J_Y=J_Y,
        J_E=J_E,
        J_q=J_q,
        Jtv=Jtv,
        J_s=J_s,
        A=A,
        Sigma_c=Sigma_c,
        c_slices=model.c_slices(),
        S_ledger=S_ledger,
        S_extra=S_extra,
        R=R,
        S=S,
    )


def stacked_covariance(proj: Projection) -> F64:
    """Joint covariance of all ``N`` innovations of one frame, ``(..., N m, N m)``.

    Diagonal blocks are ``S_i``; off-diagonal blocks are ``A_i Sigma_c A_j^T`` because the
    shared errors are common to all entries (README M2, "Shared errors"). The README
    expression ``Cov(u_i - u_j) = J_mu,i Sigma_i J_mu,i^T + J_mu,j Sigma_j J_mu,j^T
    + (A_i - A_j) Sigma_c (A_i - A_j)^T`` (plus measurement noise) follows from it.
    """
    A = proj.A
    N, m, n_c = A.shape[-3:]
    A_st = A.reshape(A.shape[:-3] + (N * m, n_c))
    out = A_st @ proj.Sigma_c @ _mT(A_st)
    indep = proj.S_indep + proj.R
    for i in range(N):
        out[..., i * m : (i + 1) * m, i * m : (i + 1) * m] += indep[..., i, :, :]
    return out


def _group_label(g: str, h: str) -> str:
    if g == h:
        return {"fk_E": "fk", "fk_q": "fk"}.get(g, g)
    pair = {g, h}
    if pair == {"X", "Y"}:
        return "XY_cross"
    if pair == {"fk_E", "fk_q"}:
        return "fk"
    return "cross_other"


def _row_contributions(proj: Projection, rows: slice) -> dict[str, F64]:
    """Per-term contributions to ``sum_r S[r, r]`` over ``rows`` (README section 9 outputs)."""
    A = proj.A[..., rows, :]
    out: dict[str, F64] = {}

    def add(key: str, val: F64) -> None:
        out[key] = out[key] + val if key in out else val

    add("ledger", np.einsum("...rr->...", proj.S_ledger[..., rows, rows]))
    for g, sg in proj.c_slices.items():
        for h, sh in proj.c_slices.items():
            block = proj.Sigma_c[sg, sh]
            if not np.any(block):
                continue
            val = np.einsum("...ra,ab,...rb->...", A[..., sg], block, A[..., sh])
            add(_group_label(g, h), val)
    return out


def trace_contributions(proj: Projection) -> dict[str, F64]:
    """Contribution of each error term to ``tr S`` on the 2x2 pixel block, in px^2.

    README section 9 asks for "each error term's share of tr S"; the trace is taken on
    the pixel block (as README section 5 defines ``eta_FK``) so that px^2 and m^2 are not
    mixed. Keys: ``ledger``, ``X``, ``Y``, ``XY_cross``, ``fk`` (tier 0 and/or tier 1),
    ``latency``, ``depth_scale``, ``cross_other`` (X/Y-FK cross terms, if any) and
    ``detection``; zero terms are omitted. Values have shape ``(..., N)`` and sum to
    ``tr S[:2, :2]``.
    """
    out = _row_contributions(proj, slice(0, 2))
    out["detection"] = np.full(proj.S.shape[:-2], np.trace(proj.R[:2, :2]))
    return out


def depth_contributions(proj: Projection) -> dict[str, F64]:
    """Contribution of each error term to the depth variance ``S[2, 2]`` (m^2), RGB-D only.

    Keys as in :func:`trace_contributions` (without ``detection``, which has no depth row)
    plus ``depth_extra``, the sum ``kappa_W^2 sigma_r^2 + sigma_zW(z_hat_s)^2``.
    """
    if not proj.with_depth:
        raise ValueError("depth contributions need a projection with_depth=True")
    out = _row_contributions(proj, slice(2, 3))
    out["depth_extra"] = proj.S_extra[..., 2, 2].copy()
    return out


def trace_shares(proj: Projection) -> dict[str, F64]:
    """Each term's share of ``tr S`` on the pixel block; shares sum to 1 (README section 9)."""
    contrib = trace_contributions(proj)
    total = np.trace(proj.S[..., :2, :2], axis1=-2, axis2=-1)
    return {k: v / total for k, v in contrib.items()}
