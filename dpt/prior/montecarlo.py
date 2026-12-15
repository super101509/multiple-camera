"""Monte Carlo reference for the M2 covariance (README section 6, M2).

README M2: "Monte Carlo with >= 256 samples is the offline reference" for the first-order
``S_i``. This module draws every error source of the M2 model and pushes it through the
exact nonlinear chain of :func:`dpt.prior.projection.predict_exact`:

* shared errors ``c ~ N(0, Sigma_c)``: ``X Exp(xi_X)``, ``Y Exp(xi_Y)``, the FK error
  (tier 0: ``T_B_E Exp(xi_E)``; tier 1: ``fk(q + dq)``), the latency error
  (``fk(q - q_dot d_delta)``) and the G depth scale (true centre ``(1 + s_G) mu``);
* fruit-specific errors: ledger error ``N(0, Sigma_i)``, radius error ``N(0, sigma_r^2)``;
* measurement noise: pixel noise ``N(0, R_det)`` and wrist depth noise ``sigma_zW``.

Without an ``fk`` callable the joint-space terms use the first-order flange twist
``J_b (dq - q_dot d_delta)``; with ``fk`` (batched, ``(..., 5) -> (..., 4, 4)``) they use
the exact chain. Single frame only (frame-level inputs unbatched).
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import exp_se3
from dpt.prior.errors import ErrorModel
from dpt.prior.projection import predict_exact

F64 = NDArray[np.float64]


def sample_gaussian(cov: ArrayLike, n: int, rng: np.random.Generator) -> F64:
    """``n`` zero-mean draws with a possibly singular PSD covariance (eigen factor)."""
    cov = np.asarray(cov, dtype=np.float64)
    w, V = np.linalg.eigh(0.5 * (cov + cov.T))
    L = V * np.sqrt(np.clip(w, 0.0, None))
    return rng.standard_normal((n, cov.shape[-1])) @ L.T


def sample_shared_errors(model: ErrorModel, n: int, rng: np.random.Generator) -> F64:
    """Draws of ``c = [xi_X; xi_Y; xi_E|dq; d_delta; s_G]``, shape ``(n, n_c)``."""
    return sample_gaussian(model.Sigma_c(), n, rng)


def perturbed_chain(
    c: ArrayLike,
    model: ErrorModel,
    T_B_E: ArrayLike,
    X: ArrayLike,
    Y: ArrayLike,
    *,
    J_b: ArrayLike,
    q_dot: ArrayLike,
    fk: Callable[[F64], F64] | None = None,
    q: ArrayLike | None = None,
) -> tuple[F64, F64, F64, F64]:
    """Apply shared errors ``c`` (``(..., n_c)``) to the chain; returns ``(T_B_E, X, Y, 1 + s_G)``.

    The perturbations follow README section 4 (right perturbations) and README M2: X and Y
    by ``Exp(xi)``, the flange by ``Exp(xi_E)``, joint noise and latency in joint space
    (``q + dq - q_dot d_delta``, exact with ``fk`` and ``q``, else to first order through
    ``J_b``).
    """
    c = np.asarray(c, dtype=np.float64)
    sl = model.c_slices()
    X_t = np.asarray(X, dtype=np.float64) @ exp_se3(c[..., sl["X"]])
    Y_t = np.asarray(Y, dtype=np.float64) @ exp_se3(c[..., sl["Y"]])
    d_delta = c[..., sl["latency"]]
    dq = -np.asarray(q_dot, dtype=np.float64) * d_delta
    if "fk_q" in sl:
        dq = dq + c[..., sl["fk_q"]]
    if fk is not None:
        if q is None:
            raise ValueError("an exact fk needs the joint vector q")
        T = fk(np.asarray(q, dtype=np.float64) + dq)
    else:
        xi = (np.asarray(J_b, dtype=np.float64) @ dq[..., None])[..., 0]
        T = np.asarray(T_B_E, dtype=np.float64) @ exp_se3(xi)
    if "fk_E" in sl:
        T = T @ exp_se3(c[..., sl["fk_E"]])
    scale = 1.0 + c[..., sl["depth_scale"]][..., 0]
    return T, X_t, Y_t, scale


def sample_innovations(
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
    n: int,
    rng: np.random.Generator,
    radius: ArrayLike | None = None,
    with_depth: bool = False,
    fk: Callable[[F64], F64] | None = None,
    q: ArrayLike | None = None,
    include_measurement_noise: bool = True,
) -> F64:
    """Monte Carlo innovations ``measurement - prediction``, shape ``(n, N, m)``.

    The prediction is the noise-free chain at the nominal poses and the ledger mean; the
    sample covariance of the result is the reference for ``S_i`` (README M2). All entries of
    one draw share the same ``c``, so cross-entry statistics (for example of
    ``u_i - u_j`` for twins) are meaningful.
    """
    mu_G = np.asarray(mu_G, dtype=np.float64)
    Sigma_G = np.asarray(Sigma_G, dtype=np.float64)
    N = mu_G.shape[0]
    if with_depth and radius is None:
        raise ValueError("with_depth needs the fruit radius")
    r_hat = np.zeros(N) if radius is None else np.broadcast_to(np.asarray(radius, float), (N,))
    u0, zs0, _ = predict_exact(mu_G, T_B_E, X, Y, cam, r_hat, model.kappa_W)

    c = sample_shared_errors(model, n, rng)
    T_t, X_t, Y_t, scale = perturbed_chain(c, model, T_B_E, X, Y, J_b=J_b, q_dot=q_dot, fk=fk, q=q)
    e_mu = np.stack([sample_gaussian(Sigma_G[i], n, rng) for i in range(N)], axis=1)
    mu_true = scale[:, None, None] * (mu_G[None] + e_mu)
    r_true = r_hat[None] + model.sigma_r * rng.standard_normal((n, N))
    u, z_s, _ = predict_exact(mu_true, T_t, X_t, Y_t, cam, r_true, model.kappa_W)
    if include_measurement_noise:
        u = u + sample_gaussian(model.R_det, n * N, rng).reshape(n, N, 2)
    nu_u = u - u0[None]
    if not with_depth:
        return nu_u
    if include_measurement_noise:
        z_s = z_s + model.w_depth_sigma(z_s) * rng.standard_normal(z_s.shape)
    return np.concatenate([nu_u, (z_s - zs0[None])[..., None]], axis=-1)
