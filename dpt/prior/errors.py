"""Error model of the M2 projection prior (README section 6, M2; section 5, M0).

The error model collects every input of the propagated covariance ``S_i`` except the
ledger term: the joint hand-eye / robot-world covariance ``Sigma_XY``, the FK chain
error (tier 0: a flange twist ``Sigma_EE``; tier 1: joint noise ``Sigma_q``), the
latency std ``sigma_delta``, the G depth-scale std ``sigma_s``, the wrist detection
noise ``R_det``, the wrist depth noise ``sigma_zW(Z)`` and the surface-to-centre terms
``kappa_W`` and ``sigma_r``.

Shared errors (README M2, "Shared errors", ADR-037 and ADR-063) are stacked as

    c = [xi_X (6); xi_Y (6); xi_E (6, tier 0 flange twist); dq (5, tier 1); d_delta; s_G]

where absent FK blocks are dropped, so ``c`` has 20 values with a tier-0 flange twist
and 19 with tier-1 joint noise, as in the README. Supplying both FK blocks is allowed
(README M2: a flange term ``J_E Sigma_EE J_E^T`` "is added if M0 shows that FK error is
not explained by joint noise"); ``c`` then has 25 values.

Conventions (README section 4): ``xi_X`` is a right perturbation of ``X = T_E_W``
(expressed in W), ``xi_Y`` a right perturbation of ``Y = T_G_B`` (expressed in B) and
``xi_E`` a right perturbation of ``T_B_E = fk(q)`` (expressed in E); twists are
``[rho; theta]`` (translation first). ``s_G`` is a relative G depth-scale error defined
so that the true fruit centre is ``(1 + s_G) * mu_G``; then ``d u / d s_G = J_mu mu``
exactly as in README M2.

Every number in :func:`prior_error_model` is a design-time estimate (est.), to be
replaced by the G0 day 5-8 measurements; no value is hard-coded in the algorithms.
:func:`error_model_from_covariances` builds the same tier-0 model from full covariance
matrices (the measured errors of README section 9, days 13-14; ADR-070 D12, used by
``sim.g0.measured``): ``Sigma_XY`` with its X-Y cross block and a full ``Sigma_EE``.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike, NDArray

F64 = NDArray[np.float64]

#: Names of the shared-error groups, in the order they appear in ``c``.
GROUP_ORDER: tuple[str, ...] = ("X", "Y", "fk_E", "fk_q", "latency", "depth_scale")


@dataclass(frozen=True)
class QuadraticDepthNoise:
    """Depth noise ``sigma(Z) = a + b Z^2`` in metres, with ``Z`` in metres (README M0.2).

    README section 5 (M0.2) fits this form for G and W. With ``a`` in m and ``b`` in
    1/m, ``sigma_z(D) = 2.2 + 10.0 D^2`` mm (README section 9, G) is ``a = 2.2e-3``,
    ``b = 10.0e-3``; the W prior ``0.5 + 20 Z^2`` mm (est.) is ``a = 0.5e-3``, ``b = 20e-3``.
    """

    a: float
    b: float

    def __call__(self, z: ArrayLike) -> F64:
        z = np.asarray(z, dtype=np.float64)
        return self.a + self.b * z**2

    def distance_for_sigma(self, sigma: ArrayLike) -> F64:
        """Distance ``Z`` at which the model gives ``sigma`` (``Z = sqrt((sigma - a) / b)``).

        README section 9: each G0 grid cell fixes ``sigma_z^G`` and derives ``D`` this way.
        """
        sigma = np.asarray(sigma, dtype=np.float64)
        return np.sqrt((sigma - self.a) / self.b)


def diag_pose_cov(sigma_t: float, sigma_r: float) -> F64:
    """6x6 diagonal twist covariance, ``sigma_t`` (m) per translation axis, ``sigma_r`` (rad)."""
    return np.diag([sigma_t**2] * 3 + [sigma_r**2] * 3).astype(np.float64)


def _as_matrix(a: ArrayLike, shape: tuple[int, int], name: str) -> F64:
    m = np.asarray(a, dtype=np.float64)
    if m.shape != shape:
        raise ValueError(f"{name} must have shape {shape}, got {m.shape}")
    if not np.allclose(m, m.T, rtol=1e-9, atol=1e-15):
        raise ValueError(f"{name} must be symmetric")
    return m


@dataclass(frozen=True, eq=False)
class ErrorModel:
    """Inputs of ``S_i`` other than the ledger covariance (README M2 and section 5).

    Attributes:
        Sigma_XY: 12x12 covariance of ``[xi_X; xi_Y]`` (``xi_X`` in W, ``xi_Y`` in B), the
            joint bootstrap covariance of M0.3 with its cross block (ADR-063).
        R_det: 2x2 wrist detection-noise covariance in px^2 (nominal; M5 may pass a
            per-detection ``R_j``).
        Sigma_EE: optional 6x6 tier-0 flange-twist covariance (right perturbation of
            ``T_B_E``, twist in E).
        Sigma_q: optional 5x5 tier-1 effective joint-noise covariance (rad^2).
        Sigma_XY_fk: optional cross covariance between ``[xi_X; xi_Y]`` and the FK
            block(s) ``[xi_E; dq]`` (12 x n_fk); README M2 calls the joint block
            ``Sigma_XYq`` (the BA bootstrap ``Sigma_XY_Delta`` plus ``Sigma_q``). Zero if None.
        sigma_delta: latency std in s, ``sqrt(sigma_offset^2 + sigma_jitter^2)`` (README M2).
        sigma_s: std of the relative G depth-scale error ``s_G`` (dimensionless).
        w_depth_sigma: callable ``Z -> sigma_zW(Z)`` in m for the wrist surface depth.
        kappa_W: wrist surface-to-centre factor (``z_hat_s = z - kappa_W r``).
        sigma_r: fruit-radius std in m (enters the depth row as ``kappa_W^2 sigma_r^2``).
    """

    Sigma_XY: F64
    R_det: F64
    Sigma_EE: F64 | None = None
    Sigma_q: F64 | None = None
    Sigma_XY_fk: F64 | None = None
    sigma_delta: float = 0.0
    sigma_s: float = 0.0
    w_depth_sigma: Callable[[F64], F64] = field(
        default_factory=lambda: QuadraticDepthNoise(0.0, 0.0)
    )
    kappa_W: float = 1.0
    sigma_r: float = 0.0

    def __post_init__(self) -> None:
        object.__setattr__(self, "Sigma_XY", _as_matrix(self.Sigma_XY, (12, 12), "Sigma_XY"))
        object.__setattr__(self, "R_det", _as_matrix(self.R_det, (2, 2), "R_det"))
        if self.Sigma_EE is not None:
            object.__setattr__(self, "Sigma_EE", _as_matrix(self.Sigma_EE, (6, 6), "Sigma_EE"))
        if self.Sigma_q is not None:
            object.__setattr__(self, "Sigma_q", _as_matrix(self.Sigma_q, (5, 5), "Sigma_q"))
        if self.Sigma_XY_fk is not None:
            cross = np.asarray(self.Sigma_XY_fk, dtype=np.float64)
            if cross.shape != (12, self.n_fk):
                raise ValueError(f"Sigma_XY_fk must be (12, {self.n_fk}), got {cross.shape}")
            object.__setattr__(self, "Sigma_XY_fk", cross)
        if self.sigma_delta < 0 or self.sigma_s < 0 or self.sigma_r < 0:
            raise ValueError("standard deviations must be non-negative")

    @property
    def tier(self) -> int:
        """FK tier: 0 (flange twist only), 1 (joint noise only), or 1 with a flange term."""
        return 1 if self.Sigma_q is not None else 0

    @property
    def n_fk(self) -> int:
        """Number of FK parameters in ``c`` (6 for tier 0, 5 for tier 1, 11 for both)."""
        return (6 if self.Sigma_EE is not None else 0) + (5 if self.Sigma_q is not None else 0)

    @property
    def n_c(self) -> int:
        """Length of the shared-error vector ``c`` (20 for tier 0, 19 for tier 1)."""
        return 12 + self.n_fk + 2

    def c_slices(self) -> dict[str, slice]:
        """Slices of each shared-error group inside ``c`` (groups absent here are omitted)."""
        out: dict[str, slice] = {"X": slice(0, 6), "Y": slice(6, 12)}
        k = 12
        if self.Sigma_EE is not None:
            out["fk_E"] = slice(k, k + 6)
            k += 6
        if self.Sigma_q is not None:
            out["fk_q"] = slice(k, k + 5)
            k += 5
        out["latency"] = slice(k, k + 1)
        out["depth_scale"] = slice(k + 1, k + 2)
        return out

    def Sigma_c(self) -> F64:
        """Covariance of ``c``: ``blkdiag(Sigma_XYq, sigma_delta^2, sigma_s^2)`` (README M2)."""
        n = self.n_c
        out = np.zeros((n, n))
        out[:12, :12] = self.Sigma_XY
        sl = self.c_slices()
        if self.Sigma_EE is not None:
            out[sl["fk_E"], sl["fk_E"]] = self.Sigma_EE
        if self.Sigma_q is not None:
            out[sl["fk_q"], sl["fk_q"]] = self.Sigma_q
        if self.Sigma_XY_fk is not None:
            fk = slice(12, 12 + self.n_fk)
            out[:12, fk] = self.Sigma_XY_fk
            out[fk, :12] = self.Sigma_XY_fk.T
        out[sl["latency"], sl["latency"]] = self.sigma_delta**2
        out[sl["depth_scale"], sl["depth_scale"]] = self.sigma_s**2
        return out


def prior_error_model(
    *,
    x_sigma_t: float = 1.0e-3,
    x_sigma_r_deg: float = 0.15,
    y_sigma_t: float = 1.5e-3,
    y_sigma_r_deg: float = 0.10,
    ee_sigma_t: float = 2.0e-3,
    ee_sigma_r_deg: float = 0.3,
    sigma_offset: float = 1.0e-3,
    sigma_jitter: float = 2.0e-3,
    sigma_s: float = 0.0,
    det_sigma_px: float = 2.0,
    w_depth_a: float = 0.5e-3,
    w_depth_b: float = 20.0e-3,
    kappa_W: float = 1.0,
    sigma_r: float = 1.5e-3,
    scale: float = 1.0,
) -> ErrorModel:
    """Prior (pre-measurement) tier-0 error model for G0; every default is an estimate (est.).

    Sources of the defaults, all est. and replaced by G0 days 5-8 measurements:

    * X: 1.0 mm and 0.15 deg per axis = README section 5 acceptance (95 % half-width
      X <= 2 mm and 0.3 deg) / 1.96.
    * Y: 1.5 mm and 0.10 deg per axis = (Y <= 3 mm and 0.2 deg) / 1.96; X-Y cross block 0.
    * FK tier 0 (README section 5, "FK chain error and the Lite 6 trigger"): flange twist
      with 2.0 mm and 0.3 deg per axis, from the third-party +-2.96 mm calculated backlash
      tip error, 7.5 mm deflection under 300 g scaled to the about 90 g wrist payload, and
      0.7 mm per encoder count at 0.44 m.
    * Latency: offset 1.0 ms (README: offset 95 % CI half-width <= 2 ms) and jitter
      2.0 ms (README threshold sigma_delta <= 2 ms); ``sigma_delta^2 = offset^2 + jitter^2``.
    * G depth scale: 0 (README section 9 does not list it); the code path is kept.
    * W detection noise 2 px isotropic; W depth ``sigma_zW(Z) = 0.5 + 20 Z^2`` mm;
      ``kappa_W = 1``; radius std 1.5 mm.

    ``scale`` multiplies every robot-side standard deviation (X, Y, FK, latency, depth
    scale), as in the README section 9 robustness variants (errors x0.75 and x1.25).
    """
    Sigma_XY = np.zeros((12, 12))
    Sigma_XY[:6, :6] = diag_pose_cov(scale * x_sigma_t, scale * np.deg2rad(x_sigma_r_deg))
    Sigma_XY[6:, 6:] = diag_pose_cov(scale * y_sigma_t, scale * np.deg2rad(y_sigma_r_deg))
    return ErrorModel(
        Sigma_XY=Sigma_XY,
        R_det=np.eye(2) * det_sigma_px**2,
        Sigma_EE=diag_pose_cov(scale * ee_sigma_t, scale * np.deg2rad(ee_sigma_r_deg)),
        sigma_delta=scale * float(np.hypot(sigma_offset, sigma_jitter)),
        sigma_s=scale * sigma_s,
        w_depth_sigma=QuadraticDepthNoise(w_depth_a, w_depth_b),
        kappa_W=kappa_W,
        sigma_r=sigma_r,
    )


#: Relative tolerance of the symmetry and positive semi-definiteness checks of
#: :func:`check_covariance` (round-off only; the same level as ``dpt.core.se3.sample_twists``).
COV_REL_TOL = 1e-9


def check_covariance(a: ArrayLike, shape: tuple[int, int], name: str) -> F64:
    """``a`` as a finite, symmetric, positive semi-definite ``shape`` matrix, symmetrised.

    Asymmetry up to ``COV_REL_TOL`` times the largest absolute entry and eigenvalues down to
    ``-COV_REL_TOL`` times the largest absolute eigenvalue are accepted as round-off; the
    result is ``(a + a^T) / 2`` (bit-identical to ``a`` when ``a`` is exactly symmetric).
    Raises ``ValueError`` otherwise.
    """
    m = np.asarray(a, dtype=np.float64)
    if m.shape != shape:
        raise ValueError(f"{name} must have shape {shape}, got {m.shape}")
    if not np.all(np.isfinite(m)):
        raise ValueError(f"{name} must be finite")
    scale = float(np.abs(m).max(initial=0.0))
    if np.abs(m - m.T).max(initial=0.0) > COV_REL_TOL * scale:
        raise ValueError(f"{name} must be symmetric")
    sym = 0.5 * (m + m.T)
    lam = np.linalg.eigvalsh(sym)
    if lam.size and lam.min() < -COV_REL_TOL * float(np.abs(lam).max()):
        raise ValueError(f"{name} is not positive semi-definite (min eigenvalue {lam.min():.3g})")
    return sym


def error_model_from_covariances(
    *,
    Sigma_XY: ArrayLike,
    Sigma_EE: ArrayLike,
    sigma_offset: float,
    sigma_jitter: float,
    sigma_s: float = 0.0,
    det_sigma_px: float = 2.0,
    w_depth_a: float = 0.5e-3,
    w_depth_b: float = 20.0e-3,
    kappa_W: float = 1.0,
    sigma_r: float = 1.5e-3,
    scale: float = 1.0,
) -> ErrorModel:
    """Tier-0 error model from full covariance matrices (README section 9, days 13-14).

    The measured counterpart of :func:`prior_error_model` (ADR-070 D12): ``Sigma_XY`` is the
    12 x 12 covariance of ``[xi_X; xi_Y]`` *with* its X-Y cross block (README section 5:
    the joint bootstrap covariance; ``xi_X`` in W, ``xi_Y`` in B) and ``Sigma_EE`` the full
    6 x 6 tier-0 flange-twist covariance (right perturbation of ``T_B_E``, twist in E).
    Latency enters README M2's ``c`` as ``sigma_delta^2 = sigma_offset^2 + sigma_jitter^2``.
    Both matrices must be finite, symmetric and positive semi-definite
    (:func:`check_covariance`); they are symmetrised.

    ``scale`` multiplies every robot-side standard deviation (X, Y, FK, latency, depth
    scale), so the covariances are multiplied by ``scale**2`` (README section 9 robustness
    variants "errors x0.75 and x1.25", ADR-070 D7). The wrist terms (``det_sigma_px``,
    ``w_depth_a``, ``w_depth_b``, ``kappa_W``, ``sigma_r``) keep the prior defaults of
    :func:`prior_error_model` (est.) unless given.
    """
    s = float(scale)
    if not (np.isfinite(s) and s >= 0.0):
        raise ValueError("scale must be finite and non-negative")
    stds = (sigma_offset, sigma_jitter, sigma_s, det_sigma_px, sigma_r)
    if not all(np.isfinite(x) and x >= 0.0 for x in stds):
        raise ValueError("standard deviations must be finite and non-negative")
    s2 = s**2
    return ErrorModel(
        Sigma_XY=s2 * check_covariance(Sigma_XY, (12, 12), "Sigma_XY"),
        R_det=np.eye(2) * det_sigma_px**2,
        Sigma_EE=s2 * check_covariance(Sigma_EE, (6, 6), "Sigma_EE"),
        sigma_delta=s * float(np.hypot(sigma_offset, sigma_jitter)),
        sigma_s=s * sigma_s,
        w_depth_sigma=QuadraticDepthNoise(w_depth_a, w_depth_b),
        kappa_W=kappa_W,
        sigma_r=sigma_r,
    )
