"""Small statistics helpers shared by the simulator, calibration and metrics."""

from __future__ import annotations

import numpy as np
from scipy import stats


def wilson_interval(k: int | np.ndarray, n: int | np.ndarray, conf: float = 0.95):
    """Wilson score interval for a binomial proportion ``k / n``.

    Returns ``(p_hat, lo, hi)``; for ``n == 0`` all three are NaN.
    """
    k = np.asarray(k, dtype=np.float64)
    n = np.asarray(n, dtype=np.float64)
    z = stats.norm.ppf(0.5 + conf / 2.0)
    with np.errstate(invalid="ignore", divide="ignore"):
        p = k / n
        denom = 1.0 + z**2 / n
        centre = (p + z**2 / (2.0 * n)) / denom
        half = z * np.sqrt(p * (1.0 - p) / n + z**2 / (4.0 * n**2)) / denom
    return p, centre - half, centre + half


def chi2_gate(m: int, alpha: float = 0.003) -> float:
    """Gate ``gamma_m = chi2_m(1 - alpha)``; the cross-view default alpha is 0.003 (README M2)."""
    return float(stats.chi2.ppf(1.0 - alpha, m))


def mahalanobis_sq(nu: np.ndarray, S: np.ndarray) -> np.ndarray:
    """Squared Mahalanobis distance ``nu^T S^-1 nu``, batched over ``(..., m)``."""
    nu = np.asarray(nu, dtype=np.float64)
    S = np.asarray(S, dtype=np.float64)
    sol = np.linalg.solve(S, nu[..., None])[..., 0]
    return np.einsum("...i,...i->...", nu, sol)


def chi2_mean_band(m: int, n: int, conf: float = 0.95) -> tuple[float, float]:
    """Band ``[chi2_{nm}(a)/n, chi2_{nm}(1-a)/n]`` for the mean of ``n`` independent chi2_m draws.

    README M2: used only for synthetic data with independent draws.
    """
    a = (1.0 - conf) / 2.0
    return float(stats.chi2.ppf(a, n * m) / n), float(stats.chi2.ppf(1.0 - a, n * m) / n)
