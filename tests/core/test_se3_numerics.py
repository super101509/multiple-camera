"""Numerical edge cases of :mod:`dpt.core.se3` (README section 4, "Notation and frames").

* ``J_l`` and ``Exp`` near the ``1e-4`` rad switch between the series and the closed form,
  checked against a series reference that is exact to rounding for angles up to ``1e-2``.
* :func:`dpt.core.se3.sample_twists` on singular covariances (zero-noise runs, a
  zero-variance axis, a rank-deficient FK covariance, README sections 5 and 9).
"""

from __future__ import annotations

import numpy as np
import pytest

from dpt.core import se3


def _series_a(t: np.ndarray) -> np.ndarray:
    """``(1 - cos t) / t^2``; truncation error below ``t^10 / 11!`` (``3e-28`` at 1e-2)."""
    return 0.5 - t**2 / 24 + t**4 / 720 - t**6 / 40320 + t**8 / 3628800


def _series_b(t: np.ndarray) -> np.ndarray:
    """``(t - sin t) / t^3``; truncation error below ``t^10 / 13!``."""
    return 1 / 6 - t**2 / 120 + t**4 / 5040 - t**6 / 362880 + t**8 / 39916800


def _directions(rng: np.random.Generator, n: int) -> np.ndarray:
    d = rng.normal(size=(n, 3))
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def test_left_jacobian_accurate_just_above_series_switch() -> None:
    rng = np.random.default_rng(7)
    angle = np.exp(rng.uniform(np.log(1e-4), np.log(1e-2), 2000))
    theta = _directions(rng, 2000) * angle[:, None]
    a = angle[:, None, None]
    K = se3.skew(theta)
    ref = np.eye(3) + _series_a(a) * K + _series_b(a) * (K @ K)
    # the direct (1 - cos a) / a^2 was off by about 5e-13 here
    np.testing.assert_allclose(se3.left_jacobian_so3(theta), ref, rtol=0, atol=1e-15)
    rho = rng.normal(size=(2000, 3))
    t = se3.exp_se3(np.concatenate([rho, theta], axis=1))[:, :3, 3]
    np.testing.assert_allclose(t, (ref @ rho[..., None])[..., 0], rtol=0, atol=2e-15)


def test_series_switch_is_continuous() -> None:
    d = _directions(np.random.default_rng(8), 20)
    lo, hi = d * 1e-4 * (1 - 1e-12), d * 1e-4 * (1 + 1e-12)
    for f in (se3.left_jacobian_so3, se3.left_jacobian_inv_so3, se3.exp_so3):
        np.testing.assert_allclose(f(lo), f(hi), rtol=0, atol=1e-15)


def _cov_error(x: np.ndarray, cov: np.ndarray) -> float:
    return float(np.abs(np.cov(x.T) - cov).max() / np.abs(cov).max())


def test_sample_twists_matches_covariance() -> None:
    rng = np.random.default_rng(9)
    B = rng.normal(size=(6, 6)) * np.r_[1e-3, 1e-3, 1e-3, 1e-4, 1e-4, 1e-4][:, None]
    cov = B @ B.T
    x = se3.sample_twists(cov, 100_000, np.random.default_rng(10))
    assert x.shape == (100_000, 6)
    assert _cov_error(x, cov) < 0.02  # sampling error of a 1e5 covariance is about 0.5 %


def test_sample_twists_singular_covariances() -> None:
    rng = np.random.default_rng(11)
    zero = se3.sample_twists(np.zeros((6, 6)), 4, rng)  # zero-noise sanity runs
    assert zero.shape == (4, 6) and not zero.any()
    axis = se3.sample_twists(np.diag([1e-6, 0, 1e-6, 1e-8, 0, 1e-8]), 1000, rng)
    assert not axis[:, [1, 4]].any()
    # rank 4 with round-off eigenvalues of either sign (the Cholesky draw raised here)
    B = rng.normal(size=(6, 4)) * np.r_[1e-3, 1e-3, 1e-3, 1e-4, 1e-4, 1e-4][:, None]
    cov = B @ B.T
    x = se3.sample_twists(cov, 100_000, rng)
    assert _cov_error(x, cov) < 0.02
    null = np.eye(6) - B @ np.linalg.pinv(B)
    assert np.abs(x @ null.T).max() < 1e-6 * np.sqrt(np.abs(cov).max())


@pytest.mark.parametrize(
    "cov",
    [
        np.diag([1.0, 1, 1, 1, 1, -0.1]),  # indefinite
        np.triu(np.ones((6, 6))),  # not symmetric
        np.ones((6, 5)),  # not square
        np.full((6, 6), np.nan),
    ],
)
def test_sample_twists_rejects_invalid_covariance(cov: np.ndarray) -> None:
    with pytest.raises(ValueError):
        se3.sample_twists(cov, 3, np.random.default_rng(0))
