"""Tests of the tier-0 error model from full covariances (README section 9, days 13-14:
"final maps under measured errors"; ADR-070 D12): ``error_model_from_covariances`` and
``check_covariance`` in :mod:`dpt.prior.errors`. All matrices are synthetic."""

from __future__ import annotations

import numpy as np
import pytest

from dpt.prior.errors import (
    COV_REL_TOL,
    check_covariance,
    error_model_from_covariances,
    prior_error_model,
)


def _cov(d: int, seed: int, scale: float = 1e-3) -> np.ndarray:
    A = np.random.default_rng(seed).normal(size=(d, 2 * d)) * scale
    S = A @ A.T
    return 0.5 * (S + S.T)


def test_diagonal_matrices_reproduce_the_prior_model():
    """The prior's diagonal matrices give exactly the prior model, at every scale."""
    for scale in (1.0, 0.75, 1.25):
        prior = prior_error_model(scale=scale)
        m = error_model_from_covariances(
            Sigma_XY=prior_error_model().Sigma_XY,
            Sigma_EE=prior_error_model().Sigma_EE,
            sigma_offset=1.0e-3,
            sigma_jitter=2.0e-3,
            scale=scale,
        )
        np.testing.assert_allclose(m.Sigma_c(), prior.Sigma_c(), rtol=1e-12, atol=0.0)
        assert m.sigma_delta == pytest.approx(prior.sigma_delta, rel=1e-12)
        assert np.array_equal(m.R_det, prior.R_det) and m.w_depth_sigma == prior.w_depth_sigma
        assert (m.kappa_W, m.sigma_r, m.sigma_s) == (prior.kappa_W, prior.sigma_r, 0.0)


def test_full_matrices_keep_the_cross_block_and_scale():
    S_xy, S_ee = _cov(12, 0), _cov(6, 1)
    assert np.abs(S_xy[:6, 6:]).max() > 0.0
    for scale in (1.0, 1.25):
        m = error_model_from_covariances(
            Sigma_XY=S_xy,
            Sigma_EE=S_ee,
            sigma_offset=1.5e-3,
            sigma_jitter=2.5e-3,
            sigma_s=0.01,
            scale=scale,
        )
        Sc, sl = m.Sigma_c(), m.c_slices()
        assert np.array_equal(Sc[:12, :12], scale**2 * S_xy)  # cross block included
        assert np.array_equal(Sc[sl["fk_E"], sl["fk_E"]], scale**2 * S_ee)
        assert m.sigma_delta == pytest.approx(scale * np.hypot(1.5e-3, 2.5e-3), rel=1e-15)
        assert m.sigma_s == pytest.approx(scale * 0.01)
        assert Sc[sl["latency"], sl["latency"]][0, 0] == pytest.approx(m.sigma_delta**2)
        assert m.n_c == 20 and m.Sigma_q is None and m.Sigma_XY_fk is None
    model = error_model_from_covariances(
        Sigma_XY=S_xy, Sigma_EE=S_ee, sigma_offset=1e-3, sigma_jitter=2e-3, sigma_r=2e-3
    )
    assert model.sigma_r == 2e-3 and model.w_depth_sigma(1.0) == pytest.approx(20.5e-3)


def test_check_covariance_accepts_round_off_only():
    S = _cov(6, 2)
    assert check_covariance(S, (6, 6), "S") is not S
    assert np.array_equal(check_covariance(S, (6, 6), "S"), S)  # exact symmetric: unchanged
    tiny = S.copy()
    tiny[0, 1] += 0.1 * COV_REL_TOL * np.abs(S).max()
    out = check_covariance(tiny, (6, 6), "S")
    assert np.array_equal(out, out.T)
    assert np.allclose(out, S, rtol=0.0, atol=COV_REL_TOL * np.abs(S).max())
    lam, V = np.linalg.eigh(S)
    lam[0] = -0.1 * COV_REL_TOL * lam.max()  # round-off below zero
    check_covariance((V * lam) @ V.T, (6, 6), "S")
    assert not check_covariance(np.zeros((6, 6)), (6, 6), "S").any()  # zero is PSD
    bad = {
        "shape": (np.eye(5), "must have shape"),
        "nan": (np.full((6, 6), np.nan), "must be finite"),
        "asymmetric": (S + np.triu(np.full((6, 6), 1e-7), 1), "must be symmetric"),
        "negative": (-np.eye(6), "not positive semi-definite"),
    }
    for name, (a, message) in bad.items():
        with pytest.raises(ValueError, match=message):
            check_covariance(a, (6, 6), name)


def test_error_model_from_covariances_rejects_bad_inputs():
    S_xy, S_ee = _cov(12, 3), _cov(6, 4)
    ok = {"Sigma_XY": S_xy, "Sigma_EE": S_ee, "sigma_offset": 1e-3, "sigma_jitter": 2e-3}
    for change, message in (
        ({"scale": -1.0}, "scale"),
        ({"scale": float("nan")}, "scale"),
        ({"sigma_offset": -1e-3}, "standard deviations"),
        ({"sigma_jitter": float("inf")}, "standard deviations"),
        ({"Sigma_XY": S_xy[:6, :6]}, "Sigma_XY must have shape"),
        ({"Sigma_EE": -S_ee}, "Sigma_EE is not positive semi-definite"),
    ):
        with pytest.raises(ValueError, match=message):
            error_model_from_covariances(**{**ok, **change})
    zero = error_model_from_covariances(**ok, scale=0.0)
    assert not zero.Sigma_c().any()
