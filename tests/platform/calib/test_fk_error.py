"""FK chain residuals and the tier-0 FK covariance (README section 5, "FK chain error";
eps_i = Log((Y fk(q_i) X)^-1 T_G_W_measured,i), twists in W)."""

from __future__ import annotations

import numpy as np
import pytest

from dpt.core.se3 import adjoint_se3, exp_se3, inv_se3, log_se3
from dpt.platform.calib import (
    SyntheticConfig,
    fk_residuals,
    fk_tier0,
    fk_tier0_from_measurements,
    generate_synthetic,
    inside_out_wrist_poses,
    outside_in_wrist_poses,
    with_noise_free,
    y_adjoints,
)


def _spd(rng: np.random.Generator, scale: np.ndarray) -> np.ndarray:
    A = rng.normal(size=(6, 6))
    S = A @ A.T + 6 * np.eye(6)
    d = np.sqrt(np.diag(S))
    return S / np.outer(d, d) * np.outer(scale, scale)


def test_residuals_vanish_on_noise_free_data(session, robot):
    data, truth = session
    clean = with_noise_free(data, truth)
    sc = truth.scene
    inside = inside_out_wrist_poses(clean)
    outside = outside_in_wrist_poses(clean, sc.X, sc.T_E_flag)
    assert len(inside.pose) == clean.counts()["W_anchor"]
    assert len(outside.pose) == clean.counts()["G_flag"]
    for meas in (inside, outside):
        eps = fk_residuals(robot, clean.q[meas.pose], meas.T_G_W, sc.X, sc.Y)
        assert np.abs(eps).max() < 1e-7
        assert meas.Sigma_meas.shape == (len(meas.pose), 6, 6)


def test_y_adjoint_maps_a_y_perturbation_into_w(robot):
    rng = np.random.default_rng(0)
    q = robot.sample_q(4, rng, margin=0.2)
    X = exp_se3(np.array([0.0, -0.07, 0.02, 0.1, -0.2, 0.3]))
    Y = exp_se3(np.array([0.3, 0.1, 1.0, 1.0, 0.2, -0.4]))
    xi = rng.normal(0.0, 1e-6, 6)
    Ad = y_adjoints(robot, q, X)
    lhs = Y @ exp_se3(xi) @ robot.fk(q) @ X
    eps = log_se3(inv_se3(Y @ robot.fk(q) @ X) @ lhs)
    np.testing.assert_allclose(eps, Ad @ xi, atol=1e-11)


@pytest.mark.parametrize("y_term", ["centred", "mean"])
def test_tier0_estimator_on_simulated_residuals(y_term):
    """Many sessions of 30 poses: the centred Y term gives an unbiased Sigma_FK; the README
    form (uncentred mean) subtracts Ad_bar Sigma_Y Ad_bar^T too much."""
    rng = np.random.default_rng(3)
    n, sessions = 30, 400
    Ad = adjoint_se3(exp_se3(rng.normal(0.0, [0.2, 0.2, 0.2, 0.6, 0.6, 0.6], (n, 6))))
    S_FK = _spd(rng, np.r_[[5e-4] * 3, [3e-3] * 3])
    S_Y = _spd(rng, np.r_[[1e-3] * 3, [1e-3] * 3])
    S_m = np.broadcast_to(_spd(rng, np.r_[[2e-4] * 3, [1e-3] * 3]), (n, 6, 6))
    est = []
    for _ in range(sessions):
        xi_Y = rng.multivariate_normal(np.zeros(6), S_Y)  # one draw per session
        eps = (Ad @ xi_Y) + rng.multivariate_normal(np.zeros(6), S_FK + S_m[0], size=n)
        est.append(fk_tier0(eps, Ad, S_Y, S_m, y_term=y_term).Sigma_FK)
    mean_est = np.mean(est, axis=0)
    Ad_bar = Ad.mean(axis=0)
    target = S_FK if y_term == "centred" else S_FK - Ad_bar @ S_Y @ Ad_bar.T
    se = np.std(est, axis=0) / np.sqrt(sessions)
    assert np.all(np.abs(mean_est - target) < 4 * se + 1e-12)


def test_tier0_recovers_injected_joint_noise(robot):
    """Joint noise of 0.1 deg (est.): Sigma_FK from inside-out wrist poses matches
    mean_i Ad(X^-1) J_b Sigma_q J_b^T Ad(X^-1)^T (true X and Y, so only FK and PnP noise)."""
    sigma_q = np.deg2rad(0.1)
    data, truth = generate_synthetic(config=SyntheticConfig(sigma_q_rad=sigma_q), rng=8)
    sc = truth.scene
    meas = inside_out_wrist_poses(data)
    tier0, eps = fk_tier0_from_measurements(
        robot, data, meas, sc.X, sc.Y, np.zeros((6, 6)), y_term="centred"
    )
    Jb = robot.body_jacobian(data.q[meas.pose])
    A = adjoint_se3(inv_se3(sc.X)) @ Jb
    pred = sigma_q**2 * np.mean(A @ np.swapaxes(A, 1, 2), axis=0)
    ratio = np.trace(tier0.Sigma_FK[3:, 3:]) / np.trace(pred[3:, 3:])
    assert 0.6 < ratio < 1.5, ratio
    ratio_t = np.trace(tier0.Sigma_FK[:3, :3]) / np.trace(pred[:3, :3])
    assert 0.5 < ratio_t < 1.7, ratio_t
    assert tier0.psd  # PSD within sampling error (rank-5 truth: 5 joints)
    assert eps.shape == (len(meas.pose), 6) and tier0.n == len(meas.pose)


def test_tier0_flags_an_indefinite_estimate():
    rng = np.random.default_rng(4)
    Ad = np.broadcast_to(np.eye(6), (50, 6, 6))
    eps = rng.normal(0.0, 1e-3, (50, 6))
    S_m = np.broadcast_to(np.eye(6) * 4e-6, (50, 6, 6))  # measurement noise 2x the spread
    t = fk_tier0(eps, Ad, np.zeros((6, 6)), S_m)
    assert not t.psd and not t.psd_strict and t.eigvals.min() < 0
    assert np.linalg.eigvalsh(t.Sigma_FK_psd).min() >= -1e-18
