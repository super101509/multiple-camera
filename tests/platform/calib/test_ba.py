"""Joint Huber BA of X, Y, the anchor pose, the flag pose and optional pitch-joint offsets
(README section 5, "Joint BA objective")."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest
from scipy.stats import chi2

from dpt.core.se3 import exp_se3, inv_se3, log_se3
from dpt.platform.calib import (
    PITCH_JOINTS,
    BAOptions,
    CalibParams,
    SyntheticConfig,
    generate_synthetic,
    param_labels,
    solve_ba,
    with_noise_free,
)
from dpt.platform.calib.ba import _Problem
from dpt.platform.calib.data import KIND_NAMES, KINDS

DQ_TRUE = (0.0, 0.008, -0.006, 0.005, 0.0)  # rad (0.46, -0.34, 0.29 deg; est.)


def truth_params(truth) -> CalibParams:
    sc = truth.scene
    return CalibParams(sc.X, sc.Y, sc.T_B_anchor, sc.T_E_flag)


def perturbed(p: CalibParams, rng: np.random.Generator, t: float = 0.003, r: float = 0.02):
    """Truth moved by random twists (3 mm, about 1 deg per axis)."""
    sd = np.r_[np.full(3, t), np.full(3, r)]
    return CalibParams(
        p.X @ exp_se3(rng.normal(0, sd)),
        p.Y @ exp_se3(rng.normal(0, sd)),
        p.T_B_anchor @ exp_se3(rng.normal(0, sd)),
        p.T_E_flag @ exp_se3(rng.normal(0, sd)),
    )


def xy_error(res, truth) -> np.ndarray:
    sc = truth.scene
    return np.r_[log_se3(inv_se3(res.params.X) @ sc.X), log_se3(inv_se3(res.params.Y) @ sc.Y)]


@pytest.fixture(scope="module")
def dq_session():
    return generate_synthetic(config=SyntheticConfig(delta_q_rad=DQ_TRUE), rng=11)


@pytest.mark.parametrize("fit_dq", [False, True], ids=["no_dq", "dq"])
def test_analytic_jacobian_matches_finite_differences(session, robot, fit_dq):
    data, truth = session
    small = data.select_poses(np.arange(data.n_poses) % 6 == 0)  # 10 poses + static views
    prob = _Problem(small, robot, BAOptions(fit_delta_q=fit_dq))
    # away from the optimum; the analytic Jacobian is the derivative for a perturbation at
    # the reference (x = 0), where the covariance is evaluated after re-centring
    ref = perturbed(truth_params(truth), np.random.default_rng(0))
    ref = replace(ref, delta_q=np.array([0.0, 0.01, -0.02, 0.01, 0.0]))
    x = np.zeros(prob.n_par)
    _, J = prob.evaluate(x, ref, True)
    h = 1e-7
    J_fd = np.empty_like(J)
    for k in range(prob.n_par):
        e = np.zeros(prob.n_par)
        e[k] = h
        J_fd[:, k] = prob.evaluate(x + e, ref, False)[0] - prob.evaluate(x - e, ref, False)[0]
        J_fd[:, k] /= 2 * h
    assert np.abs(J - J_fd).max() < 1e-6 * np.abs(J).max()
    # the block structure handed to least_squares covers every non-zero
    assert np.all(prob.sparsity().toarray()[np.abs(J) > 0] == 1)


def test_noise_free_recovery_from_perturbed_start(session, robot):
    data, truth = session
    clean = with_noise_free(data, truth)
    res = solve_ba(clean, perturbed(truth_params(truth), np.random.default_rng(1)), robot)
    assert res.success
    assert np.abs(xy_error(res, truth)).max() < 1e-8
    assert res.stats().max < 1e-5


def test_recovers_X_and_Y_within_covariance(session, robot):
    data, truth = session
    res = solve_ba(data, perturbed(truth_params(truth), np.random.default_rng(2)), robot)
    e = xy_error(res, truth)
    S, labels = res.marginal(("X", "Y"))
    assert labels[:12] == param_labels()[:12]
    assert e[:6] @ np.linalg.solve(S[:6, :6], e[:6]) < chi2.ppf(0.999, 6)
    assert e[6:] @ np.linalg.solve(S[6:, 6:], e[6:]) < chi2.ppf(0.999, 6)
    assert np.linalg.norm(e[:3]) < 3e-4 and np.linalg.norm(e[6:9]) < 5e-4  # m
    assert np.rad2deg(np.linalg.norm(e[3:6])) < 0.05 and np.rad2deg(np.linalg.norm(e[9:])) < 0.05
    assert 0.8 < res.reduced_chi2 < 1.2  # sigma = 0.3 px is the generator's noise


def test_delta_q_recovered_and_needed(dq_session, robot):
    data, truth = dq_session
    start = perturbed(truth_params(truth), np.random.default_rng(3), 0.001, 0.005)
    with_dq = solve_ba(data, start, robot, BAOptions(fit_delta_q=True))
    without = solve_ba(data, start, robot, BAOptions(fit_delta_q=False))
    j = list(PITCH_JOINTS)
    assert np.abs(with_dq.params.delta_q[j] - np.asarray(DQ_TRUE)[j]).max() < np.deg2rad(0.03)
    assert with_dq.params.delta_q[0] == with_dq.params.delta_q[4] == 0.0
    e1, e0 = xy_error(with_dq, truth), xy_error(without, truth)
    assert np.linalg.norm(e1[6:9]) < 5e-4 and np.linalg.norm(e0[6:9]) > 1e-3  # Y biased w/o dq
    assert abs(with_dq.stats().rms - 0.3 * np.sqrt(2.0)) < 0.03  # noise only (0.3 px per axis)
    assert without.stats().rms > 1.2 * with_dq.stats().rms
    assert with_dq.labels[-3:] == ("dq.shoulder_lift", "dq.elbow_flex", "dq.wrist_flex")


def test_huber_resists_outliers(robot):
    cfg = SyntheticConfig(outlier_rate=0.08, outlier_px=(5.0, 40.0))
    data, truth = generate_synthetic(config=cfg, rng=21)
    start = perturbed(truth_params(truth), np.random.default_rng(4), 0.001, 0.005)
    hub = solve_ba(data, start, robot, BAOptions(loss="huber"))
    lin = solve_ba(data, start, robot, BAOptions(loss="linear"))
    eh, el = xy_error(hub, truth), xy_error(lin, truth)
    assert np.linalg.norm(eh[:3]) < 3e-4 and np.linalg.norm(eh[6:9]) < 6e-4
    assert np.rad2deg(np.linalg.norm(eh[3:6])) < 0.05 and np.rad2deg(np.linalg.norm(eh[9:])) < 0.05
    assert np.linalg.norm(eh) < 0.5 * np.linalg.norm(el)
    # outliers displaced by > 10 px get small IRLS weights; inliers mostly full weight
    w = corner_weights(data, hub)
    bad = np.concatenate(truth.outliers)
    disp = np.concatenate(
        [np.linalg.norm(v.uv - u, axis=1) for v, u in zip(data.views, truth.uv_true, strict=True)]
    )
    assert np.all(w[bad & (disp > 10.0)] < 0.4)
    assert np.mean(w[~bad] == 1.0) > 0.9


def corner_weights(data, res) -> np.ndarray:
    """IRLS weights of every corner in the order of ``data.views``."""
    per_view: dict[int, np.ndarray] = {}
    for kind in KINDS:
        idx = data.view_indices(kind)
        if len(idx) == 0:
            continue
        chunks = np.split(
            res.weights[KIND_NAMES[kind]], np.cumsum([len(data.views[i].ids) for i in idx])[:-1]
        )
        per_view.update(zip(idx.tolist(), chunks, strict=True))
    return np.concatenate([per_view[i] for i in range(len(data.views))])


def test_finite_difference_mode_matches_analytic(session, robot):
    data, truth = session
    start = perturbed(truth_params(truth), np.random.default_rng(5), 0.001, 0.005)
    a = solve_ba(data, start, robot)
    b = solve_ba(data, start, robot, BAOptions(jacobian="2-point"))
    assert np.abs(xy_error(a, truth) - xy_error(b, truth)).max() < 1e-6


def test_view_weights_equal_duplicated_views(session, robot):
    data, truth = session
    w = np.ones(len(data.views))
    w[[0, 5, 9]] = 2.0
    w[[1, 2]] = 0.0
    dup = replace(
        data,
        views=tuple(v for v, k in zip(data.views, w, strict=True) for _ in range(int(k))),
    )
    start = truth_params(truth)
    a = solve_ba(data, start, robot, view_weights=w)
    b = solve_ba(dup, start, robot)
    assert np.abs(xy_error(a, truth) - xy_error(b, truth)).max() < 1e-9
    np.testing.assert_allclose(a.Sigma_GN, b.Sigma_GN, rtol=1e-6, atol=1e-18)


def test_gn_covariance_is_scaled_by_reduced_chi2(session, robot):
    data, truth = session
    a = solve_ba(data, truth_params(truth), robot)
    b = solve_ba(data, truth_params(truth), robot, BAOptions(sigma_W_px=0.6, sigma_G_px=0.6))
    assert np.isclose(b.reduced_chi2, a.reduced_chi2 / 4.0, rtol=0.05)
    np.testing.assert_allclose(np.diag(b.Sigma_GN), np.diag(a.Sigma_GN), rtol=0.05)


def test_needs_both_kinds_of_view(session, robot):
    data, truth = session
    only_w = data.select_views([v.camera == "W" for v in data.views])
    with pytest.raises(ValueError):
        solve_ba(only_w, truth_params(truth), robot)
