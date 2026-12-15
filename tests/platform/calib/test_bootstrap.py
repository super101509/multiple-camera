"""Bootstrap covariances of X, Y (and Delta q), the Gauss-Newton cross-check and the NEES
consistency over independent synthetic re-calibrations (README section 5, "Covariances by
bootstrap"; README M2 for the NEES band)."""

from __future__ import annotations

import numpy as np
import pytest

from dpt.core.se3 import inv_se3, log_se3
from dpt.core.stats import chi2_mean_band
from dpt.platform.calib import (
    WA,
    BAOptions,
    BootstrapOptions,
    BootstrapResult,
    CalibParams,
    CalibrationOptions,
    SyntheticConfig,
    bootstrap_ba,
    calibrate,
    generate_synthetic,
    gn_cross_check,
    loewner_floor,
    principal_half_width,
    random_scene,
    solve_ba,
    split_poses,
    stacked_labels,
)
from dpt.platform.calib.bootstrap import (
    draw_weights,
    resampling_units,
    small_sample_factor,
)


def test_units_are_poses_and_static_corners(session):
    data, _ = session
    units = resampling_units(data)
    assert len(units.strata) == len({v.pose for v in data.views if v.pose >= 0})
    for i, v in enumerate(data.views):
        same_pose = [j for j, u in enumerate(data.views) if u.pose == v.pose and v.pose >= 0]
        assert all(units.unit_of_view[j] == units.unit_of_view[i] for j in same_pose)
    assert ("G_flag", "W_anchor") in units.strata  # both cameras at one pose: one unit
    static = [i for i, v in enumerate(data.views) if v.pose < 0]
    assert len(static) == 3 and all(units.unit_of_view[i] == -1 for i in static)
    assert len(units.static_ids) == len(data.views[static[0]].ids)  # a corner id is a unit
    assert units.n_pose_units(WA) == data.counts()["W_anchor"]


def test_resample_keeps_stratum_sizes(session):
    data, _ = session
    units = resampling_units(data)
    rng = np.random.default_rng(0)
    static = [i for i, v in enumerate(data.views) if v.pose < 0]
    for _ in range(20):
        w, corner, _ = draw_weights(data, rng, units)
        per_unit = np.zeros(len(units.strata))
        pose_views = units.unit_of_view >= 0
        per_unit[units.unit_of_view[pose_views]] = w[pose_views]
        assert np.array_equal(w[pose_views], per_unit[units.unit_of_view[pose_views]])
        for s in set(units.strata):
            members = [u for u, t in enumerate(units.strata) if t == s]
            assert per_unit[members].sum() == len(members)
        # one multiplicity per corner id, shared by every static frame
        assert all(np.array_equal(corner[i], corner[static[0]]) for i in static)
        assert corner[static[0]].sum() == len(units.static_ids)


def test_bootstrap_covariance_shape_and_symmetry(session, robot):
    data, truth = session
    sc = truth.scene
    train, _ = split_poses(data)
    d = data.select_poses(train)
    fit = solve_ba(d, CalibParams(sc.X, sc.Y, sc.T_B_anchor, sc.T_E_flag), robot)
    boot = bootstrap_ba(d, fit, robot, BootstrapOptions(n_boot=25, seed=3))
    assert boot.labels == stacked_labels() and boot.xi.shape == (25, 12) and boot.n_failed == 0
    assert np.allclose(boot.Sigma, boot.Sigma.T) and np.linalg.eigvalsh(boot.Sigma).min() > 0
    np.testing.assert_allclose(boot.Sigma_X, boot.Sigma[:6, :6])
    np.testing.assert_allclose(boot.Sigma_Y, boot.Sigma[6:, 6:])
    assert np.abs(boot.Sigma[:6, 6:]).max() > 0  # the X-Y cross block is estimated
    assert boot.n_units["X"] >= 15 and boot.n_units["Y"] >= 15
    # replicates scatter around the full-data estimate
    assert np.all(np.abs(boot.mean) < 3 * np.sqrt(np.diag(boot.Sigma)))


def test_bootstrap_with_delta_q_labels(session, robot):
    data, truth = session
    sc = truth.scene
    fit = solve_ba(
        data,
        CalibParams(sc.X, sc.Y, sc.T_B_anchor, sc.T_E_flag),
        robot,
        BAOptions(fit_delta_q=True),
    )
    boot = bootstrap_ba(data, fit, robot, BootstrapOptions(n_boot=5, seed=0))
    assert boot.labels[-3:] == ("dq.shoulder_lift", "dq.elbow_flex", "dq.wrist_flex")
    assert boot.Sigma.shape == (15, 15)


def _boot(Sigma: np.ndarray, n_units: int = 30) -> BootstrapResult:
    rng = np.random.default_rng(0)
    xi = rng.multivariate_normal(np.zeros(len(Sigma)), Sigma, size=4000)
    return BootstrapResult(
        xi, stacked_labels(), Sigma, xi.mean(0), 4000, 0, 0, {"X": n_units, "Y": n_units}
    )


def _gn_labels() -> tuple[str, ...]:
    from dpt.platform.calib import param_labels

    return param_labels()


def _gn(Sxy: np.ndarray) -> np.ndarray:
    G = np.eye(24) * 1e-6
    G[:12, :12] = Sxy
    return G


def test_cross_check_scales_by_the_larger_ratio():
    base = np.diag(np.r_[[1e-8] * 3, [1e-6] * 3, [2e-8] * 3, [2e-6] * 3])
    # bootstrap 4x too small in X rotation: X scaled by the larger ratio (4); Y untouched
    S = base.copy()
    S[3:6, 3:6] /= 4.0
    cc = gn_cross_check(_boot(S), _gn(base), _gn_labels(), gn_floor=False)
    assert np.isclose(cc.ratios["X.rot"], 4.0) and np.isclose(cc.ratios["X.trans"], 1.0)
    assert cc.out_of_band["X.rot"] and not cc.out_of_band["Y.rot"]
    assert np.isclose(cc.scale["X"], 4.0) and cc.scale["Y"] == 1.0
    np.testing.assert_allclose(cc.Sigma[:6, :6], 4.0 * S[:6, :6])
    np.testing.assert_allclose(cc.Sigma[6:, 6:], S[6:, 6:])


def test_cross_check_does_not_shrink_by_default():
    base = np.diag(np.r_[[1e-8] * 3, [1e-6] * 3, [2e-8] * 3, [2e-6] * 3])
    S = 10.0 * base  # FK error: the bootstrap is 10x the Gauss-Newton covariance
    cc = gn_cross_check(_boot(S), _gn(base), _gn_labels(), gn_floor=False)
    assert np.isclose(cc.literal_scale["X"], 0.1) and cc.scale["X"] == 1.0
    np.testing.assert_allclose(cc.Sigma, S)
    lit = gn_cross_check(_boot(S), _gn(base), _gn_labels(), gn_floor=False, allow_shrink=True)
    np.testing.assert_allclose(lit.Sigma, base, rtol=1e-12)


def test_loewner_floor_properties():
    rng = np.random.default_rng(2)
    A = rng.normal(size=(12, 12))
    G = A @ A.T + 0.1 * np.eye(12)
    B = rng.normal(size=(12, 12))
    S = 0.5 * B @ B.T + 0.05 * np.eye(12)
    out, T, n_raised, _ = loewner_floor(S, G)
    assert n_raised > 0
    assert np.linalg.eigvalsh(out - G).min() > -1e-9 * np.abs(G).max()
    assert np.linalg.eigvalsh(out - S).min() > -1e-9 * np.abs(G).max()
    np.testing.assert_allclose(T @ S @ T.T, out, atol=1e-10 * np.abs(out).max())
    big = G + S  # already above G: the floor keeps it; the excess is scaled by kappa
    out2, _, n2, _ = loewner_floor(big, G, excess_scale=1.5)
    assert n2 == 0
    np.testing.assert_allclose(out2, G + 1.5 * S, rtol=1e-8, atol=1e-12)


def test_small_sample_factor():
    S = np.eye(12) * 1e-6
    assert np.isclose(small_sample_factor(_boot(S, 21)), 20 / 13)
    assert small_sample_factor(_boot(S, 5)) == 4.0  # capped


def test_principal_half_width_is_frame_independent():
    rng = np.random.default_rng(1)
    C = np.array([[4.0, 1.0, 0.0], [1.0, 2.0, 0.5], [0.0, 0.5, 1.0]]) * 1e-6
    x = rng.multivariate_normal(np.zeros(3), C, size=20000)
    hw, gauss = principal_half_width(x)
    assert np.isclose(hw, gauss, rtol=0.03)
    assert np.isclose(gauss, 1.959964 * np.sqrt(np.linalg.eigvalsh(C).max()), rtol=0.03)
    R = np.linalg.qr(rng.normal(size=(3, 3)))[0]
    assert np.isclose(principal_half_width(x @ R.T)[0], hw, rtol=1e-9)


def _nees_runs(m_runs: int, n_boot: int, cfg: SyntheticConfig, seed: int) -> np.ndarray:
    """NEES of X and Y over independent re-calibrations: new G and board placements, new
    poses and new noise per run (README section 5: "new board placements and poses")."""
    rng = np.random.default_rng(seed)
    out = []
    for m in range(m_runs):
        scene = random_scene(rng)
        data, _ = generate_synthetic(scene, cfg, rng=int(rng.integers(1 << 31)))
        opt = CalibrationOptions(bootstrap=BootstrapOptions(n_boot, seed=m), try_delta_q=False)
        res = calibrate(data, options=opt)
        ex = log_se3(inv_se3(res.X) @ scene.X)
        ey = log_se3(inv_se3(res.Y) @ scene.Y)
        out.append([ex @ np.linalg.solve(res.Sigma_X, ex), ey @ np.linalg.solve(res.Sigma_Y, ey)])
    return np.asarray(out)


def test_bootstrap_nees_smoke():
    """A few re-calibrations: the final covariance is neither far too small nor far too large
    (the slow test below checks the chi-square band)."""
    nees = _nees_runs(4, 30, SyntheticConfig(), seed=5)
    assert 2.0 < nees.mean() < 12.0, nees


@pytest.mark.slow
@pytest.mark.parametrize(
    "cfg",
    [SyntheticConfig(), SyntheticConfig(sigma_q_rad=float(np.deg2rad(0.05)))],
    ids=["pixel_noise_only", "joint_noise_0.05deg"],
)
def test_bootstrap_nees_consistent_over_recalibrations(cfg):
    """Mean NEES of 20 re-calibrations inside the chi-square band of README M2 (99 %)."""
    nees = _nees_runs(20, 100, cfg, seed=123)
    lo, hi = chi2_mean_band(6, len(nees), conf=0.99)
    assert lo <= nees[:, 0].mean() <= hi, nees[:, 0]
    assert lo <= nees[:, 1].mean() <= hi, nees[:, 1]
