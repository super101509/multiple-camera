"""FK chain residuals and the tier-0 FK covariance (README section 5, "FK chain error";
eps_i = Log((Y fk(q_i) X)^-1 T_G_W_measured,i), twists in W; centred Y term, ADR-071).

The last section checks the repository-wide ``slow`` marker rule of ``tests/conftest.py``
(README section 12, "Tests"); the slow test it guards is the calibration NEES study.
"""

from __future__ import annotations

import dataclasses
import inspect
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from dpt.core.se3 import adjoint_se3, exp_se3, inv_se3, log_se3
from dpt.platform.calib import (
    CalibrationOptions,
    CalibrationResult,
    FKTier0,
    SyntheticConfig,
    fk_residuals,
    fk_tier0,
    fk_tier0_from_measurements,
    generate_synthetic,
    inside_out_wrist_poses,
    outside_in_wrist_poses,
    read_calib_json,
    with_noise_free,
    y_adjoints,
)


def _spd(rng: np.random.Generator, scale: np.ndarray) -> np.ndarray:
    """A random SPD 6 x 6 matrix with standard deviations ``scale``."""
    A = rng.normal(size=(6, 6))
    S = A @ A.T + 6 * np.eye(6)
    d = np.sqrt(np.diag(S))
    return S / np.outer(d, d) * np.outer(scale, scale)


def _adjoints(rng: np.random.Generator, n: int) -> np.ndarray:
    """``n`` adjoints of random poses (0.2 m and 0.6 rad per axis), ``(n, 6, 6)``."""
    return adjoint_se3(exp_se3(rng.normal(0.0, [0.2, 0.2, 0.2, 0.6, 0.6, 0.6], (n, 6))))


def _centred(Ad: np.ndarray, S: np.ndarray) -> np.ndarray:
    """``1/(n-1) sum_i (Ad_i - Ad_bar) S (Ad_i - Ad_bar)^T`` (README section 5, ADR-071)."""
    D = Ad - Ad.mean(axis=0)
    return np.sum(D @ S @ np.swapaxes(D, 1, 2), axis=0) / (len(Ad) - 1)


def _uncentred(Ad: np.ndarray, S: np.ndarray) -> np.ndarray:
    """``mean_i(Ad_i S Ad_i^T)``, the former README form."""
    return np.mean(Ad @ S @ np.swapaxes(Ad, 1, 2), axis=0)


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


def test_y_term_defaults_to_the_centred_form(calibrated: CalibrationResult, tmp_path: Path) -> None:
    """ADR-071: ``fk_tier0``, its wrapper, :class:`FKTier0` and the pipeline option
    ``fk_y_term`` default to the centred Y term of README section 5; "mean" (the former
    README form) stays available for comparison and anything else is refused."""
    for f in (fk_tier0, fk_tier0_from_measurements):
        assert inspect.signature(f).parameters["y_term"].default == "centred"
    assert {f.name: f.default for f in dataclasses.fields(FKTier0)}["y_term_mode"] == "centred"
    assert CalibrationOptions().fk_y_term == "centred"

    rng = np.random.default_rng(5)
    n = 12
    Ad, Ad_c = _adjoints(rng, n), _adjoints(rng, n)
    S_Y, S_a = _spd(rng, np.full(6, 1e-3)), _spd(rng, np.full(6, 5e-4))
    S_m = np.broadcast_to(np.eye(6) * 1e-8, (n, 6, 6))
    eps = rng.normal(0.0, 1e-3, (n, 6))
    common = {"Ad_common": Ad_c, "Sigma_common": S_a}
    t = fk_tier0(eps, Ad, S_Y, S_m, **common)
    assert t.y_term_mode == "centred"
    np.testing.assert_allclose(t.y_term, _centred(Ad, S_Y), rtol=1e-12)
    np.testing.assert_allclose(t.meas_term, S_m[0] + _centred(Ad_c, S_a), rtol=1e-12)
    explicit = fk_tier0(eps, Ad, S_Y, S_m, y_term="centred", **common)
    np.testing.assert_array_equal(t.Sigma_FK, explicit.Sigma_FK)
    old = fk_tier0(eps, Ad, S_Y, S_m, y_term="mean", **common)
    assert old.y_term_mode == "mean"
    np.testing.assert_allclose(old.y_term, _uncentred(Ad, S_Y), rtol=1e-12)
    np.testing.assert_allclose(old.meas_term, S_m[0] + _uncentred(Ad_c, S_a), rtol=1e-12)
    with pytest.raises(ValueError, match="y_term"):
        fk_tier0(eps, Ad, S_Y, S_m, y_term="uncentred")

    # the pipeline's tier-0 result and calib.json carry the default
    assert calibrated.fk is not None and calibrated.fk.y_term_mode == "centred"
    doc = read_calib_json(calibrated.to_json(tmp_path / "calib.json")).doc
    assert doc["report"]["fk_tier0"]["y_term"] == "centred"


def test_default_tier0_estimate_is_unbiased():
    """400 simulated sessions of 30 poses, one Y draw and one shared static-anchor PnP draw
    per session (README section 5, ADR-071): the default (centred) ``Sigma_FK`` is unbiased;
    the former README form ("mean") is biased low by exactly ``mean_i(Ad_i S Ad_i^T)`` minus
    the centred term, for the Y error and the shared anchor error alike (all inputs est.)."""
    rng = np.random.default_rng(3)
    n, sessions = 30, 400
    Ad, Ad_c = _adjoints(rng, n), _adjoints(rng, n)
    S_FK = _spd(rng, np.r_[[5e-4] * 3, [3e-3] * 3])
    S_Y = _spd(rng, np.r_[[1e-3] * 3, [1e-3] * 3])
    S_a = _spd(rng, np.r_[[3e-4] * 3, [2e-3] * 3])
    S_m = np.broadcast_to(_spd(rng, np.r_[[2e-4] * 3, [1e-3] * 3]), (n, 6, 6))
    common = {"Ad_common": Ad_c, "Sigma_common": S_a}
    default, old = [], []
    for _ in range(sessions):
        xi_Y = rng.multivariate_normal(np.zeros(6), S_Y)  # one draw per session
        a = rng.multivariate_normal(np.zeros(6), S_a)  # the one static T_G_anchor error
        e = rng.multivariate_normal(np.zeros(6), S_FK + S_m[0], size=n)
        eps = Ad @ xi_Y + Ad_c @ a + e
        default.append(fk_tier0(eps, Ad, S_Y, S_m, **common).Sigma_FK)
        old.append(fk_tier0(eps, Ad, S_Y, S_m, y_term="mean", **common).Sigma_FK)
    default_mean, old_mean = np.mean(default, axis=0), np.mean(old, axis=0)
    se = np.std(default, axis=0, ddof=1) / np.sqrt(sessions)
    assert np.all(np.abs(default_mean - S_FK) < 4 * se + 1e-12)
    bias = _centred(Ad, S_Y) - _uncentred(Ad, S_Y) + _centred(Ad_c, S_a) - _uncentred(Ad_c, S_a)
    assert np.all(np.abs(old_mean - (S_FK + bias)) < 4 * se + 1e-12)
    assert np.max(np.abs(old_mean - S_FK) / se) > 10.0  # the former form is visibly biased
    assert np.trace(old_mean) < np.trace(S_FK)  # ... and too small


def test_tier0_recovers_injected_joint_noise(robot):
    """Joint noise of 0.1 deg (est.): Sigma_FK from inside-out wrist poses (default y_term,
    centred) matches mean_i Ad(X^-1) J_b Sigma_q J_b^T Ad(X^-1)^T (true X and Y, so only FK
    and PnP noise)."""
    sigma_q = np.deg2rad(0.1)
    data, truth = generate_synthetic(config=SyntheticConfig(sigma_q_rad=sigma_q), rng=8)
    sc = truth.scene
    meas = inside_out_wrist_poses(data)
    tier0, eps = fk_tier0_from_measurements(robot, data, meas, sc.X, sc.Y, np.zeros((6, 6)))
    assert tier0.y_term_mode == "centred"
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


# -- the repository-wide slow marker (tests/conftest.py) --------------------------------------

_SLOW_DEMO = """
import pytest


@pytest.mark.slow
def test_slow():
    pass


def test_fast():
    pass
"""


@pytest.mark.parametrize(
    ("markexpr", "expected"),
    [
        (None, {"passed": 1, "skipped": 1}),
        ("slow", {"passed": 1, "deselected": 1}),
        ("slow or not slow", {"passed": 2}),
        ("not network", {"passed": 1, "skipped": 1}),
        ("not slow", {"passed": 1, "deselected": 1}),
        ("slowish or not slowish", {"passed": 1, "skipped": 1}),
        ("device(serial='slow') or not network", {"passed": 1, "skipped": 1}),
        ("not skip", {"passed": 1, "skipped": 1}),  # the hook runs after -m deselection
    ],
)
def test_slow_tests_run_only_when_the_marker_expression_names_them(
    tmp_path: Path, markexpr: str | None, expected: dict[str, int]
) -> None:
    """``tests/conftest.py`` on a toy suite (one slow, one fast test) in a subprocess: slow
    tests are skipped unless the ``-m`` expression names ``slow`` as an identifier; pytest's
    own ``-m`` filter still selects (README section 12, "Tests")."""
    conftest = Path(__file__).resolve().parents[2] / "conftest.py"
    (tmp_path / "conftest.py").write_text(conftest.read_text())
    (tmp_path / "pytest.ini").write_text("[pytest]\nmarkers =\n    slow: s\n    network: n\n")
    (tmp_path / "test_demo.py").write_text(_SLOW_DEMO)
    cmd = [sys.executable, "-m", "pytest", "-q", "-rs", "-p", "no:cacheprovider", str(tmp_path)]
    if markexpr is not None:
        cmd += ["-m", markexpr]
    env = {k: v for k, v in os.environ.items() if k != "PYTEST_ADDOPTS"}
    res = subprocess.run(cmd, cwd=tmp_path, env=env, capture_output=True, text=True, timeout=120)
    last = (res.stdout.strip().splitlines() or [""])[-1]  # the summary line
    counts = {kind: int(k) for k, kind in re.findall(r"(\d+) (passed|skipped|deselected)", last)}
    assert counts == expected, res.stdout + res.stderr
    assert ("slow test: run with -m slow" in res.stdout) == ("skipped" in expected)
