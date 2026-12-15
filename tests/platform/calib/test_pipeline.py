"""The M0.3 pipeline end to end on synthetic sessions: split, PnP, closed form, BA, Delta q
rule, bootstrap, cross-check, acceptance, FK tier-0 and calib.json (README sections 5, 9)."""

from __future__ import annotations

import numpy as np
import pytest

from dpt.platform.calib import (
    PITCH_JOINTS,
    BAOptions,
    CalibFileError,
    CalibrationOptions,
    SyntheticConfig,
    calibrate,
    generate_synthetic,
    pose_difference,
    read_calib_json,
)
from dpt.platform.calib.__main__ import main


def test_default_session_passes_acceptance(calibrated, session):
    res = calibrated
    _, truth = session
    sc = truth.scene
    acc = res.acceptance
    assert acc is not None and acc.passed, acc.summary()
    dtx, drx = pose_difference(sc.X, res.X)
    dty, dry = pose_difference(sc.Y, res.Y)
    assert dtx < 3e-4 and np.rad2deg(drx) < 0.05
    assert dty < 5e-4 and np.rad2deg(dry) < 0.05
    assert not res.delta_q_kept  # no joint offset in the truth: not worth 10 %
    assert acc.get("heldout_over_train_rms").value <= 1.2
    assert acc.get("fk_free_loop_G_anchor").value < 0.5
    assert acc.get("chain_heldout_W_median").passed is None  # reported, not gated
    assert acc.get("closed_form_Y_andreff_mm").passed is None  # not in the README list
    counts = res.counts
    assert counts["train"]["W_anchor"] + counts["heldout"]["W_anchor"] == 36


def test_final_covariance(calibrated):
    res = calibrated
    S = res.Sigma_XYDelta
    assert res.labels[:12] == tuple(
        f"{c}.{a}"
        for c in "XY"
        for a in ("rho_x", "rho_y", "rho_z", "theta_x", "theta_y", "theta_z")
    )
    assert S.shape == (12, 12) and np.allclose(S, S.T)
    assert np.linalg.eigvalsh(S).min() > 0
    assert np.abs(S[:6, 6:]).max() > 0  # X-Y cross block kept
    cc = res.cross_check
    assert cc is not None and cc.gn_floor and cc.excess_scale >= 1.0
    # the final covariance is at least the Gauss-Newton one in every direction
    G, labels = res.fit.marginal(("X", "Y"))
    assert labels == res.labels
    assert np.linalg.eigvalsh(S - G).min() > -1e-9 * np.abs(G).max()
    # half-widths come from samples mapped to the final covariance
    for key in ("X.trans", "X.rot", "Y.trans", "Y.rot"):
        assert res.half_widths[key] > 0
    # tier-0 FK residuals from the inside-out wrist pose of every W view (README "FK chain")
    assert res.fk is not None and res.fk.Sigma_FK.shape == (6, 6)
    assert res.fk.n == res.counts["train"]["W_anchor"] + res.counts["heldout"]["W_anchor"]


def test_calib_json_round_trip(calibrated, tmp_path):
    path = calibrated.to_json(tmp_path / "calib.json")
    cf = read_calib_json(path)
    assert np.array_equal(cf.X, calibrated.X) and np.array_equal(cf.Y, calibrated.Y)
    assert np.array_equal(cf.Sigma_XYDelta, calibrated.Sigma_XYDelta)
    assert cf.doc["status"] == "synthetic" and cf.doc["code_commit"] is None
    assert cf.doc["urdf_sha256"] == calibrated.meta["urdf_sha256"]
    assert cf.doc["report"]["acceptance"]["passed"] is True
    assert set(cf.cameras) == {"W", "G"}


def test_delta_q_kept_when_it_helps(robot, tmp_path):
    dq = (0.0, 0.008, -0.006, 0.005, 0.0)
    data, truth = generate_synthetic(config=SyntheticConfig(delta_q_rad=dq), rng=11)
    res = calibrate(data, robot, run_bootstrap=False)
    assert res.delta_q_kept
    assert res.heldout["with_dq"].robust_rms <= 0.9 * res.heldout["without_dq"].robust_rms
    j = list(PITCH_JOINTS)
    assert np.abs(res.params.delta_q[j] - np.asarray(dq)[j]).max() < np.deg2rad(0.03)
    assert res.labels[-3:] == ("dq.shoulder_lift", "dq.elbow_flex", "dq.wrist_flex")
    with pytest.raises(CalibFileError):  # no bootstrap: no covariance to write
        res.to_json(tmp_path / "calib.json")
    assert not (tmp_path / "calib.json").exists()


@pytest.mark.parametrize("seed", [100, 102])
def test_robust_to_outliers_and_bad_poses(robot, seed):
    """5 % displaced corners (5-40 px), two poses with a 3 deg joint error and 0.02 deg joint
    noise (all est.): the Huber BA stays within 1 mm and 0.15 deg; plain least squares does
    worse."""
    cfg = SyntheticConfig(outlier_rate=0.05, n_bad_poses=2, sigma_q_rad=float(np.deg2rad(0.02)))
    data, truth = generate_synthetic(config=cfg, rng=seed)
    sc = truth.scene
    opt = CalibrationOptions(try_delta_q=False)
    res = calibrate(data, robot, opt, run_bootstrap=False)
    dtx, drx = pose_difference(sc.X, res.X)
    dty, dry = pose_difference(sc.Y, res.Y)
    assert dtx < 1e-3 and np.rad2deg(drx) < 0.15
    assert dty < 1e-3 and np.rad2deg(dry) < 0.1
    lin = calibrate(
        data,
        robot,
        CalibrationOptions(try_delta_q=False, ba=BAOptions(loss="linear")),
        run_bootstrap=False,
    )
    assert pose_difference(sc.X, lin.X)[0] + pose_difference(sc.Y, lin.Y)[0] > dtx + dty


def test_command_line_demo(tmp_path, capsys):
    out = tmp_path / "calib.json"
    assert main(["--n-boot", "20", "--out", str(out)]) == 0
    text = capsys.readouterr().out
    assert "SYNTHETIC" in text and "overall:" in text
    assert read_calib_json(out).doc["status"] == "synthetic"
