"""calib.json writer and reader (README sections 5, 7 and 12: 4x4 row-major float64 poses,
SI units, the joint covariance of [xi_X; xi_Y; Delta q] with the X-Y cross block)."""

from __future__ import annotations

import json

import numpy as np
import pytest

from dpt.core.se3 import exp_se3
from dpt.platform.calib import (
    CAMERA_G_D435I,
    CAMERA_W_D405,
    BootstrapOptions,
    CalibFileError,
    CalibrationOptions,
    calib_dict,
    calibrate,
    read_calib_json,
    stacked_labels,
    write_calib_json,
)
from dpt.platform.calib.calib_json import SCHEMA, XY_LABELS, check_bootstrap_samples


def _doc(rng: np.random.Generator, dq: bool = False, **kw):
    labels = stacked_labels((1, 2, 3) if dq else ())
    A = rng.normal(size=(len(labels), len(labels))) * 1e-4
    S = A @ A.T
    args = {
        "X": exp_se3(rng.normal(0.0, 0.3, 6)),
        "Y": exp_se3(rng.normal(0.0, 0.3, 6)),
        "Sigma_XYDelta": S,
        "labels": labels,
        "T_B_anchor": exp_se3(rng.normal(0.0, 0.3, 6)),
        "T_E_flag": exp_se3(rng.normal(0.0, 0.3, 6)),
        "delta_q": np.array([0.0, 1e-3, -2e-3, 3e-3, 0.0]) if dq else None,
        "delta_q_fitted": dq,
        "cameras": {"W": CAMERA_W_D405, "G": CAMERA_G_D435I},
        "dist": {"W": np.zeros(5)},
        "urdf_sha256": "0" * 64,
        "report": {"nan_is_null": float("nan")},
    }
    args.update(kw)
    return args


@pytest.mark.parametrize("dq", [False, True], ids=["no_dq", "dq"])
def test_round_trip_is_bit_exact(tmp_path, dq):
    args = _doc(np.random.default_rng(0), dq)
    path = write_calib_json(tmp_path / "calib.json", calib_dict(**args))
    cf = read_calib_json(path)
    assert np.array_equal(cf.X, args["X"]) and np.array_equal(cf.Y, args["Y"])
    assert np.array_equal(cf.T_B_anchor, args["T_B_anchor"])
    assert np.array_equal(cf.T_E_flag, args["T_E_flag"])
    assert np.array_equal(cf.Sigma_XYDelta, args["Sigma_XYDelta"])
    assert cf.labels == args["labels"] and cf.delta_q_fitted == dq
    np.testing.assert_array_equal(cf.Sigma_XY, args["Sigma_XYDelta"][:12, :12])
    assert cf.cameras["W"] == CAMERA_W_D405 and cf.cameras["G"] == CAMERA_G_D435I
    doc = json.loads(path.read_text(), parse_constant=lambda c: pytest.fail(f"non-JSON {c}"))
    assert doc["schema"] == SCHEMA and doc["code_commit"] is None  # placeholder
    assert doc["report"]["nan_is_null"] is None
    assert doc["conventions"]["xi_X_frame"] == "W" and doc["conventions"]["xi_Y_frame"] == "B"
    assert len(doc["T_E_W"]) == 4 and all(len(row) == 4 for row in doc["T_E_W"])  # row-major


def test_rejects_bad_inputs(tmp_path):
    rng = np.random.default_rng(1)
    bad_pose = np.eye(4)
    bad_pose[0, 0] = 1.01
    with pytest.raises(CalibFileError):
        calib_dict(**_doc(rng, X=bad_pose))
    S = _doc(rng)["Sigma_XYDelta"].copy()
    S[0, 1] += 1e-3
    with pytest.raises(CalibFileError):
        calib_dict(**_doc(rng, Sigma_XYDelta=S))  # not symmetric
    with pytest.raises(CalibFileError):
        calib_dict(**_doc(rng, Sigma_XYDelta=-np.eye(12)))  # not PSD
    with pytest.raises(CalibFileError):
        calib_dict(**_doc(rng, Sigma_XYDelta=np.full((12, 12), np.nan)))
    with pytest.raises(CalibFileError):
        calib_dict(**_doc(rng, labels=XY_LABELS[6:] + XY_LABELS[:6]))
    with pytest.raises(CalibFileError):
        calib_dict(**_doc(rng, status="guess"))


def test_reader_checks_schema_and_consistency(tmp_path):
    path = write_calib_json(tmp_path / "c.json", calib_dict(**_doc(np.random.default_rng(2))))
    doc = json.loads(path.read_text())
    for mutate in (
        lambda d: d.update(schema="other"),
        lambda d: d.update(schema_version=99),
        lambda d: d["delta_q"].update(fitted=True),  # no dq labels
        lambda d: d.pop("T_G_B"),
    ):
        broken = json.loads(json.dumps(doc))
        mutate(broken)
        p = tmp_path / "broken.json"
        p.write_text(json.dumps(broken))
        with pytest.raises(CalibFileError):
            read_calib_json(p)


# ------------------------------------------- optional bootstrap samples (ADR-070 D12)


def _samples(rng: np.random.Generator, S: np.ndarray, n: int = 60) -> np.ndarray:
    """``n`` centred rows whose ``1/(n - 1)`` sample covariance is ``S`` (to round-off)."""
    Z = rng.normal(size=(n, S.shape[0]))
    Z -= Z.mean(axis=0)
    Lc = np.linalg.cholesky(Z.T @ Z / (n - 1))
    return Z @ np.linalg.inv(Lc).T @ np.linalg.cholesky(S).T


@pytest.mark.parametrize("dq", [False, True], ids=["no_dq", "dq"])
def test_bootstrap_samples_round_trip(tmp_path, dq):
    rng = np.random.default_rng(5)
    args = _doc(rng, dq)
    B = _samples(rng, args["Sigma_XYDelta"])
    path = write_calib_json(tmp_path / "calib.json", calib_dict(**args, bootstrap_samples=B))
    cf = read_calib_json(path)
    assert np.array_equal(cf.bootstrap_samples, B)  # bit-exact
    assert cf.bootstrap_samples.shape == (60, len(args["labels"]))
    doc = json.loads(path.read_text())
    assert len(doc["covariance"]["bootstrap_samples"]) == 60
    assert "bootstrap_samples" in doc["conventions"]
    old = write_calib_json(tmp_path / "old.json", calib_dict(**args))  # without the field
    assert "bootstrap_samples" not in json.loads(old.read_text())["covariance"]
    assert read_calib_json(old).bootstrap_samples is None


def test_bootstrap_samples_are_checked(tmp_path):
    rng = np.random.default_rng(6)
    args = _doc(rng)
    B = _samples(rng, args["Sigma_XYDelta"])
    for bad, message in (
        (B[:, :11], "must be n x 12"),
        (B[:1], "n >= 2"),
        (np.where(np.arange(12) == 0, np.nan, B), "non-finite"),
        (1.1 * B, "not Sigma_XYDelta"),
        (B[:, ::-1], "not Sigma_XYDelta"),  # columns out of label order
    ):
        with pytest.raises(CalibFileError, match=message):
            calib_dict(**args, bootstrap_samples=bad)
    path = write_calib_json(tmp_path / "c.json", calib_dict(**args, bootstrap_samples=B))
    doc = json.loads(path.read_text())
    rows = doc["covariance"]["bootstrap_samples"]
    for value, message in (
        (rows[:-1], "not Sigma_XYDelta"),
        ([["x"] * 12] * 3, "numeric array"),
        ([[0.0] * 12], "n >= 2"),
    ):
        broken = json.loads(json.dumps(doc))
        broken["covariance"]["bootstrap_samples"] = value
        p = tmp_path / "broken.json"
        p.write_text(json.dumps(broken))
        with pytest.raises(CalibFileError, match=message):
            read_calib_json(p)


def test_pipeline_writes_the_transformed_bootstrap_samples(calibrated, tmp_path):
    """calib.json carries CrossCheck.transform_samples of the bootstrap replicates: the
    input of the simulator's measured_errors.json (sim/g0/measured.py)."""
    res = calibrated
    xi = res.cross_check.transform_samples(res.bootstrap.xi)
    assert np.array_equal(res.bootstrap_samples, xi)
    S = res.Sigma_XYDelta
    np.testing.assert_allclose(np.cov(xi, rowvar=False), S, rtol=0, atol=1e-12 * np.abs(S).max())
    cf = read_calib_json(res.to_json(tmp_path / "calib.json"))
    assert np.array_equal(cf.bootstrap_samples, res.bootstrap_samples)
    assert cf.bootstrap_samples.shape == (60, len(cf.labels))
    assert np.array_equal(cf.Sigma_XYDelta, S)


def test_check_bootstrap_samples_is_the_writer_check():
    """The public check is the one calib_dict and read_calib_json apply (ADR-070 D12)."""
    rng = np.random.default_rng(7)
    S = _doc(rng)["Sigma_XYDelta"]
    B = _samples(rng, S)
    out = check_bootstrap_samples(B.tolist(), S)
    assert out.dtype == np.float64 and np.array_equal(out, B)
    few = _samples(rng, S, n=60)[:6]  # 6 rows span at most 5 of the 12 directions
    with pytest.raises(CalibFileError, match="not Sigma_XYDelta"):
        check_bootstrap_samples(few, S)


def test_pipeline_omits_replicates_that_cannot_reproduce_sigma(session, robot, tmp_path):
    """Fewer replicates than parameters: the cross-check transform cannot map them onto the
    full-rank final covariance (its gain in their null directions is ~1e150), so calib.json
    is still written, without ``bootstrap_samples`` and with the reason (ADR-070 D12; before
    this rule ``to_json`` raised CalibFileError)."""
    data, _ = session
    res = calibrate(data, robot, CalibrationOptions(bootstrap=BootstrapOptions(6, seed=0)))
    n, d = res.bootstrap.xi.shape
    assert n <= d
    with pytest.raises(CalibFileError, match="not Sigma_XYDelta"):
        check_bootstrap_samples(
            res.cross_check.transform_samples(res.bootstrap.xi), res.Sigma_XYDelta
        )
    assert res.bootstrap_samples is None
    assert res.bootstrap_samples_omitted == (
        f"the sample covariance of bootstrap_samples is not Sigma_XYDelta: {n} replicates for "
        f"{d} parameters span at most {n - 1} directions"
    )
    path = res.to_json(tmp_path / "calib.json")
    cov = json.loads(path.read_text())["covariance"]
    assert "bootstrap_samples" not in cov
    assert cov["bootstrap_samples_omitted"] == res.bootstrap_samples_omitted
    cf = read_calib_json(path)
    assert cf.bootstrap_samples is None
    assert np.array_equal(cf.Sigma_XYDelta, res.Sigma_XYDelta)


def test_enough_replicates_are_kept_without_a_note(calibrated, tmp_path):
    """With n_boot = 60 the replicates are written and no omission note appears."""
    assert calibrated.bootstrap_samples_omitted is None
    cov = json.loads(calibrated.to_json(tmp_path / "calib.json").read_text())["covariance"]
    assert "bootstrap_samples_omitted" not in cov
    assert len(cov["bootstrap_samples"]) == 60
