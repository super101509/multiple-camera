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
    CalibFileError,
    calib_dict,
    read_calib_json,
    stacked_labels,
    write_calib_json,
)
from dpt.platform.calib.calib_json import SCHEMA, XY_LABELS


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
