"""Tests of the measured-error input of the G0 simulator (README section 9; ADR-070 D12).

Every file here is synthetic (``status: "synthetic"``); nothing has been measured on the
robot. Pre-registration rule (README section 9): realistic-noise episodes are generated only
at rho >= 3.0; the guard test calls ``check_prereg`` directly and generates nothing in R. No
association or wrong-twin rate is computed.
"""

from __future__ import annotations

import copy
import dataclasses
import hashlib
import json
import pickle
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from scipy import stats

from dpt.core.se3 import adjoint_se3, exp_se3
from dpt.platform.so101 import default_so101
from sim.g0 import config as g0config
from sim.g0.config import VARIANTS, Cell, ErrorConfig, PreregistrationError, SimConfig
from sim.g0.episode import draw_robot_errors, draw_vectors, generate_episodes, psd_factor
from sim.g0.measured import (
    MIN_REPLICATES,
    SCHEMA,
    XY_LABELS,
    MeasuredErrors,
    MeasuredFileError,
    fit_g_depth,
    flange_covariance,
    load_measured,
    measured_dict,
    measured_sim_config,
    parse_measured,
    write_measured,
)
from sim.g0.world import TARGET

EXAMPLE = Path(__file__).parent / "data" / "measured_errors_synthetic.json"
#: The documented default configuration hash (docs/prereg/g0_draft.md section 5).
PRIOR_HASH = "a8339f3072e8a064a773526ae4969a3bc816811b6d9bd8c10c8bf7cff5b2fddb"
MC_N = 100_000  # Monte Carlo draws per covariance check
MC_TOL = 0.03  # "within 3 %" (whitened, see _whitened_error)
SEED = 20261215


@pytest.fixture(scope="module")
def robot():
    return default_so101()


@pytest.fixture(scope="module")
def example() -> MeasuredErrors:
    return load_measured(EXAMPLE)


@pytest.fixture(scope="module")
def example_doc() -> dict[str, Any]:
    return json.loads(EXAMPLE.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def forms(example: MeasuredErrors) -> dict[str, MeasuredErrors]:
    """The example as bootstrap replicates and as the equivalent 12 x 12 covariance."""
    doc = example.to_document()
    doc["xy"] = {"covariance": example.Sigma_XY.tolist()}
    return {"bootstrap": example, "covariance": parse_measured(doc)}


def _whitened_error(x: np.ndarray, S: np.ndarray) -> float:
    """``max |L^-1 cov(x) L^-T - I|`` with ``L L^T = S``: the sample covariance's relative
    error in every direction (diagonal) and its spurious correlations (off-diagonal)."""
    L = np.linalg.cholesky(np.atleast_2d(S))
    Li = np.linalg.inv(L)
    C = np.atleast_2d(np.cov(x, rowvar=False, ddof=1))
    return float(np.abs(Li @ C @ Li.T - np.eye(L.shape[0])).max())


def _recipe(err: ErrorConfig, n: int, seed: int) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """ADR-070 D12's sampling recipe written out: per block the base draw ``z`` and the
    Student-t factor ``w`` (1 for Gaussian), in the order :func:`draw_robot_errors` uses the
    stream."""
    rng = np.random.default_rng(seed)
    m = err.measured
    assert m is not None

    def factor() -> np.ndarray:
        if err.distribution != "student_t":
            return np.ones(n)
        return np.sqrt((err.t_dof - 2.0) / rng.chisquare(err.t_dof, n))

    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    if m.xy_rows is not None:  # one centred replicate per episode, with replacement
        z = err.scale * m.xy_rows[rng.integers(0, m.xy_rows.shape[0], size=n)]
    else:
        z = rng.standard_normal((n, 12)) @ psd_factor(err.Sigma_XY()).T
    out["xy"] = (z, factor())
    z = rng.standard_normal((n, 6)) @ psd_factor(err.Sigma_EE()).T
    out["fk"] = (z, factor())
    z = rng.standard_normal((n, 1)) * err.offset_std
    out["offset"] = (z, factor())
    return out


def _close(a: np.ndarray, b: np.ndarray) -> None:
    np.testing.assert_allclose(a, b, rtol=1e-12, atol=1e-12 * float(np.abs(b).max()))


# ------------------------------------------------------------------------ prior unchanged


def test_prior_configuration_is_unchanged():
    """Measured errors are opt-in: the default hash and the prior draws are as before."""
    assert SimConfig().generation_hash() == PRIOR_HASH
    assert ErrorConfig().measured is None
    assert "measured" not in g0config._canonical_json(SimConfig())
    for err in (ErrorConfig(), ErrorConfig(distribution="student_t", scale=1.25)):
        got = draw_robot_errors(err, 64, np.random.default_rng(3))
        rng = np.random.default_rng(3)  # the calls the simulator made before ADR-070 D12
        xy = draw_vectors(psd_factor(err.Sigma_XY()), 64, rng, err)
        ref = (
            xy[:, :6],
            xy[:, 6:],
            draw_vectors(psd_factor(err.Sigma_EE()), 64, rng, err),
            draw_vectors([[err.offset_std]], 64, rng, err)[:, 0],
            draw_vectors([[err.scale * err.sigma_s]], 64, rng, err)[:, 0],
        )
        for a, b in zip(got, ref, strict=True):
            assert np.array_equal(a, b)


# ------------------------------------------------------------------------------- loading


def test_example_file_loads(example, example_doc):
    m = example
    assert m.status == "synthetic" and m.xy_kind == "bootstrap" and m.n_replicates == 100
    assert m.sha256 == hashlib.sha256(EXAMPLE.read_bytes()).hexdigest()
    assert m.path == str(EXAMPLE) and m.fk_frame == "W"
    B = np.asarray(example_doc["xy"]["bootstrap"])
    assert np.array_equal(m.xy_bootstrap, B)
    _close(m.Sigma_XY, np.cov(B, rowvar=False, ddof=1))
    assert np.abs(B.mean(axis=0)).max() > 1e-4  # the example's replicates carry a mean
    assert np.abs(m.xy_rows.mean(axis=0)).max() < 1e-15  # ... which is removed
    _close(m.xy_rows.T @ m.xy_rows / m.n_replicates, m.Sigma_XY)
    assert np.abs(m.Sigma_XY[:6, 6:]).max() > 0.0  # X-Y cross block
    fk = example_doc["fk"]
    assert np.array_equal(m.Sigma_EE, flange_covariance(fk["covariance"], fk["T_E_W"]))
    assert (m.offset_sigma_s, m.jitter_sigma_s) == (1.5e-3, 2.5e-3)
    for arr in (m.Sigma_XY, m.Sigma_EE, m.xy_rows, m.xy_bootstrap, m.g_depth_points):
        assert not arr.flags.writeable
    s = m.summary()
    assert s["status"] == "synthetic" and s["n_replicates"] == 100 and s["sha256"] == m.sha256
    assert s["path"] == "tests/sim/data/measured_errors_synthetic.json"  # repo-relative
    assert s["latency_jitter_ms"] == pytest.approx(2.5)
    assert 0.0 < s["XY_max_abs_correlation"] < 1.0
    json.dumps(s, allow_nan=False)  # fit for summary.json


def _at(path: str, value: object) -> Callable[[dict[str, Any]], None]:
    keys = path.split("/")

    def mutate(doc: dict[str, Any]) -> None:
        d = doc
        for k in keys[:-1]:
            d = d[k]
        d[keys[-1]] = value

    return mutate


def _drop(path: str) -> Callable[[dict[str, Any]], None]:
    keys = path.split("/")

    def mutate(doc: dict[str, Any]) -> None:
        d = doc
        for k in keys[:-1]:
            d = d[k]
        del d[keys[-1]]

    return mutate


def _rows(f: Callable[[list[list[float]]], list[list[float]]]) -> Callable[[dict], None]:
    def mutate(doc: dict[str, Any]) -> None:
        doc["xy"]["bootstrap"] = f(doc["xy"]["bootstrap"])

    return mutate


_NOT_RIGID = (2.0 * np.eye(4)).tolist()
_BAD_FILES = [
    ("schema", _at("schema", "dpt.g0.other"), "not a dpt.g0.measured file"),
    ("version", _at("schema_version", 2), "unsupported schema_version"),
    ("version_bool", _at("schema_version", True), "unsupported schema_version"),
    ("status", _at("status", "prior"), "status must be one of"),
    ("unknown_key", _at("comment", "x"), "unknown top-level keys"),
    ("missing_block", _drop("latency"), "missing keys"),
    ("xy_both", _at("xy/covariance", np.eye(12).tolist()), "exactly one of"),
    ("xy_none", _drop("xy/bootstrap"), "exactly one of"),
    ("xy_unknown", _at("xy/mean", [0.0] * 12), "'xy' has unknown keys"),
    ("xy_labels", _at("xy/labels", list(XY_LABELS[6:] + XY_LABELS[:6])), "xy.labels"),
    ("xy_width", _rows(lambda r: [row[:11] for row in r]), "must be n x 12"),
    ("xy_ragged", _rows(lambda r: [r[0][:11], *r[1:]]), "numeric array"),
    ("xy_text", _rows(lambda r: [["a"] * 12, *r[1:]]), "numeric array"),
    ("xy_few", _rows(lambda r: r[: MIN_REPLICATES - 1]), "at least 50 replicates"),
    (
        "xy_cov_not_psd",
        lambda d: d.update(xy={"covariance": (-np.eye(12) * 1e-6).tolist()}),
        "xy.covariance is not positive semi-definite",
    ),
    ("fk_shape", _at("fk/covariance", np.eye(5).tolist()), r"must have shape \(6, 6\)"),
    (
        "fk_asymmetric",
        _at("fk/covariance", (np.eye(6) + np.triu(np.ones((6, 6)), 1) * 1e-3).tolist()),
        "fk.covariance must be symmetric",
    ),
    (
        "fk_not_psd",
        _at("fk/covariance", np.diag([1.0, 1.0, 1.0, 1.0, 1.0, -0.1]).tolist()),
        "not positive semi-definite",
    ),
    ("fk_frame", _at("fk/frame", "B"), "fk.frame must be one of"),
    ("fk_W_without_X", _drop("fk/T_E_W"), "needs fk.T_E_W"),
    ("fk_E_with_X", _at("fk/frame", "E"), "only used with fk.frame 'W'"),
    ("fk_not_rigid", _at("fk/T_E_W", _NOT_RIGID), "not a rigid transform"),
    ("offset_zero", _at("latency/offset_sigma_s", 0.0), "offset_sigma_s must be positive"),
    ("jitter_negative", _at("latency/jitter_sigma_s", -1e-3), "must be positive"),
    ("jitter_text", _at("latency/jitter_sigma_s", "2 ms"), "must be a number"),
    ("jitter_bool", _at("latency/jitter_sigma_s", True), "must be a number"),
    ("latency_missing", _drop("latency/jitter_sigma_s"), "latency needs"),
    ("g_one_point", _at("g_depth/points", [[1.0, 0.012]]), r"k x 2 with k >= 2"),
    ("g_same_D", _at("g_depth/points", [[1.0, 0.012], [1.0, 0.013]]), "two distinct"),
    ("g_negative", _at("g_depth/points", [[0.6, -0.006], [1.5, 0.02]]), "positive distances"),
    (
        "g_fit_b_negative",
        _at("g_depth/points", [[0.6, 0.02], [1.5, 0.01]]),
        r"b > 0 .*fitted from the points",
    ),
    ("g_fit_a_negative", _at("g_depth/points", [[0.5, 0.001], [1.5, 0.03]]), "a >= 0"),
    ("g_b_zero", _at("g_depth", {"a_m": 0.003, "b_per_m": 0.0}), r"b > 0 .*given"),
    ("g_both", _at("g_depth/a_m", 0.003), "either 'a_m' and 'b_per_m' or 'points'"),
    ("source", _at("source", "notes"), "source must be an object"),
]


@pytest.mark.parametrize(
    ("mutate", "message"), [b[1:] for b in _BAD_FILES], ids=[b[0] for b in _BAD_FILES]
)
def test_loader_rejects_malformed_files(tmp_path, example_doc, mutate, message):
    doc = copy.deepcopy(example_doc)
    mutate(doc)
    path = tmp_path / "measured_errors.json"
    path.write_text(json.dumps(doc), encoding="utf-8")
    with pytest.raises(MeasuredFileError, match=message) as info:
        load_measured(path)
    assert str(path) in str(info.value)


def test_loader_rejects_invalid_json(tmp_path, example_doc):
    text = json.dumps(example_doc)
    assert '"offset_sigma_s": 0.0015' in text
    cases = {
        "nan": (text.replace('"offset_sigma_s": 0.0015', '"offset_sigma_s": NaN'), "NaN"),
        "inf": (text.replace('"offset_sigma_s": 0.0015', '"offset_sigma_s": -Infinity'), "Inf"),
        "overflow": (text.replace('"offset_sigma_s": 0.0015', '"offset_sigma_s": 1e400'), "finite"),
        "duplicate": (text.replace('"status": "synthetic"', '"status": "a", "status": "b"'), ""),
        "truncated": (text[: len(text) // 2], "not valid UTF-8 JSON"),
        "array": ("[1, 2, 3]", "must be a JSON object"),
    }
    for name, (body, message) in cases.items():
        path = tmp_path / f"{name}.json"
        path.write_text(body, encoding="utf-8")
        with pytest.raises(MeasuredFileError, match=message or "duplicate key 'status'"):
            load_measured(path)
    path = tmp_path / "latin1.json"
    path.write_bytes(text.replace("not measured", "n\xe4t measured").encode("latin-1"))
    with pytest.raises(MeasuredFileError, match="not valid UTF-8 JSON"):
        load_measured(path)
    doc = copy.deepcopy(example_doc)
    doc["latency"]["offset_sigma_s"] = float("nan")  # only possible in memory
    with pytest.raises(MeasuredFileError, match="must be finite"):
        parse_measured(doc)


# ------------------------------------------------------------------------------- G depth


def test_g_depth_fit_and_cell_distances(example):
    """sigma_z(D) = a + b D^2 is fitted by least squares; each cell's sigma_z^G level then
    picks its own G distance D = sqrt((sigma - a) / b) (README section 9)."""
    pts = np.asarray(example.g_depth_points)
    A = np.stack([np.ones(len(pts)), pts[:, 0] ** 2], axis=1)
    a, b = np.linalg.solve(A.T @ A, A.T @ pts[:, 1])
    assert (example.g_depth_a, example.g_depth_b) == pytest.approx((a, b), rel=1e-12)
    assert fit_g_depth(pts) == (example.g_depth_a, example.g_depth_b)
    # two points determine the README's prior fit 2.2 + 10.0 D^2 mm exactly
    assert fit_g_depth([[0.6, 0.0058], [1.5, 0.0247]]) == pytest.approx((2.2e-3, 1.0e-2))
    err = example.error_config()
    prior = ErrorConfig()
    assert err.g_depth_noise() == example.g_depth_noise() != prior.g_depth_noise()
    distances = []
    for sigma in (0.015, 0.020, 0.025, 0.030, 0.035):
        cell = Cell(3.0, sigma, 0.10)
        D = cell.g_distance(err)
        assert D == pytest.approx(np.sqrt((sigma - a) / b), rel=1e-12)
        assert err.g_axial_std(np.array([D]))[0] == pytest.approx(sigma, rel=1e-12)
        assert abs(D - cell.g_distance(prior)) > 1e-3
        distances.append(D)
    assert np.all(np.diff(distances) > 0.0)
    with pytest.raises(ValueError, match="depth-model floor"):
        Cell(3.0, 0.003, 0.10).g_distance(err)  # below the measured floor a = 3.1 mm


# ------------------------------------------------------------------------- Monte Carlo


@pytest.mark.parametrize("scale", [1.0, 1.25])
@pytest.mark.parametrize("distribution", ["gaussian", "student_t"])
@pytest.mark.parametrize("form", ["bootstrap", "covariance"])
def test_draws_reproduce_the_measured_covariances(forms, form, distribution, scale):
    """n = 1e5 draws reproduce the generating covariances within 3 % (ADR-070 D12).

    Gaussian: the draws themselves. Student-t (nu = 4) has no finite fourth moment, so the
    plain sample covariance of 1e5 draws is not within 3 % for every seed (measured in this
    container over 20 seeds: the whitened error exceeded 0.03 in 5-7 seeds for the X-Y block
    and in 2-6 for the FK block, max 0.22).
    There the draws are checked as ``x = w z`` of the D12 recipe: ``z`` within 3 % as in the
    Gaussian case, one ``w = sqrt((nu - 2) / g)`` per vector with ``g ~ chi2_nu`` (KS test)
    and ``E[w^2] = 1`` (sample mean within 3 %), so ``cov(x) = cov(z)``.
    """
    m = forms[form]
    err = m.error_config(ErrorConfig(scale=scale, distribution=distribution))
    xi_X, xi_Y, xi_E, off, s_G = draw_robot_errors(err, MC_N, np.random.default_rng(SEED))
    parts = _recipe(err, MC_N, SEED)
    drawn = {"xy": np.concatenate([xi_X, xi_Y], axis=1), "fk": xi_E, "offset": off[:, None]}
    target = {"xy": err.Sigma_XY(), "fk": err.Sigma_EE(), "offset": [[err.offset_std**2]]}
    assert np.array_equal(err.Sigma_XY(), scale**2 * m.Sigma_XY)
    assert np.array_equal(err.Sigma_EE(), scale**2 * m.Sigma_EE)
    assert err.offset_std == scale * m.offset_sigma_s
    assert err.jitter_std == scale * m.jitter_sigma_s  # drawn per frame (episode test)
    assert not s_G.any()  # the file holds no depth-scale error: s_G = 0 as in the prior
    for name, (z, w) in parts.items():
        S = np.asarray(target[name], dtype=np.float64)
        _close(drawn[name], z * w[:, None])
        assert _whitened_error(z, S) < MC_TOL, name
        Li = np.linalg.inv(np.linalg.cholesky(S))
        assert np.abs(Li @ drawn[name].mean(axis=0)).max() < 0.02, name  # zero mean
        if distribution == "gaussian":
            assert np.array_equal(w, np.ones(MC_N))
            assert _whitened_error(drawn[name], S) < MC_TOL, name
        else:
            g = (err.t_dof - 2.0) / w**2
            assert stats.kstest(g, stats.chi2(err.t_dof).cdf).pvalue > 1e-3, name
            assert abs(np.mean(w**2) - 1.0) < MC_TOL, name
    if form == "bootstrap":  # every [xi_X; xi_Y] is a scaled replicate times w
        rows = drawn["xy"] / parts["xy"][1][:, None] / scale
        d = np.abs(rows[:500, None, :] - m.xy_rows[None]).max(axis=2).min(axis=1)
        assert d.max() < 1e-15  # each drawn row matches one replicate in every column


def test_resampling_covariance_equals_the_bootstrap_covariance(example):
    """Rows rescaled by sqrt(n / (n - 1)): resampling them reproduces the README bootstrap
    covariance 1/(n - 1) sum (xi - xi_bar)(xi - xi_bar)^T, the methods' Sigma_XY."""
    n = example.n_replicates
    c = example.xy_bootstrap - example.xy_bootstrap.mean(axis=0)
    _close(example.xy_rows, c * np.sqrt(n / (n - 1)))
    _close(example.xy_rows.T @ example.xy_rows / n, c.T @ c / (n - 1))
    with pytest.raises(ValueError, match="covariance, not replicates"):
        parse_measured(
            {**example.to_document(), "xy": {"covariance": example.Sigma_XY.tolist()}}
        ).resample_xy(3, np.random.default_rng(0))


# ------------------------------------------------------------------------- methods' model


@pytest.mark.parametrize("scale", [1.0, 1.25])
def test_methods_use_the_generating_covariances(forms, scale):
    """B5p's Sigma_c (ErrorConfig.error_model) is the covariance the draws come from."""
    prior = ErrorConfig(scale=scale).error_model()
    for form, m in forms.items():
        err = m.error_config(ErrorConfig(scale=scale))
        model = err.error_model()
        Sc, sl = model.Sigma_c(), model.c_slices()
        if m.xy_rows is not None:  # covariance of one uniformly resampled row, times scale^2
            generating = scale**2 * (m.xy_rows.T @ m.xy_rows) / m.xy_rows.shape[0]
        else:
            generating = scale**2 * np.asarray(m.xy_covariance)
        _close(Sc[:12, :12], generating)
        assert np.array_equal(model.Sigma_XY, err.Sigma_XY()), form
        assert np.abs(Sc[:6, 6:12]).max() > 0.0, form  # the X-Y cross block is used
        assert np.array_equal(Sc[sl["fk_E"], sl["fk_E"]], scale**2 * m.Sigma_EE), form
        latency = Sc[sl["latency"], sl["latency"]][0, 0]
        assert latency == pytest.approx(scale**2 * (1.5e-3**2 + 2.5e-3**2), rel=1e-12)
        assert Sc[sl["depth_scale"], sl["depth_scale"]][0, 0] == 0.0
        assert not Sc[:12, sl["fk_E"]].any()  # drawn independently
        assert np.array_equal(model.R_det, prior.R_det)  # wrist terms keep the prior (est.)
        assert (model.kappa_W, model.sigma_r) == (prior.kappa_W, prior.sigma_r)
        assert model.w_depth_sigma == prior.w_depth_sigma


# ------------------------------------------------------------------ identity and the guard


def test_configuration_hash_follows_the_file(tmp_path, example, example_doc):
    cfg = example.sim_config()
    h = cfg.generation_hash()
    assert h != PRIOR_HASH and cfg.errors.measured == example
    assert f'"sha256":"{example.sha256}"' in g0config._canonical_json(cfg)
    copy_path = tmp_path / "copy.json"
    copy_path.write_bytes(EXAMPLE.read_bytes())  # same bytes elsewhere: same identity
    assert measured_sim_config(copy_path).generation_hash() == h
    reformatted = tmp_path / "reformatted.json"
    reformatted.write_text(json.dumps(example_doc), encoding="utf-8")
    other = load_measured(reformatted)
    assert other.content_sha256 == example.content_sha256 and other.sha256 != example.sha256
    assert other.sim_config().generation_hash() != h  # the file's bytes count
    changed = copy.deepcopy(example_doc)
    changed["latency"]["jitter_sigma_s"] = 2.6e-3
    changed_path = tmp_path / "changed.json"
    changed_path.write_text(json.dumps(changed), encoding="utf-8")
    assert measured_sim_config(changed_path).generation_hash() not in (h, PRIOR_HASH)
    in_memory = dataclasses.replace(example, jitter_sigma_s=2.6e-3)  # keeps the file sha
    assert in_memory.sha256 == example.sha256 and in_memory != example
    assert in_memory.sim_config().generation_hash() != h
    from_dict = parse_measured(example_doc)
    assert from_dict.sha256 == from_dict.content_sha256 == example.content_sha256
    scaled = VARIANTS["errors_x1.25"].apply(cfg)
    assert scaled.errors.measured == example and scaled.errors.scale == 1.25
    assert scaled.generation_hash() not in (h, VARIANTS["errors_x1.25"].apply().generation_hash())
    t4 = VARIANTS["student_t4"].apply(cfg)
    assert t4.errors.measured == example and t4.errors.distribution == "student_t"
    assert t4.generation_hash() != h
    restored = pickle.loads(pickle.dumps(cfg))
    assert restored.generation_hash() == h and restored.errors.measured == example


def test_guard_refuses_measured_configurations_in_R(monkeypatch, example):
    """README section 9 discipline: measured errors are realistic noise; check_prereg is
    called directly and nothing is generated at rho < 3."""
    cfg = example.sim_config()
    assert not cfg.errors.robot_errors_zero and not cfg.errors.is_huge_axial_sanity
    assert not example.robot_errors_zero
    monkeypatch.setattr(g0config, "prereg_tag_exists", lambda repo=None: False)
    for rho in (1.0, 1.5, 2.0):
        for sigma in (0.020, 0.025, 0.030):
            cell = Cell(rho, sigma, 0.10)
            assert cell.in_realistic_region
            for c in (cfg, *(v.apply(cfg) for v in VARIANTS.values())):
                with pytest.raises(PreregistrationError):
                    g0config.check_prereg(cell, c)
                with pytest.raises(PreregistrationError):
                    g0config.check_prereg(cell, c, unlock=True)  # no tag yet
    g0config.check_prereg(Cell(3.0, 0.025, 0.10), cfg)  # rho >= 3 is allowed
    monkeypatch.setattr(g0config, "prereg_tag_exists", lambda repo=None: True)
    g0config.check_prereg(Cell(1.0, 0.025, 0.10), cfg, unlock=True)  # only after the tag
    for base in (SimConfig.zero_noise(), SimConfig.huge_axial()):  # no sanity shortcut
        with pytest.raises(ValueError, match="sanity configuration"):
            example.sim_config(base)
    with pytest.raises(TypeError, match="MeasuredErrors"):
        ErrorConfig(measured=object())  # type: ignore[arg-type]


# ----------------------------------------------------------------------------- episodes


@pytest.fixture(scope="module")
def measured_batch(example, robot):
    """Measured-error episodes at rho = 3 (allowed before the tag)."""
    return generate_episodes(Cell(3.0, 0.025, 0.05), 24, example.sim_config(), robot=robot)


def test_measured_episodes_at_rho_3(measured_batch, example, robot):
    b = measured_batch
    err = b.config.errors
    assert err.measured == example and b.config_hash == b.config.generation_hash()
    xy = np.concatenate([b.chain.xi_X, b.chain.xi_Y], axis=1)  # one replicate per episode
    assert (np.abs(xy[:, None, :] - example.xy_rows[None]).max(axis=2).min(axis=1) == 0).all()
    _close(b.chain.X_true, b.chain.X_hat @ exp_se3(b.chain.xi_X))
    assert np.unique(b.chain.delta_offset).size == b.n_episodes  # offset per episode
    fr = b.frames
    jitter = fr.delta_true - b.chain.delta_hat[fr.episode] - b.chain.delta_offset[fr.episode]
    assert fr.t.size > 400
    assert np.std(jitter) == pytest.approx(example.jitter_sigma_s, rel=0.15)  # per frame
    D = b.cell.g_distance(err)
    assert np.allclose(b.world.g_distance, D)
    assert abs(D - b.cell.g_distance(ErrorConfig())) > 1e-3  # measured depth model
    assert np.allclose(b.ledger.sigma_axial[:, TARGET], 0.025)  # the cell's sigma_z^G
    model = b.error_model()
    assert np.array_equal(model.Sigma_XY, example.Sigma_XY)
    assert np.array_equal(model.Sigma_EE, example.Sigma_EE)
    again = generate_episodes(Cell(3.0, 0.025, 0.05), 24, example.sim_config(), robot=robot)
    assert np.array_equal(again.chain.xi_E, b.chain.xi_E)
    assert np.array_equal(again.detections.u, b.detections.u, equal_nan=True)
    prior = generate_episodes(b.cell, 4, SimConfig(), robot=robot)
    assert not np.array_equal(prior.chain.xi_E, b.chain.xi_E[:4])


# ------------------------------------------------------------------- frames and writing


def test_flange_covariance_maps_wrist_twists(robot):
    """fk X Exp(eps_W) = fk Exp(Ad(X) eps_W) X, so Sigma_EE = Ad(X) Sigma_W Ad(X)^T."""
    rng = np.random.default_rng(4)
    X = robot.X
    Ad = adjoint_se3(X)
    for eps in rng.normal(0.0, 0.05, (5, 6)):
        np.testing.assert_allclose(X @ exp_se3(eps), exp_se3(Ad @ eps) @ X, atol=1e-12)
    A = rng.normal(size=(6, 6)) * 1e-3
    S = A @ A.T
    S = 0.5 * (S + S.T)
    _close(flange_covariance(S, X), Ad @ S @ Ad.T)
    eps = rng.multivariate_normal(np.zeros(6), S, size=200_000)
    assert _whitened_error(eps @ Ad.T, flange_covariance(S, X)) < MC_TOL


def test_writer_round_trip(tmp_path, example, forms):
    for name, m in forms.items():
        path = write_measured(tmp_path / f"{name}.json", m.to_document())
        back = load_measured(path)
        assert back.sha256 == hashlib.sha256(path.read_bytes()).hexdigest()
        assert back.content_sha256 == m.content_sha256
        assert back.summary()["path"] == f"{name}.json"  # outside the repository: name only
        for attr in ("Sigma_XY", "Sigma_EE", "xy_rows", "xy_bootstrap", "xy_covariance"):
            a, c = getattr(back, attr), getattr(m, attr)
            assert (a is None and c is None) or np.array_equal(a, c), attr
        assert (back.g_depth_a, back.g_depth_b) == (m.g_depth_a, m.g_depth_b)
    doc = measured_dict(
        status="synthetic",
        xy_covariance=example.Sigma_XY,
        fk_covariance=example.Sigma_EE,
        offset_sigma_s=1e-3,
        jitter_sigma_s=2e-3,
        g_depth_a=2.2e-3,
        g_depth_b=1.0e-2,
        source={"kind": "test"},
        created_utc="2026-12-15T00:00:00Z",
    )
    assert doc["schema"] == SCHEMA and doc["fk"]["frame"] == "E"
    m = load_measured(write_measured(tmp_path / "ab.json", doc))
    assert m.xy_kind == "covariance" and m.g_depth_points is None
    assert np.array_equal(m.Sigma_XY, example.Sigma_XY) and m.g_depth_a == 2.2e-3
    with pytest.raises(MeasuredFileError, match="at least 50"):
        measured_dict(
            status="synthetic",
            xy_bootstrap=example.xy_bootstrap[:10],
            fk_covariance=example.Sigma_EE,
            offset_sigma_s=1e-3,
            jitter_sigma_s=2e-3,
            g_depth_a=2.2e-3,
            g_depth_b=1.0e-2,
        )
    bad = {**doc, "status": "guess"}
    with pytest.raises(MeasuredFileError, match="status"):
        write_measured(tmp_path / "bad.json", bad)
    assert not (tmp_path / "bad.json").exists()
