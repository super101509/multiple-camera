"""Tests of M5 stage 1 (README section 6, M5, "Stage 1, per wrist frame"; section 8 B5, B5p).

Covers the chi-square gates (2-D and 3-D), the likelihood-ratio cost with the Schur
complement depth term, dustbins, the common-correction loop (ADR-063) on synthetic shared
errors, the B5 and full-S variants, and the equality of the batched DP path with the
``linear_sum_assignment`` reference. README M5-A1 and M5-A2 are stage-2 tests (window ILP);
the stage-1 analogue of M5-A1 (solver vs brute force on 1,000+ random small frames) is in
``test_solvers.py``, and M5-A2 is not implemented because stage 2 is not.

Every synthetic layout keeps fruit at least 3 mean diameters apart or uses hand-built
entries; no wrong-twin rate is computed (README section 9 pre-registration).
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest
from scipy.stats import chi2

from dpt.assoc import (
    DetectionBatch,
    EntryBatch,
    Stage1Config,
    b5_config,
    b5p_config,
    carry_common_correction,
    full_s_config,
    gls_common_correction,
    stage1,
    stage1_frame,
)
from dpt.assoc.bench import synthetic_batch
from dpt.prior import prior_error_model, project_entries
from dpt.prior.montecarlo import sample_gaussian
from tests.prior import toy_arm as ta

LAMBDA = 1e-6  # clutter density per px^2 for the tests (a simulator choice, est.)


def manual_entries(
    u: np.ndarray,
    S: np.ndarray,
    *,
    A: np.ndarray | None = None,
    Sigma_c: np.ndarray | None = None,
    z: np.ndarray | None = None,
    p_vis: float | np.ndarray = 0.9,
    P_D: float | np.ndarray = 0.95,
    valid: np.ndarray | None = None,
) -> EntryBatch:
    """One frame of hand-built entries; ``A = 0`` and ``Sigma_c = 0`` unless given."""
    u = np.asarray(u, dtype=float)[None]
    N = u.shape[1]
    S = np.broadcast_to(np.asarray(S, dtype=float), (1, N) + np.shape(S)[-2:])
    m = S.shape[-1]
    if A is None:
        A, Sigma_c = np.zeros((1, N, m, 1)), np.zeros((1, 1))
    return EntryBatch(
        u_hat=u,
        p_vis=p_vis,
        P_D=P_D,
        z_hat_s=None if z is None else np.asarray(z, dtype=float)[None],
        S_indep=S,
        A=np.broadcast_to(A, (1, N, m, A.shape[-1])),
        Sigma_c=Sigma_c,
        valid=None if valid is None else np.asarray(valid)[None],
    )


def manual_dets(u: np.ndarray, R: np.ndarray, z: np.ndarray | None = None) -> DetectionBatch:
    return DetectionBatch(
        u=np.asarray(u, dtype=float)[None],
        R=R,
        z=None if z is None else np.asarray(z, dtype=float)[None],
    )


@pytest.fixture(scope="module")
def four_fruit() -> dict:
    """Four fruit 0.1 m apart (rho >= 3) at about 0.2 m from W, ledger noise 1 mm."""
    sc = ta.scene(1.0)
    p_W = np.array([[0.0, 0.0, 0.20], [0.10, 0.0, 0.21], [-0.10, 0.02, 0.19], [0.0, 0.10, 0.22]])
    mu = ta.fruit_in_W(p_W, sc)
    model = prior_error_model(det_sigma_px=0.5)
    proj = project_entries(
        mu,
        ta.ledger_cov(mu, 0.001, 0.001),
        sc["T_B_E"],
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        J_b=sc["J_b"],
        q_dot=sc["q_dot"],
        radius=np.full(4, 0.015),
        with_depth=True,
    )
    return {"proj": proj, "model": model}


# --------------------------------------------------------------------------- gates and costs


def test_gate_thresholds() -> None:
    cfg = Stage1Config(lambda_clut=LAMBDA)
    assert cfg.gamma2 == pytest.approx(chi2.ppf(0.997, 2), rel=1e-9)
    assert cfg.gamma3 == pytest.approx(chi2.ppf(0.997, 3), rel=1e-9)
    assert round(cfg.gamma2, 2) == 11.62 and round(cfg.gamma3, 2) == 13.93


@pytest.mark.parametrize("config", ["full_s", "b5p"])
def test_rgb_gate_boundary(config: str) -> None:
    """d^2 = |nu|^2 / 10 with S + R = 10 I; just inside the gate matches, just outside not."""
    cfg = full_s_config(LAMBDA) if config == "full_s" else b5p_config(LAMBDA)
    r_gate = np.sqrt(cfg.gamma2 * 10.0)
    ent = manual_entries([[400.0, 240.0], [100.0, 100.0]], 9.0 * np.eye(2))
    for scale, inside in [(1 - 1e-6, True), (1 + 1e-6, False)]:
        dets = manual_dets([[400.0 + scale * r_gate, 240.0]], np.eye(2))
        res = stage1(ent, dets, cfg)
        assert res.d2[0, 0, 0] == pytest.approx(scale**2 * cfg.gamma2, rel=1e-12)
        assert bool(res.gate[0, 0, 0]) is inside
        assert bool(np.isfinite(res.cost[0, 0, 0])) is inside
        assert res.assignment[0, 0] == (0 if inside else -1)
        assert res.det_assignment[0, 0] == (0 if inside else -1)
        assert res.assignment[0, 1] == -1  # far entry: dustbin


def three_d_case(dz: float) -> tuple[EntryBatch, DetectionBatch, np.ndarray, np.ndarray]:
    """One RGB-D entry with pixel-depth correlation; detection innovation (3, -2, dz)."""
    L = np.array([[3.0, 0.0, 0.0], [1.0, 2.5, 0.0], [0.004, -0.002, 0.006]])
    S = L @ L.T  # px^2, px m, m^2
    R = np.diag([1.0, 2.0])
    ent = manual_entries([[400.0, 240.0]], S, z=[0.25])
    nu = np.array([3.0, -2.0, dz])
    dets = manual_dets([[403.0, 238.0]], R, z=[0.25 + dz])
    S3 = S.copy()
    S3[:2, :2] += R
    return ent, dets, S3, nu


def test_rgbd_cost_is_schur_complement_of_3d_density() -> None:
    """2-D cost plus -ln L^z (conditional depth density) = 3-D Gaussian NLL (README M5)."""
    cfg = full_s_config(LAMBDA)
    ent, dets, S3, nu = three_d_case(0.004)
    res = stage1(ent, dets, cfg)
    d2_3 = float(nu @ np.linalg.solve(S3, nu))
    assert res.used_depth[0, 0, 0]
    assert res.d2[0, 0, 0] == pytest.approx(d2_3, rel=1e-9)
    pd = 0.9 * 0.95
    lo, hi = cfg.depth_range_m
    expect = (
        0.5 * d2_3
        + 0.5 * np.log(np.linalg.det(2 * np.pi * S3))
        - np.log(pd / (1 - pd))
        + np.log(LAMBDA)
        - np.log(hi - lo)  # -ln f_clut^-1: uniform clutter depth on the valid range
    )
    assert res.cost[0, 0, 0] == pytest.approx(expect, rel=1e-10)


def test_rgbd_uses_3d_gate() -> None:
    """With depth the gate is d^2_3 <= gamma_3, so 2-D-impossible pairs between the two pass."""
    cfg = full_s_config(LAMBDA)
    _, _, S3, nu0 = three_d_case(0.0)
    # choose dz so that d^2_3 sits between gamma_2 and gamma_3, then just above gamma_3
    Si = np.linalg.inv(S3)
    for target, inside in [(0.5 * (cfg.gamma2 + cfg.gamma3), True), (cfg.gamma3 * 1.001, False)]:
        a, b, c = Si[2, 2], 2 * Si[2, :2] @ nu0[:2], nu0[:2] @ Si[:2, :2] @ nu0[:2] - target
        dz = (-b + np.sqrt(b * b - 4 * a * c)) / (2 * a)
        ent, dets, _, nu = three_d_case(dz)
        res = stage1(ent, dets, cfg)
        assert res.d2[0, 0, 0] == pytest.approx(target, rel=1e-9)
        assert bool(res.gate[0, 0, 0]) is inside
        assert res.assignment[0, 0] == (0 if inside else -1)


@pytest.mark.parametrize("z_det", [np.nan, 0.6, 0.05])
def test_missing_or_out_of_range_depth_falls_back_to_2d(z_det: float) -> None:
    cfg = full_s_config(LAMBDA)
    ent, _, S3, nu = three_d_case(0.0)
    dets = manual_dets([[403.0, 238.0]], np.diag([1.0, 2.0]), z=[z_det])
    res = stage1(ent, dets, cfg)
    assert not res.used_depth.any()
    d2_2 = float(nu[:2] @ np.linalg.solve(S3[:2, :2], nu[:2]))
    assert res.d2[0, 0, 0] == pytest.approx(d2_2, rel=1e-12)
    expect = (
        0.5 * d2_2
        + 0.5 * np.log(np.linalg.det(2 * np.pi * S3[:2, :2]))
        - np.log(0.855 / 0.145)
        + np.log(LAMBDA)
    )
    assert res.cost[0, 0, 0] == pytest.approx(expect, rel=1e-10)


def test_appearance_ratio_enters_cost() -> None:
    cfg = full_s_config(LAMBDA)
    ent, dets, _, _ = three_d_case(0.001)
    base = stage1(ent, dets, cfg).cost
    shifted = stage1(ent, dets, cfg, ln_La=np.full((1, 1, 1), 1.7)).cost
    assert shifted[0, 0, 0] == pytest.approx(base[0, 0, 0] - 1.7, rel=1e-12)


# --------------------------------------------------------------------------- dustbins


def test_entry_without_detection_goes_to_dustbin() -> None:
    S = 4.0 * np.eye(2)
    ent = manual_entries([[100.0, 100.0], [300.0, 100.0], [500.0, 100.0]], S)
    # detections for entries 0 and 2 only, plus one far clutter detection
    dets = manual_dets([[501.0, 99.0], [800.0, 400.0], [101.0, 101.0]], np.eye(2))
    for cfg in (full_s_config(LAMBDA), b5p_config(LAMBDA), b5_config(LAMBDA, 3.0)):
        res = stage1(ent, dets, cfg)
        np.testing.assert_array_equal(res.assignment, [[2, -1, 0]])
        np.testing.assert_array_equal(res.det_assignment, [[2, -1, 0]])
        assert np.isinf(res.cost[0, :, 1]).all()  # clutter is outside every gate


def test_gated_out_detection_is_new_or_clutter() -> None:
    """The only detection near entry 0 lies outside its gate: both go to their dustbins."""
    ent = manual_entries([[100.0, 100.0]], 4.0 * np.eye(2))
    dets = manual_dets([[100.0 + np.sqrt(11.62 * 5.0) + 1.0, 100.0]], np.eye(2))
    res = stage1(ent, dets, full_s_config(LAMBDA))
    assert not res.gate.any()
    np.testing.assert_array_equal(res.assignment, [[-1]])
    np.testing.assert_array_equal(res.det_assignment, [[-1]])


def test_unlikely_entry_prefers_its_dustbin() -> None:
    """A tiny p_vis P_D makes c_t >= 0 even for a perfect detection; p_vis P_D = 0 is invalid."""
    S = 4.0 * np.eye(2)
    dets = manual_dets([[100.0, 100.0]], np.eye(2))
    res = stage1(manual_entries([[100.0, 100.0]], S, p_vis=1e-9), dets, full_s_config(LAMBDA))
    assert res.gate[0, 0, 0] and res.cost[0, 0, 0] >= 0
    assert not res.admissible.any() and res.assignment[0, 0] == -1
    res0 = stage1(manual_entries([[100.0, 100.0]], S, p_vis=0.0), dets, full_s_config(LAMBDA))
    assert not res0.gate.any() and res0.assignment[0, 0] == -1


def test_gated_out_pairs_never_matched_random() -> None:
    rng = np.random.default_rng(11)
    b = synthetic_batch(400, 5, rng, n_clutter=3)
    cfgs = [b5p_config(1e-5), full_s_config(1e-5), b5_config(1e-5, 15.0, 0.01)]
    for cfg in cfgs:
        res = stage1(b.entries, b.detections, cfg)
        f, i = np.nonzero(res.assignment >= 0)
        j = res.assignment[f, i]
        assert res.gate[f, i, j].all()
        assert (res.cost[f, i, j] < 0).all()
        assert res.admissible[f, i, j].all()
        for fr in range(5):
            cands = res.candidates(fr)
            for ii, js in enumerate(cands):
                np.testing.assert_array_equal(np.sort(js), np.nonzero(res.gate[fr, ii])[0])
                assert np.all(np.diff(res.cost[fr, ii, js]) >= 0)


# --------------------------------------------------------------------------- B5 configuration


def test_b5_isotropic_cost_and_3d_gate_rule() -> None:
    """B5: S = sigma_iso^2 I px; 3-D gate |nu_u|^2/s_u^2 + nu_z^2/s_z^2 <= gamma_3 with depth."""
    s_u, s_z = 4.0, 0.01
    ent = manual_entries([[400.0, 240.0]], np.eye(3), z=[0.25])
    good_px = [[403.0, 238.0]]
    cfg3 = b5_config(LAMBDA, s_u, s_z)
    cfg2 = b5_config(LAMBDA, s_u)
    # pixels agree, depth 5 sigma off: rejected by the 3-D gate, accepted without it
    dets = manual_dets(good_px, np.eye(2), z=[0.25 + 5 * s_z])
    r3, r2 = stage1(ent, dets, cfg3), stage1(ent, dets, cfg2)
    assert r3.d2[0, 0, 0] == pytest.approx(13 / s_u**2 + 25.0)
    assert not r3.gate[0, 0, 0] and r3.assignment[0, 0] == -1
    assert r2.gate[0, 0, 0] and r2.assignment[0, 0] == 0
    assert not r2.used_depth.any()
    expect = 0.5 * 13 / s_u**2 + np.log(2 * np.pi * s_u**2) - np.log(0.855 / 0.145)
    assert r2.cost[0, 0, 0] == pytest.approx(expect + np.log(LAMBDA), rel=1e-12)
    # depth within the gate: 3-D statistic and gamma_3, cost stays 2-D by default
    dets_ok = manual_dets(good_px, np.eye(2), z=[0.25 + 2 * s_z])
    r_ok = stage1(ent, dets_ok, cfg3)
    assert r_ok.used_depth[0, 0, 0] and r_ok.gate[0, 0, 0]
    assert r_ok.cost[0, 0, 0] == pytest.approx(r2.cost[0, 0, 0], rel=1e-12)
    r_cost = stage1(ent, dets_ok, dataclasses.replace(cfg3, iso_depth_in_cost=True))
    lo, hi = cfg3.depth_range_m
    extra = 0.5 * 4.0 + 0.5 * np.log(2 * np.pi * s_z**2) - np.log(hi - lo)
    assert r_cost.cost[0, 0, 0] == pytest.approx(r2.cost[0, 0, 0] + extra, rel=1e-12)
    # no valid depth: 2-D gate
    dets_nan = manual_dets(good_px, np.eye(2), z=[np.nan])
    assert not stage1(ent, dets_nan, cfg3).used_depth.any()


def test_config_validation() -> None:
    with pytest.raises(ValueError):
        Stage1Config(lambda_clut=0.0)
    with pytest.raises(ValueError):
        Stage1Config(lambda_clut=1e-5, covariance="isotropic", common_correction=False)
    with pytest.raises(ValueError):
        Stage1Config(lambda_clut=1e-5, covariance="isotropic", sigma_iso_px=3.0)
    with pytest.raises(ValueError):
        b5p_config(1e-5, n_iter=0)
    with pytest.raises(ValueError):
        Stage1Config(lambda_clut=1e-5, depth_range_m=(0.5, 0.1))


# --------------------------------------------------------------------------- common correction


def test_shared_pixel_offset_recovered(four_fruit: dict) -> None:
    """A (6, -4) px offset on every detection is recovered as A_i c_hat (README M5, ADR-063)."""
    proj, model = four_fruit["proj"], four_fruit["model"]
    ent = EntryBatch.from_projection(proj, p_vis=0.9, P_D=0.95)
    rng = np.random.default_rng(0)
    off = np.array([6.0, -4.0])
    u = proj.u_hat + off + rng.normal(scale=0.5, size=(4, 2))
    perm = np.array([3, 1, 0, 2])
    dets = manual_dets(u[perm], model.R_det, z=proj.z_hat_s[perm])
    res = stage1(ent, dets, b5p_config(1e-5))
    np.testing.assert_array_equal(res.assignment[0], np.argsort(perm))
    assert res.converged[0]
    shift = proj.A @ res.c_hat[0]
    post = proj.A @ res.Sigma_c_post[0] @ np.swapaxes(proj.A, -1, -2)
    err = shift[:, :2] - off
    assert np.abs(err).max() < 1.0
    sd = np.sqrt(np.diagonal(post, axis1=-2, axis2=-1))[:, :2]
    assert (np.abs(err) < 3.0 * sd).all()
    assert np.abs(shift[:, 2]).max() < 1e-3  # depth unchanged by a pure pixel offset


def test_common_correction_posterior_is_calibrated(four_fruit: dict) -> None:
    """Linear-Gaussian shared errors c ~ N(0, Sigma_c): A_i (c_hat - c) has NEES 3 on average."""
    proj, model = four_fruit["proj"], four_fruit["model"]
    F, N = 3000, 4
    rng = np.random.default_rng(1)
    c_true = sample_gaussian(proj.Sigma_c, F, rng)  # (F, n_c); Sigma_c may be singular
    E = np.array(proj.S_indep)
    E[:, :2, :2] += model.R_det
    e = np.stack([sample_gaussian(E[i], F, rng) for i in range(N)], axis=1)  # (F, N, 3)
    shift = np.einsum("imc,fc->fim", proj.A, c_true)
    obs = np.concatenate([proj.u_hat, proj.z_hat_s[:, None]], -1) + shift + e
    rep = lambda a: np.broadcast_to(a, (F,) + a.shape)  # noqa: E731
    ent = EntryBatch(
        u_hat=rep(proj.u_hat),
        p_vis=0.9,
        P_D=0.95,
        z_hat_s=rep(proj.z_hat_s),
        S_indep=rep(proj.S_indep),
        A=rep(proj.A),
        Sigma_c=proj.Sigma_c,
    )
    dets = DetectionBatch(u=obs[..., :2], R=model.R_det, z=obs[..., 2])
    # the README gate (alpha = 0.003) rejects about 0.3 % of true pairs by design; a wide
    # gate keeps every true pair so that the posterior is checked on all frames
    res = stage1(ent, dets, b5p_config(LAMBDA, alpha=1e-9))
    assert (res.assignment == np.arange(N)).all()
    err = np.einsum("imc,fc->fim", proj.A, res.c_hat - c_true)
    P = np.einsum("imc,fcd,ind->fimn", proj.A, res.Sigma_c_post, proj.A)
    nees = np.einsum("fim,fim->fi", err, np.linalg.solve(P, err[..., None])[..., 0])
    assert abs(nees.mean() - 3.0) < 0.15  # sampling sd of the mean about 0.04
    # same geometry in every frame, so Sigma_c|t is one matrix: compare with the scatter
    P_post = res.Sigma_c_post[0]
    on = np.diag(P_post) > 1e-20  # the depth-scale entry has a zero prior here
    sd = np.sqrt(np.diag(P_post)[on])
    emp = np.cov((res.c_hat - c_true)[:, on].T)
    assert np.abs((emp - P_post[np.ix_(on, on)]) / np.outer(sd, sd)).max() < 0.1
    # the correction removes most of the shared shift
    assert (err**2).sum() < 0.1 * (shift**2).sum()


def test_common_correction_resolves_twin_that_full_s_swaps() -> None:
    """Hand-built twins (30 px apart, one occluded) under a shared 24 px shift.

    Per-pair costs with the full S (shared variance in every pair) hand the visible twin's
    detection to the occluded twin; B5p estimates the shift from the other entries and
    assigns it correctly. A constructed unit case, not a wrong-twin rate.
    """
    x = np.array([100.0, 300.0, 500.0, 530.0, 700.0])
    u_hat = np.stack([x, np.full(5, 240.0)], -1)
    A = np.broadcast_to(np.eye(2), (5, 2, 2))
    ent = manual_entries(u_hat, 4.0 * np.eye(2), A=A, Sigma_c=40.0**2 * np.eye(2))
    rng = np.random.default_rng(0)
    seen = np.array([0, 1, 2, 4])  # entry 3 (twin of entry 2) is occluded
    u = u_hat[seen] + [24.0, 0.0] + rng.normal(scale=0.5, size=(4, 2))
    dets = manual_dets(u, np.eye(2))
    full = stage1(ent, dets, full_s_config(LAMBDA))
    np.testing.assert_array_equal(full.assignment, [[0, 1, -1, 2, 3]])  # swapped
    b5p = stage1(ent, dets, b5p_config(LAMBDA))
    np.testing.assert_array_equal(b5p.assignment, [[0, 1, 2, -1, 3]])
    assert b5p.converged[0]
    np.testing.assert_allclose(b5p.c_hat[0], [24.0, 0.0], atol=1.0)


def test_b5p_single_iteration_equals_full_s() -> None:
    b = synthetic_batch(300, 4, np.random.default_rng(2), n_clutter=2)
    one = stage1(b.entries, b.detections, b5p_config(1e-5, n_iter=1))
    full = stage1(b.entries, b.detections, full_s_config(1e-5))
    np.testing.assert_allclose(one.cost, full.cost, rtol=1e-9)
    np.testing.assert_array_equal(one.assignment, full.assignment)
    assert not one.converged.any() and one.n_iter == 1
    assert full.converged.all() and full.c_hat is None
    # with a carried state (c0, P0) the first B5p pass still equals the full-S ablation
    rng = np.random.default_rng(8)
    Sc = np.asarray(b.entries.Sigma_c)
    c0 = sample_gaussian(Sc, 1, rng)[0]
    kw = {"c0": c0, "P0": 0.5 * Sc}
    one_c = stage1(b.entries, b.detections, b5p_config(1e-5, n_iter=1), **kw)
    full_c = stage1(b.entries, b.detections, full_s_config(1e-5), **kw)
    np.testing.assert_allclose(one_c.cost, full_c.cost, rtol=1e-9)
    assert not np.allclose(np.nan_to_num(full_c.cost, posinf=0), np.nan_to_num(full.cost, posinf=0))


def information_form_gls(
    ent: EntryBatch, dets: DetectionBatch, a: np.ndarray, R: np.ndarray, rng_z: tuple
) -> tuple[np.ndarray, np.ndarray]:
    """Reference GLS in information form, frame by frame (needs an invertible Sigma_c)."""
    F, N = ent.shape
    lo, hi = rng_z
    Sc_inv = np.linalg.inv(ent.Sigma_c)
    c_out, P_out = [], []
    for f in range(F):
        info, vec = Sc_inv.copy(), np.zeros(len(Sc_inv))
        for i in range(N):
            j = a[f, i]
            if j < 0:
                continue
            nu = np.r_[dets.u[f, j] - ent.u_hat[f, i], dets.z[f, j] - ent.z_hat_s[f, i]]
            rows = [0, 1, 2] if lo <= dets.z[f, j] <= hi else [0, 1]
            E = ent.S_indep[f, i].copy()
            E[:2, :2] += R
            Ak, Ek = ent.A[f, i][rows], E[np.ix_(rows, rows)]
            info += Ak.T @ np.linalg.solve(Ek, Ak)
            vec += Ak.T @ np.linalg.solve(Ek, nu[rows])
        P = np.linalg.inv(info)
        c_out.append(P @ vec)
        P_out.append(P)
    return np.array(c_out), np.array(P_out)


def test_gls_equals_information_form_reference() -> None:
    model = prior_error_model(sigma_s=0.01)  # every shared error non-degenerate
    b = synthetic_batch(40, 5, np.random.default_rng(3), model=model, n_clutter=1)
    rng = np.random.default_rng(4)
    a = np.where(rng.random((40, 5)) < 0.2, -1, b.true_det_of_entry)
    z = np.array(b.detections.z)
    z[rng.random(z.shape) < 0.3] = np.nan  # some pairs without wrist depth
    dets = dataclasses.replace(b.detections, z=z)
    cfg = b5p_config(1e-5)
    c_hat, P = gls_common_correction(b.entries, dets, a, cfg)
    c_ref, P_ref = information_form_gls(b.entries, dets, a, model.R_det, cfg.depth_range_m)
    sd = np.sqrt(np.diagonal(P_ref, axis1=-2, axis2=-1))
    assert np.abs((c_hat - c_ref) / sd).max() < 1e-6
    assert np.abs(P - P_ref).max() / np.abs(P_ref).max() < 1e-8
    # stage 1 returns the GLS of its final assignment
    res = stage1(b.entries, dets, cfg)
    c2, P2 = gls_common_correction(b.entries, dets, res.assignment, cfg)
    np.testing.assert_allclose(res.c_hat, c2, rtol=1e-9, atol=1e-12)
    np.testing.assert_allclose(res.Sigma_c_post, P2, rtol=1e-9, atol=1e-15)


def test_no_match_returns_prior_and_carry() -> None:
    b = synthetic_batch(3, 3, np.random.default_rng(5))
    cfg = b5p_config(1e-5)
    a = np.full((3, 3), -1)
    c0 = np.linspace(0.0, 1e-3, b.entries.A.shape[-1])
    c_hat, P = gls_common_correction(b.entries, b.detections, a, cfg, c0=c0)
    np.testing.assert_allclose(c_hat, np.broadcast_to(c0, c_hat.shape))
    np.testing.assert_allclose(P, np.broadcast_to(b.entries.Sigma_c, P.shape), atol=1e-20)
    Q = 1e-8 * np.eye(len(c0))
    c1, P1 = carry_common_correction(c_hat, P, Q)
    np.testing.assert_allclose(P1, P + Q)
    res = stage1(b.entries, b.detections, cfg, c0=c1, P0=P1)
    assert res.c_hat.shape == c_hat.shape and res.converged.all()


# --------------------------------------------------------------------------- batching


@pytest.mark.parametrize("with_depth", [True, False])
def test_batched_dp_equals_scipy_reference(with_depth: bool) -> None:
    b = synthetic_batch(300, 5, np.random.default_rng(6), n_clutter=3, with_depth=with_depth)
    cfgs = [b5p_config(1e-5), full_s_config(1e-5), b5_config(1e-5, 15.0, 0.01)]
    for cfg in cfgs:
        fast = stage1(b.entries, b.detections, cfg)
        ref = stage1_frame(b.entries, b.detections, cfg)
        np.testing.assert_array_equal(fast.assignment, ref.assignment)
        np.testing.assert_allclose(fast.total_cost, ref.total_cost, rtol=1e-12)
        if not with_depth:
            assert not fast.used_depth.any()


def test_chunking_and_padding_do_not_change_results() -> None:
    b = synthetic_batch(50, 4, np.random.default_rng(7), n_clutter=2)
    cfg = b5p_config(1e-5)
    ref = stage1(b.entries, b.detections, cfg)
    small = stage1(b.entries, b.detections, dataclasses.replace(cfg, chunk=7))
    for name in ("assignment", "cost", "c_hat", "Sigma_c_post", "converged"):
        np.testing.assert_array_equal(getattr(small, name), getattr(ref, name))
    # one padding entry (NaN everywhere) and one padding detection
    e = b.entries
    F = 50

    def pad(a: np.ndarray, fill: float = np.nan) -> np.ndarray:
        a = np.asarray(a)
        return np.concatenate([a, np.full(a[:, :1].shape, fill)], axis=1)

    ent_p = EntryBatch(
        u_hat=pad(e.u_hat),
        p_vis=pad(e.p_vis, 0.9),
        P_D=pad(e.P_D, 0.95),
        z_hat_s=pad(e.z_hat_s),
        S_indep=pad(e.S_indep),
        A=pad(e.A),
        Sigma_c=e.Sigma_c,
        valid=np.c_[np.ones((F, 4), bool), np.zeros((F, 1), bool)],
    )
    d = b.detections
    dets_p = DetectionBatch(
        u=pad(d.u, 0.0),
        R=d.R,
        z=pad(d.z, 0.2),
        valid=np.c_[np.ones((F, 6), bool), np.zeros((F, 1), bool)],
    )
    res = stage1(ent_p, dets_p, cfg)
    np.testing.assert_array_equal(res.assignment[:, :4], ref.assignment)
    assert (res.assignment[:, 4] == -1).all() and (res.det_assignment[:, 6] == -1).all()
    np.testing.assert_allclose(res.c_hat, ref.c_hat, rtol=1e-9, atol=1e-15)
    np.testing.assert_allclose(res.cost[:, :4, :6], ref.cost, rtol=1e-9)
