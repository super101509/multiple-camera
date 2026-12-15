"""Tests of the M2 projection prior (README section 6, M2; test M2-A1).

* M2-A1: every analytic Jacobian against central finite differences and against
  complex-step derivatives (an autodiff-grade reference: no subtractive cancellation) of
  the exact nonlinear chain; relative error <= 1e-6.
* ``S`` against Monte Carlo sampling of every error source, per source and all together.
* Adjacent twins have ``A_i ~ A_j``, so the shared error nearly cancels in their offset.
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from dpt.core.se3 import exp_se3
from dpt.prior.errors import (
    ErrorModel,
    QuadraticDepthNoise,
    diag_pose_cov,
    prior_error_model,
)
from dpt.prior.montecarlo import sample_innovations
from dpt.prior.projection import (
    depth_contributions,
    predict_exact,
    project_entries,
    stacked_covariance,
    trace_contributions,
    trace_shares,
)
from tests.prior import toy_arm as ta

RADIUS = 0.015
P_W = np.array([[0.0, 0.0, 0.18], [0.03, 0.012, 0.16], [-0.045, 0.02, 0.21]])


@pytest.fixture(scope="module")
def sc():
    return ta.scene(1.0)


@pytest.fixture(scope="module")
def mu(sc):
    return ta.fruit_in_W(P_W, sc)


def tier1_model(with_flange: bool = True, cross: bool = True) -> ErrorModel:
    """Model exercising every block: X-Y cross covariance, tier 1, flange term, s_G."""
    base = prior_error_model(sigma_s=0.01)
    Sxy = base.Sigma_XY
    if cross:  # a full correlation matrix (cross block included) with the prior stds
        G = np.random.default_rng(7).normal(size=(12, 12))
        C = G @ G.T + 12.0 * np.eye(12)
        d = np.sqrt(np.diag(C))
        sd = np.sqrt(np.diag(base.Sigma_XY))
        Sxy = C / np.outer(d, d) * np.outer(sd, sd)
    return dataclasses.replace(
        base,
        Sigma_XY=Sxy,
        Sigma_q=np.diag(np.deg2rad([0.15, 0.2, 0.2, 0.25, 0.3]) ** 2),
        Sigma_EE=base.Sigma_EE * 0.25 if with_flange else None,
    )


def measure(mu, T_B_E, X, Y, scale=1.0):
    u, z_s, _ = predict_exact(scale * mu, T_B_E, X, Y, ta.CAM_W, np.full(len(mu), RADIUS), 1.0)
    return np.concatenate([u, z_s[:, None]], axis=1)  # (N, 3)


def central_diff(f, dim, h):
    cols = []
    for k in range(dim):
        e = np.zeros(dim)
        e[k] = h
        cols.append((f(e) - f(-e)) / (2 * h))
    return np.stack(cols, axis=-1)  # (N, 3, dim)


def rel_err(J, ref):
    return np.abs(J - ref).max() / np.abs(ref).max()


@pytest.mark.parametrize("with_depth", [False, True])
def test_m2_a1_jacobians_central_differences(sc, mu, with_depth):
    """M2-A1: analytic Jacobians vs central differences of the exact chain, rel. err <= 1e-6."""
    model = tier1_model()
    proj = project_entries(
        mu,
        ta.ledger_cov(mu, 0.025, 0.002),
        sc["T_B_E"],
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        J_b=sc["J_b"],
        q_dot=sc["q_dot"],
        radius=np.full(3, RADIUS),
        with_depth=with_depth,
    )
    m = proj.m
    T, X, Y, q, qd = sc["T_B_E"], sc["X"], sc["Y"], sc["q"], sc["q_dot"]
    h = 1e-6
    refs = {
        "J_X": central_diff(lambda d: measure(mu, T, X @ exp_se3(d), Y), 6, h),
        "J_Y": central_diff(lambda d: measure(mu, T, X, Y @ exp_se3(d)), 6, h),
        "J_E": central_diff(lambda d: measure(mu, T @ exp_se3(d), X, Y), 6, h),
        "J_q": central_diff(lambda d: measure(mu, ta.fk(q + d), X, Y), 5, h),
        "Jtv": central_diff(lambda d: measure(mu, ta.fk(q - qd * d[0]), X, Y), 1, h)[..., 0],
        "J_s": central_diff(lambda d: measure(mu, T, X, Y, 1.0 + d[0]), 1, h)[..., 0],
    }
    J_mu_ref = np.stack(
        [
            central_diff(lambda d, i=i: measure(mu + _row(i, d), T, X, Y)[i], 3, h)
            for i in range(len(mu))
        ]
    )
    errs = {"J_mu": rel_err(proj.J_mu, J_mu_ref[:, :m])}
    for name, ref in refs.items():
        errs[name] = rel_err(getattr(proj, name), ref[:, :m])
    assert max(errs.values()) <= 1e-6, errs
    # A_i is [J_X J_Y J_E J_q J_t v J_mu mu] for this model (flange and tier 1 both on)
    A_ref = np.concatenate(
        [
            refs["J_X"],
            refs["J_Y"],
            refs["J_E"],
            refs["J_q"],
            refs["Jtv"][..., None],
            refs["J_s"][..., None],
        ],
        axis=-1,
    )
    assert rel_err(proj.A, A_ref[:, :m]) <= 1e-6


def _row(i, d):
    out = np.zeros((len(P_W), 3), dtype=np.result_type(d, float))
    out[i] = d
    return out


def _complex_measure(mu, T_B_E, X, Y, scale=1.0):
    """The exact chain written with analytic operations only (complex-step safe)."""
    T_W_G = np.linalg.inv(Y @ T_B_E @ X)
    p = (scale * mu) @ T_W_G[:3, :3].T + T_W_G[:3, 3]
    cam = ta.CAM_W
    u = cam.fx * p[:, 0] / p[:, 2] + cam.cx
    v = cam.fy * p[:, 1] / p[:, 2] + cam.cy
    return np.stack([u, v, p[:, 2] - RADIUS], axis=1)


def complex_step(f, dim, h=1e-30):
    cols = []
    for k in range(dim):
        e = np.zeros(dim, dtype=complex)
        e[k] = 1j * h
        cols.append(f(e).imag / h)
    return np.stack(cols, axis=-1)


def test_m2_a1_jacobians_complex_step(sc, mu):
    """M2-A1 'vs autodiff': complex-step derivatives are exact to rounding."""
    model = tier1_model()
    proj = project_entries(
        mu,
        ta.ledger_cov(mu, 0.025, 0.002),
        sc["T_B_E"],
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        J_b=sc["J_b"],
        q_dot=sc["q_dot"],
        radius=np.full(3, RADIUS),
        with_depth=True,
    )
    T, X, Y, q, qd = sc["T_B_E"], sc["X"], sc["Y"], sc["q"], sc["q_dot"]
    f = _complex_measure
    refs = {
        "J_X": complex_step(lambda d: f(mu, T, X @ ta.expm_twist(d), Y), 6),
        "J_Y": complex_step(lambda d: f(mu, T, X, Y @ ta.expm_twist(d)), 6),
        "J_E": complex_step(lambda d: f(mu, T @ ta.expm_twist(d), X, Y), 6),
        "J_q": complex_step(lambda d: f(mu, ta.fk_complex(q + d), X, Y), 5),
        "Jtv": complex_step(lambda d: f(mu, ta.fk_complex(q - qd * d[0]), X, Y), 1)[..., 0],
        "J_s": complex_step(lambda d: f(mu, T, X, Y, 1.0 + d[0]), 1)[..., 0],
    }
    J_mu_ref = np.stack(
        [complex_step(lambda d, i=i: f(mu + _row(i, d), T, X, Y)[i], 3) for i in range(3)]
    )
    errs = {name: rel_err(getattr(proj, name), ref) for name, ref in refs.items()}
    errs["J_mu"] = rel_err(proj.J_mu, J_mu_ref)
    assert max(errs.values()) <= 1e-9, errs


def _zero_model(base: ErrorModel) -> ErrorModel:
    return ErrorModel(
        Sigma_XY=np.zeros((12, 12)),
        R_det=np.zeros((2, 2)),
        Sigma_EE=None if base.Sigma_EE is None else np.zeros((6, 6)),
        Sigma_q=None if base.Sigma_q is None else np.zeros((5, 5)),
        w_depth_sigma=QuadraticDepthNoise(0.0, 0.0),
        kappa_W=base.kappa_W,
    )


def _only(source: str, base: ErrorModel) -> ErrorModel:
    z = _zero_model(base)
    if source == "X":
        S = np.zeros((12, 12))
        S[:6, :6] = base.Sigma_XY[:6, :6]
        return dataclasses.replace(z, Sigma_XY=S)
    if source == "Y":
        S = np.zeros((12, 12))
        S[6:, 6:] = base.Sigma_XY[6:, 6:]
        return dataclasses.replace(z, Sigma_XY=S)
    if source == "XY":
        return dataclasses.replace(z, Sigma_XY=base.Sigma_XY)
    if source == "fk_E":
        return dataclasses.replace(z, Sigma_EE=base.Sigma_EE)
    if source == "fk_q":
        return dataclasses.replace(z, Sigma_q=base.Sigma_q)
    if source == "latency":
        return dataclasses.replace(z, sigma_delta=base.sigma_delta)
    if source == "depth_scale":
        return dataclasses.replace(z, sigma_s=base.sigma_s)
    if source == "detection":
        return dataclasses.replace(z, R_det=base.R_det)
    if source == "w_depth":
        return dataclasses.replace(z, w_depth_sigma=base.w_depth_sigma, sigma_r=base.sigma_r)
    if source == "ledger":
        return z
    raise ValueError(source)


SOURCES = [
    "ledger",
    "X",
    "Y",
    "XY",
    "fk_E",
    "fk_q",
    "latency",
    "depth_scale",
    "detection",
    "w_depth",
]


@pytest.mark.parametrize("source", SOURCES)
def test_S_term_matches_monte_carlo(sc, mu, source):
    """Each error source alone: the stacked first-order covariance equals Monte Carlo.

    The stacked (all entries) covariance checks that shared errors are common to all
    entries (off-diagonal blocks ``A_i Sigma_c A_j^T``). Ledger and depth-scale errors are
    reduced to keep ``eta = sigma_z / z`` well below 0.1, where first order holds (README M2).
    """
    base = tier1_model()
    model = _only(source, base)
    if source == "depth_scale":
        model = dataclasses.replace(model, sigma_s=0.002)
    Sig = ta.ledger_cov(mu, 0.004, 0.001) if source == "ledger" else np.zeros((3, 3, 3))
    kw = dict(J_b=sc["J_b"], q_dot=sc["q_dot"], radius=np.full(3, RADIUS), with_depth=True)
    proj = project_entries(mu, Sig, sc["T_B_E"], sc["X"], sc["Y"], ta.CAM_W, model, **kw)
    S_st = stacked_covariance(proj)
    n = 100_000
    nu = sample_innovations(
        mu,
        Sig,
        sc["T_B_E"],
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        n=n,
        rng=np.random.default_rng(11),
        fk=ta.fk,
        q=sc["q"],
        **kw,
    )
    C = np.cov(nu.reshape(n, -1).T)
    err = np.linalg.norm(C - S_st) / np.linalg.norm(S_st)
    # sampling error of a covariance estimate is about sqrt(2 / n) = 0.0045 in this norm
    assert err < 0.03, (source, err)


@pytest.mark.parametrize("with_depth,tier1", [(False, False), (True, True)])
def test_full_S_matches_monte_carlo_within_sampling_error(sc, mu, with_depth, tier1):
    """All error sources together (all terms of README M2's S_i, X-Y cross block, s_G).

    Magnitudes are the prior model x 0.05 so that second-order effects are far below the
    sampling error; the whitened sample covariance must equal I within 5 standard errors.
    """
    k = 0.05
    base = tier1_model() if tier1 else prior_error_model(sigma_s=0.01)
    model = dataclasses.replace(
        base,
        Sigma_XY=base.Sigma_XY * k**2,
        Sigma_EE=None if base.Sigma_EE is None else base.Sigma_EE * k**2,
        Sigma_q=None if base.Sigma_q is None else base.Sigma_q * k**2,
        R_det=base.R_det * k**2,
        sigma_delta=base.sigma_delta * k,
        sigma_s=base.sigma_s * k,
        sigma_r=base.sigma_r * k,
        w_depth_sigma=QuadraticDepthNoise(0.5e-3 * k, 20e-3 * k),
    )
    Sig = ta.ledger_cov(mu, 0.025 * k, 0.002 * k)
    kw = dict(J_b=sc["J_b"], q_dot=sc["q_dot"], radius=np.full(3, RADIUS), with_depth=with_depth)
    proj = project_entries(mu, Sig, sc["T_B_E"], sc["X"], sc["Y"], ta.CAM_W, model, **kw)
    n = 200_000
    nu = sample_innovations(
        mu,
        Sig,
        sc["T_B_E"],
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        n=n,
        rng=np.random.default_rng(3),
        fk=ta.fk,
        q=sc["q"],
        **kw,
    )
    nu = nu.reshape(n, -1)
    L = np.linalg.cholesky(stacked_covariance(proj))
    w = np.linalg.solve(L, nu.T).T
    Cw = np.cov(w.T)
    assert np.abs(Cw - np.eye(len(Cw))).max() < 5 * np.sqrt(2 / n)
    # first order has no mean bias; the true second-order bias is tiny at these magnitudes
    assert np.abs(w.mean(axis=0)).max() < 0.05


def test_adjacent_twins_shared_error_cancels(sc):
    """README M2: for adjacent twins A_i ~ A_j, so the shared error nearly cancels.

    Numerical check with the prior error model: twins 1.0-2.0 mean diameters apart (30 mm
    fruit) in random directions, 0.15-0.25 m in front of W. The shared part of
    ``Cov(u_i - u_j)``, ``(A_i - A_j) Sigma_c (A_i - A_j)^T``, is compared with the sum of
    the per-entry shared parts that an independent per-pair treatment (B5's flaw, ADR-037)
    would use. Also checks the README expression for ``Cov(u_i - u_j)`` by Monte Carlo.
    """
    model = prior_error_model()
    rng = np.random.default_rng(5)
    ratios = []
    for _ in range(200):
        d = rng.normal(size=3)
        d /= np.linalg.norm(d)
        rho = rng.uniform(1.0, 2.0)
        c = np.array([rng.uniform(-0.04, 0.04), rng.uniform(-0.03, 0.03), rng.uniform(0.15, 0.25)])
        pts = np.stack([c, c + rho * 0.030 * d])
        mu = ta.fruit_in_W(pts, sc)
        proj = project_entries(
            mu,
            np.zeros((2, 3, 3)),
            sc["T_B_E"],
            sc["X"],
            sc["Y"],
            ta.CAM_W,
            model,
            J_b=sc["J_b"],
            q_dot=sc["q_dot"],
        )
        A, Sc = proj.A, proj.Sigma_c
        dA = A[0] - A[1]
        shared_rel = np.trace(dA @ Sc @ dA.T)
        shared_ind = np.trace(A[0] @ Sc @ A[0].T) + np.trace(A[1] @ Sc @ A[1].T)
        ratios.append(shared_rel / shared_ind)
    ratios = np.array(ratios)
    # computed with this fixture: median about 0.017, maximum about 0.10
    assert np.median(ratios) < 0.03 and ratios.max() < 0.15, (np.median(ratios), ratios.max())

    # Monte Carlo of the twin offset with every source on (ledger, detection included)
    pts = np.array([[0.01, 0.0, 0.18], [0.01 + 0.045, 0.0, 0.18 + 0.01]])
    mu = ta.fruit_in_W(pts, sc)
    Sig = ta.ledger_cov(mu, 0.004, 0.001)
    kw = dict(J_b=sc["J_b"], q_dot=sc["q_dot"])
    proj = project_entries(mu, Sig, sc["T_B_E"], sc["X"], sc["Y"], ta.CAM_W, model, **kw)
    n = 100_000
    nu = sample_innovations(
        mu,
        Sig,
        sc["T_B_E"],
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        n=n,
        rng=np.random.default_rng(9),
        fk=ta.fk,
        q=sc["q"],
        **kw,
    )
    dA = proj.A[0] - proj.A[1]
    cov_rel = proj.S_ledger[0] + proj.S_ledger[1] + 2 * proj.R + dA @ proj.Sigma_c @ dA.T
    C = np.cov((nu[:, 0] - nu[:, 1]).T)
    assert np.linalg.norm(C - cov_rel) / np.linalg.norm(cov_rel) < 0.03
    # an independent per-pair treatment would overstate the offset covariance here
    cov_indep = proj.S[0] + proj.S[1]
    assert np.trace(cov_indep) > 1.5 * np.trace(cov_rel)


def test_trace_contributions_match_readme_terms(sc, mu):
    """The per-term split of tr S equals the README display term by term and sums to tr S."""
    model = tier1_model(with_flange=True)
    Sig = ta.ledger_cov(mu, 0.025, 0.002)
    proj = project_entries(
        mu,
        Sig,
        sc["T_B_E"],
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        J_b=sc["J_b"],
        q_dot=sc["q_dot"],
        radius=np.full(3, RADIUS),
        with_depth=True,
    )
    con = trace_contributions(proj)
    uv = slice(0, 2)

    def tr(M):
        return np.trace(M[..., uv, uv], axis1=-2, axis2=-1)

    JX, JY = proj.J_X, proj.J_Y
    JXY = np.concatenate([JX, JY], axis=-1)
    Sxy = model.Sigma_XY
    np.testing.assert_allclose(
        con["X"] + con["Y"] + con["XY_cross"], tr(JXY @ Sxy @ np.swapaxes(JXY, -1, -2)), rtol=1e-10
    )
    np.testing.assert_allclose(con["X"], tr(JX @ Sxy[:6, :6] @ np.swapaxes(JX, -1, -2)))
    fk = tr(proj.J_q @ model.Sigma_q @ np.swapaxes(proj.J_q, -1, -2)) + tr(
        proj.J_E @ model.Sigma_EE @ np.swapaxes(proj.J_E, -1, -2)
    )
    np.testing.assert_allclose(con["fk"], fk, rtol=1e-10)
    np.testing.assert_allclose(
        con["latency"], model.sigma_delta**2 * (proj.Jtv[:, :2] ** 2).sum(-1), rtol=1e-10
    )
    np.testing.assert_allclose(
        con["depth_scale"], model.sigma_s**2 * (proj.J_s[:, :2] ** 2).sum(-1), rtol=1e-10
    )
    np.testing.assert_allclose(con["ledger"], tr(proj.J_mu @ Sig @ np.swapaxes(proj.J_mu, -1, -2)))
    np.testing.assert_allclose(con["detection"], np.trace(model.R_det))
    np.testing.assert_allclose(sum(con.values()), tr(proj.S), rtol=1e-12)
    shares = trace_shares(proj)
    np.testing.assert_allclose(sum(shares.values()), 1.0, rtol=1e-12)
    dcon = depth_contributions(proj)
    np.testing.assert_allclose(sum(dcon.values()), proj.S[:, 2, 2], rtol=1e-12)
    zs = proj.z_hat_s
    np.testing.assert_allclose(
        dcon["depth_extra"], (model.kappa_W * model.sigma_r) ** 2 + model.w_depth_sigma(zs) ** 2
    )


def test_shared_error_layout_and_tiers(sc, mu):
    """c has 20 values with a tier-0 flange twist and 19 with tier-1 dq (README M2)."""
    kw = dict(J_b=sc["J_b"], q_dot=sc["q_dot"])
    Sig = ta.ledger_cov(mu, 0.025, 0.002)
    t0 = prior_error_model()
    p0 = project_entries(mu, Sig, sc["T_B_E"], sc["X"], sc["Y"], ta.CAM_W, t0, **kw)
    assert p0.A.shape == (3, 2, 20) and p0.Sigma_c.shape == (20, 20) and t0.tier == 0
    np.testing.assert_allclose(p0.A[..., 12:18], p0.J_E)
    t1 = dataclasses.replace(t0, Sigma_EE=None, Sigma_q=np.eye(5) * 1e-6)
    p1 = project_entries(mu, Sig, sc["T_B_E"], sc["X"], sc["Y"], ta.CAM_W, t1, **kw)
    assert p1.A.shape == (3, 2, 19) and t1.tier == 1
    np.testing.assert_allclose(p1.A[..., 12:17], p1.J_q)
    np.testing.assert_allclose(p1.A[..., 17], p1.Jtv)
    np.testing.assert_allclose(p1.A[..., 18], p1.J_s)
    # README: J_t v = -J_E J_b q_dot and J_q = J_E J_b
    np.testing.assert_allclose(p1.Jtv, -(p1.J_q @ sc["q_dot"]), rtol=1e-12)
    # S = ledger + shared + R, and the shared part equals the README sum of terms
    S_terms = (
        p0.S_ledger
        + p0.R
        + np.concatenate([p0.J_X, p0.J_Y], -1)
        @ t0.Sigma_XY
        @ np.swapaxes(np.concatenate([p0.J_X, p0.J_Y], -1), -1, -2)
        + p0.J_E @ t0.Sigma_EE @ np.swapaxes(p0.J_E, -1, -2)
        + t0.sigma_delta**2 * p0.Jtv[..., :, None] * p0.Jtv[..., None, :]
    )
    np.testing.assert_allclose(p0.S, S_terms, rtol=1e-10)


def test_batched_frames_equal_per_frame(sc):
    """Frames x entries batching gives the same result as one frame at a time."""
    rng = np.random.default_rng(2)
    F, N = 6, 4
    q = ta.Q0 + rng.normal(scale=0.05, size=(F, 5))
    qd = rng.normal(scale=0.3, size=(F, 5))
    T = ta.fk(q)
    J_b = ta.body_jacobian(q)
    pts = np.column_stack(
        [rng.uniform(-0.05, 0.05, N), rng.uniform(-0.03, 0.03, N), rng.uniform(0.15, 0.3, N)]
    )
    mu = ta.fruit_in_W(pts, sc)
    mu_F = mu[None] + rng.normal(scale=0.003, size=(F, N, 3))
    Sig = ta.ledger_cov(mu, 0.02, 0.002)
    model = tier1_model()
    r = rng.uniform(0.012, 0.018, size=(F, N))
    batched = project_entries(
        mu_F,
        Sig,
        T,
        sc["X"],
        sc["Y"],
        ta.CAM_W,
        model,
        J_b=J_b,
        q_dot=qd,
        radius=r,
        with_depth=True,
    )
    for f in range(F):
        one = project_entries(
            mu_F[f],
            Sig,
            T[f],
            sc["X"],
            sc["Y"],
            ta.CAM_W,
            model,
            J_b=J_b[f],
            q_dot=qd[f],
            radius=r[f],
            with_depth=True,
        )
        for name in ("u_hat", "z_hat_s", "A", "S", "J_q", "Jtv"):
            np.testing.assert_allclose(
                getattr(batched, name)[f], getattr(one, name), rtol=1e-12, atol=1e-12
            )


def test_prior_error_model_values():
    """The prior error model reproduces the est. values listed for G0 (README sections 5, 9)."""
    m = prior_error_model()
    np.testing.assert_allclose(np.sqrt(np.diag(m.Sigma_XY)[:3]), 1.0e-3)
    np.testing.assert_allclose(np.sqrt(np.diag(m.Sigma_XY)[3:6]), np.deg2rad(0.15))
    np.testing.assert_allclose(np.sqrt(np.diag(m.Sigma_XY)[6:9]), 1.5e-3)
    np.testing.assert_allclose(np.sqrt(np.diag(m.Sigma_XY)[9:]), np.deg2rad(0.10))
    assert not np.any(m.Sigma_XY[:6, 6:])
    np.testing.assert_allclose(m.Sigma_EE, diag_pose_cov(2.0e-3, np.deg2rad(0.3)))
    assert m.sigma_delta == pytest.approx(np.sqrt(1.0e-3**2 + 2.0e-3**2))
    assert m.sigma_s == 0.0 and m.n_c == 20
    np.testing.assert_allclose(m.R_det, 4.0 * np.eye(2))
    assert m.w_depth_sigma(0.15) == pytest.approx(0.95e-3)  # about 1 mm at 0.15 m (est.)
    g = QuadraticDepthNoise(2.2e-3, 10.0e-3)  # README section 9 G depth model
    np.testing.assert_allclose(g([0.6, 1.0, 1.5]), [5.8e-3, 12.2e-3, 24.7e-3], atol=1e-6)
    D = g.distance_for_sigma(np.array([20e-3, 25e-3, 30e-3]))
    np.testing.assert_allclose(g(D), [20e-3, 25e-3, 30e-3])
    np.testing.assert_allclose(D, np.sqrt((np.array([20, 25, 30]) - 2.2) / 10.0))
    assert prior_error_model(scale=1.25).sigma_delta == pytest.approx(1.25 * m.sigma_delta)
