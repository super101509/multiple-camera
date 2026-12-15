"""Tests of the G0 episode generator (README section 9).

Pre-registration rule (README section 9): realistic-noise episodes are generated only at
rho >= 3.0; rho < 3 appears only with every robot and G error zero (zero-noise sanity case)
or in the huge-axial sanity configuration. No association or wrong-twin rate is computed.
"""

from __future__ import annotations

import numpy as np
import pytest
from scipy import stats

from dpt.core.se3 import exp_se3, transform_points
from dpt.platform.so101 import default_so101
from dpt.prior.montecarlo import perturbed_chain
from sim.g0 import config as g0config
from sim.g0.config import VARIANTS, Cell, ErrorConfig, PreregistrationError, SimConfig
from sim.g0.episode import (
    draw_chain_errors,
    draw_vectors,
    generate_chunk,
    generate_episodes,
    measure_ledger,
    psd_factor,
)
from sim.g0.world import TARGET, angle_between, generate_worlds


@pytest.fixture(scope="module")
def robot():
    return default_so101()


@pytest.fixture(scope="module")
def zero_batch(robot):
    return generate_episodes(Cell(1.0, 0.025, 0.10), 40, SimConfig.zero_noise(), robot=robot)


@pytest.fixture(scope="module")
def noisy_batch(robot):
    return generate_episodes(Cell(3.0, 0.025, 0.10), 40, SimConfig(), robot=robot)


# ------------------------------------------------------------------------- zero noise


def test_zero_noise_chain_and_ledger_are_exact(zero_batch):
    b = zero_batch
    fr = b.frames
    assert np.abs(fr.T_G_W_hat - fr.T_G_W_true).max() < 1e-12
    assert np.abs(b.c_true()).max() == 0.0
    assert np.abs(b.ledger.mu_G[:, TARGET] - b.ledger.centre_G_true[:, TARGET]).max() < 1e-12
    proj, valid = b.projection()
    assert valid[:, TARGET].all()
    assert np.abs(proj.u_hat[:, TARGET] - fr.vis.centre_projected[:, TARGET]).max() < 1e-8


def test_zero_noise_detections_sit_on_visible_centres(zero_batch):
    b = zero_batch
    d, vis = b.detections, b.frames.vis
    rows, cols = np.nonzero(d.valid)
    fruit = d.fruit[rows, cols]
    assert (fruit >= 0).all()  # no clutter by default
    assert np.array_equal(d.u[rows, cols], d.u_true[rows, cols])
    assert np.array_equal(d.u[rows, cols], vis.centre_visible[rows, fruit])
    has_z = np.isfinite(d.z[rows, cols])
    assert np.array_equal(d.z[rows, cols][has_z], vis.z_surface[rows, fruit][has_z])
    # one detection per fruit and frame; certain above nu = 0.5, impossible below 0.1
    for r in np.unique(rows)[:200]:
        f = d.fruit[r][d.valid[r]]
        assert len(f) == len(np.unique(f))
    nu = vis.nu
    detected = np.zeros(nu.shape, dtype=bool)
    detected[rows, fruit] = True
    assert detected[nu >= 0.5].all()
    assert not detected[nu <= 0.1].any()


def test_zero_noise_approach_geometry(zero_batch):
    b = zero_batch
    fr, ap, w = b.frames, b.approach, b.world
    act = b.frame_start + b.events.act_frame
    c_W = fr.T_B_W_true[act, :3, 3]
    assert np.allclose(np.linalg.norm(ap.aim_B - c_W, axis=1), 0.15, atol=1.5e-3)
    axis = fr.T_B_W_true[act, :3, 2]
    assert np.rad2deg(angle_between(axis, ap.aim_B - c_W)).max() < 0.6
    assert np.allclose(angle_between(ap.view_dir_B, w.g_axis_B), w.approach_angle, atol=1e-9)
    assert np.allclose(ap.aim_B, w.target_B)  # zero noise: the G estimate is the target
    start = b.frame_start
    assert (fr.vis.nu[start, TARGET] > 0.0).all()  # target in view at the pre-pose


# ------------------------------------------------------------------------------ noise


def test_true_chain_and_shared_error_vector(noisy_batch, robot):
    b = noisy_batch
    fr, ch = b.frames, b.chain
    ep = fr.episode
    T_true = ch.Y_true[ep] @ robot.fk(fr.q_true) @ exp_se3(ch.xi_E)[ep] @ ch.X_true[ep]
    assert np.abs(T_true - fr.T_G_W_true).max() < 1e-12
    T_hat = ch.Y_hat[ep] @ robot.fk(fr.q_hat) @ ch.X_hat[ep]
    assert np.abs(T_hat - fr.T_G_W_hat).max() < 1e-12
    assert np.abs(fr.T_G_W_hat - fr.T_G_W_true)[:, :3, 3].max() > 1e-4
    model = b.error_model()
    T_BE, X, Y, scale = perturbed_chain(
        b.c_true(),
        model,
        fr.T_B_E_hat,
        ch.X_hat[ep],
        ch.Y_hat[ep],
        J_b=fr.J_b_hat,
        q_dot=fr.qdot_hat,
        fk=robot.fk,
        q=fr.q_hat,
    )
    err = np.linalg.norm((Y @ T_BE @ X)[:, :3, 3] - fr.T_G_W_true[:, :3, 3], axis=1)
    assert np.median(err) < 1e-6  # latency enters to first order in perturbed_chain
    assert err.max() < 1e-3
    assert np.allclose(scale, 1.0)


def test_ledger_noise_statistics(robot):
    cfg = SimConfig()
    cell = Cell(3.0, 0.025, 0.10)
    cams = (cfg.cam_W.camera(), cfg.cam_G.camera())
    w = generate_worlds(200, cell, cfg, np.random.default_rng(1), robot, *cams)
    rng = np.random.default_rng(2)
    z_std, u_std, d2 = [], [], []
    for _ in range(15):
        ch = draw_chain_errors(w, cfg, rng, robot.X)
        led = measure_ledger(w, ch, cfg, rng, cams[1])
        assert np.allclose(led.sigma_axial[:, TARGET], 0.025)  # the cell's sigma_z^G at D
        z_std.append(led.noise[:, TARGET, 2] / led.sigma_axial[:, TARGET])
        u_std.append(led.noise[:, TARGET, :2].ravel() / 2.0)
        e = led.mu_G[:, TARGET] - led.centre_G_true[:, TARGET]
        d2.append(np.einsum("ni,nij,nj->n", e, np.linalg.inv(led.Sigma_G[:, TARGET]), e))
        assert led.in_ledger[:, TARGET].all()
    assert np.std(np.concatenate(z_std)) == pytest.approx(1.0, abs=0.04)
    assert np.std(np.concatenate(u_std)) == pytest.approx(1.0, abs=0.04)
    assert np.mean(np.concatenate(d2)) == pytest.approx(3.0, abs=0.15)  # chi2_3 under Sigma_G


def test_robot_error_draws_match_covariance(robot):
    cfg = SimConfig()
    cell = Cell(3.0, 0.025, 0.10)
    cams = (cfg.cam_W.camera(), cfg.cam_G.camera())
    w = generate_worlds(20, cell, cfg, np.random.default_rng(4), robot, *cams)
    ch = draw_chain_errors(w, cfg, np.random.default_rng(5), robot.X)
    assert np.allclose(ch.Y_hat @ exp_se3(ch.xi_Y), ch.Y_true)
    assert np.allclose(ch.X_hat @ exp_se3(ch.xi_X), ch.X_true)
    L = psd_factor(cfg.errors.Sigma_XY())
    x = draw_vectors(L, 100000, np.random.default_rng(6), cfg.errors)
    assert np.allclose(np.cov(x.T), cfg.errors.Sigma_XY(), atol=0.03 * L.max() ** 2)


def test_student_t_draws_keep_the_covariance():
    err = ErrorConfig(distribution="student_t")
    sig = np.array([1.0, 2.0])
    x = draw_vectors(np.diag(sig), 40000, np.random.default_rng(8), err)
    nu = err.t_dof
    for i in range(2):  # marginal: t_nu with scale sigma sqrt((nu - 2) / nu)
        dist = stats.t(df=nu, scale=sig[i] * np.sqrt((nu - 2.0) / nu))
        assert stats.kstest(x[:, i], dist.cdf).pvalue > 0.001
    assert np.std(x, axis=0) == pytest.approx(sig, rel=0.1)
    assert stats.kurtosis(x[:, 0]) > 1.0  # heavier tails than the Gaussian


# ------------------------------------------------------------------------- frames, events


def test_frame_timing_and_events(noisy_batch):
    b = noisy_batch
    fr, ev, ap = b.frames, b.events, b.approach
    cfg = b.config.episode
    assert (np.diff(b.frame_start) == b.n_frames[:-1]).all()
    for e in range(b.n_episodes):
        sl = b.frame_slice(e)
        t = fr.t[sl]
        assert 0.0 <= t[0] < 1.0 / 30.0
        assert np.allclose(np.diff(t), 1.0 / 30.0)
        k_act = ev.act_frame[e]
        assert fr.is_act[sl].sum() == 1 and fr.is_act[sl][k_act]
        assert t[k_act] >= ap.duration[e] - 1e-12
        assert k_act == 0 or t[k_act - 1] < ap.duration[e]
        ok = (fr.vis.nu[sl, TARGET] >= cfg.t0_nu) & (fr.vis.area_visible[sl, TARGET] >= 1024.0)
        assert ev.t0_frame[e] == (np.argmax(ok) if ok.any() else -1)
    has = ev.t0_frame >= 0
    rows = b.frame_start[has] + ev.t0_frame[has]
    d = np.linalg.norm(fr.T_B_W_true[rows, :3, 3] - b.world.target_B[has], axis=1)
    assert np.allclose(ev.handoff_distance[has], d)
    assert np.allclose(ev.approach_angle, b.world.approach_angle)
    assert (ev.min_clearance > 0.02).all()


def test_method_inputs_and_take(noisy_batch, robot):
    b = noisy_batch
    ent = b.entry_batch()
    det = b.detection_batch()
    F, N = b.n_frames_total, b.n_slots
    assert ent.u_hat.shape == (F, N, 2) and ent.z_hat_s is not None
    assert det.u.shape[0] == F and det.z is not None
    assert ent.A is not None and ent.A.shape[-1] == b.error_model().n_c
    rgb = generate_episodes(Cell(3.0, 0.025, 0.10, "rgb"), 3, SimConfig(), robot=robot)
    assert rgb.detection_batch().z is None and rgb.entry_batch().z_hat_s is None
    sub = b.take([3, 1])
    assert sub.n_episodes == 2
    assert np.array_equal(
        sub.frames.t, np.concatenate([b.frames.t[b.frame_slice(3)], b.frames.t[b.frame_slice(1)]])
    )
    assert np.array_equal(sub.frames.episode, np.repeat([0, 1], sub.n_frames))
    assert np.array_equal(sub.world.centre_B, b.world.centre_B[[3, 1]], equal_nan=True)
    k = sub.frame_slice(1)
    assert np.array_equal(sub.detections.fruit[k], b.detections.fruit[b.frame_slice(1)])


def test_ledger_entries_and_target(noisy_batch):
    b = noisy_batch
    led, w = b.ledger, b.world
    assert led.in_ledger[:, TARGET].all()
    assert not (led.in_ledger & ~w.fruit_valid).any()
    p_B = transform_points(np.linalg.inv(b.chain.Y_hat), led.mu_G[:, TARGET])
    assert np.allclose(p_B, b.approach.aim_B)  # the approach aims at the G estimate


# ------------------------------------------------------------- determinism, prereg guard


def test_determinism_under_fixed_seed(robot):
    cell = Cell(3.0, 0.030, 0.20)
    a = generate_chunk(cell, SimConfig(), "test", 1, 1012, robot=robot)  # chunk 1: 12 episodes
    b = generate_episodes(cell, 12, SimConfig(), robot=robot, purpose="test", chunk=1)
    c = generate_episodes(cell, 12, SimConfig(), robot=robot, purpose="test", chunk=2)
    assert a.n_episodes == 12 and a.chunk == 1
    assert np.array_equal(a.frames.T_G_W_true, b.frames.T_G_W_true)
    assert np.array_equal(a.detections.u, b.detections.u, equal_nan=True)
    assert np.array_equal(a.ledger.mu_G, b.ledger.mu_G, equal_nan=True)
    assert np.array_equal(a.chain.xi_E, b.chain.xi_E)
    assert not np.array_equal(b.world.centre_B[:, 0], c.world.centre_B[:, 0])


def test_prereg_guard(monkeypatch, robot):
    cell = Cell(1.5, 0.025, 0.10)
    with pytest.raises(PreregistrationError):
        generate_episodes(cell, 2, SimConfig(), robot=robot)
    for variant in VARIANTS.values():
        with pytest.raises(PreregistrationError):
            g0config.check_prereg(cell, variant.apply())
    monkeypatch.setattr(g0config, "prereg_tag_exists", lambda repo=None: False)
    with pytest.raises(PreregistrationError):
        g0config.check_prereg(cell, SimConfig(), unlock=True)
    monkeypatch.setattr(g0config, "prereg_tag_exists", lambda repo=None: True)
    g0config.check_prereg(cell, SimConfig(), unlock=True)  # allowed only after the tag
    g0config.check_prereg(cell, SimConfig.zero_noise())
    g0config.check_prereg(cell, SimConfig.huge_axial())
    g0config.check_prereg(Cell(3.0, 0.025, 0.1), SimConfig())


def test_huge_axial_sanity_configuration(robot):
    cfg = SimConfig.huge_axial(0.2)
    b = generate_episodes(Cell(1.5, 0.025, 0.10), 8, cfg, robot=robot)
    assert np.allclose(b.ledger.sigma_axial[b.world.fruit_valid], 0.2)
    assert b.ledger.in_ledger.all() and b.n_slots == 2
    assert np.allclose(b.approach.aim_B, b.world.target_B)
    assert np.abs(b.frames.T_G_W_hat - b.frames.T_G_W_true).max() < 1e-12


def test_variant_configs_generate(robot):
    for name in ("student_t4", "angle_0-90deg", "errors_x1.25"):
        cfg = VARIANTS[name].apply()
        b = generate_episodes(Cell(3.0, 0.025, 0.20), 4, cfg, robot=robot)
        assert b.n_episodes == 4
    assert np.rad2deg(b.world.approach_angle).max() <= 80.0 + 1e-9


def test_error_variants_scale_robot_errors_only(robot):
    """README section 9 "errors x0.75 and x1.25": the measured FK, hand-eye and latency
    errors; the G depth std stays the cell's sigma_z^G (its own grid axis and variant)."""
    base = SimConfig()
    for name, k in (("errors_x0.75", 0.75), ("errors_x1.25", 1.25)):
        e = VARIANTS[name].apply(base).errors
        assert (e.scale, e.g_scale) == (k, 1.0)
        assert np.allclose(e.Sigma_XY(), k**2 * base.errors.Sigma_XY())
        assert np.allclose(e.Sigma_EE(), k**2 * base.errors.Sigma_EE())
        assert (e.offset_std, e.jitter_std) == pytest.approx((k * 1e-3, k * 2e-3))
        assert (e.g_lateral_std_px, e.radius_std) == (2.0, 1.5e-3)
        cell = Cell(3.0, 0.025, 0.10)
        D = cell.g_distance(e)
        assert e.g_axial_std(np.array([D]))[0] == pytest.approx(0.025)
        m = e.error_model()
        assert np.allclose(m.Sigma_XY, e.Sigma_XY()) and m.sigma_r == pytest.approx(1.5e-3)
    b = generate_episodes(
        Cell(3.0, 0.025, 0.20), 6, VARIANTS["errors_x1.25"].apply(base), robot=robot
    )
    assert np.allclose(b.ledger.sigma_axial[:, TARGET], 0.025)
