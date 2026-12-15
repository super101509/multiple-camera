"""Tests of the G0 simulator world (README section 9): fruit, G placement and visibility.

Only geometry is generated here (no errors, no association); cells with rho < 3 are used for
scene geometry alone, which README section 9's pre-registration rule allows (no simulator
run on the realistic region with noise, no wrong-twin rate).
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest
from scipy import stats

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import inv_se3, transform_points
from dpt.platform.so101 import default_so101
from sim.g0.config import Cell, SimConfig, WorldConfig
from sim.g0.world import (
    TARGET,
    TWIN,
    _ray_hits,
    angle_between,
    cone_directions,
    ellipsoid_contact,
    ellipsoid_semi_axes,
    feasible_pitch,
    fruit_in_camera,
    g_axis_from_view,
    generate_worlds,
    lowest_point_z,
    occluder_mask,
    random_rotations,
    separating_planes,
    shape_matrices,
    visibility,
    vogel_disk,
)

CAM_W = PinholeCamera.from_fov(848, 480, 87.0, 58.0)


@pytest.fixture(scope="module")
def robot():
    return default_so101()


@pytest.fixture(scope="module")
def worlds(robot):
    cfg = SimConfig.zero_noise()
    cell = Cell(1.0, 0.025, 0.10)
    rng = np.random.default_rng(7)
    return (
        cell,
        cfg,
        generate_worlds(400, cell, cfg, rng, robot, cfg.cam_W.camera(), cfg.cam_G.camera()),
    )


# ------------------------------------------------------------------------------- helpers


def test_vogel_disk_is_centred_and_inside_unit_disk():
    s = vogel_disk(512)
    assert np.abs(s.mean(axis=0)).max() < 1e-12
    assert np.linalg.norm(s, axis=1).max() < 1.002
    # area-uniform: half of the points inside radius 1/sqrt(2)
    assert abs((np.linalg.norm(s, axis=1) < 2**-0.5).mean() - 0.5) < 0.01


def test_random_rotations_are_proper_and_haar_mean_zero():
    R = random_rotations(20000, np.random.default_rng(0))
    assert np.allclose(R @ np.swapaxes(R, 1, 2), np.eye(3), atol=1e-12)
    assert np.allclose(np.linalg.det(R), 1.0)
    assert np.abs(R.mean(axis=0)).max() < 0.02


def test_semi_axes_keep_mean_diameter_and_elongation():
    d, e = np.array([0.025, 0.03, 0.035]), np.array([1.0, 1.1, 1.2])
    s = ellipsoid_semi_axes(d, e)
    assert np.allclose(2.0 * s.sum(axis=1) / 3.0, d)
    assert np.allclose(s[:, 2] / s[:, 0], e)
    assert np.allclose(s[:, 0], s[:, 1])


def test_contact_value_for_spheres_and_overlap():
    r1, r2 = 0.015, 0.012
    for dist in (0.02, 0.027, 0.05):
        C1, C2 = np.eye(3) * r1**2, np.eye(3) * r2**2
        F = ellipsoid_contact(np.zeros(3), C1, np.array([dist, 0.0, 0.0]), C2)
        assert F == pytest.approx((dist / (r1 + r2)) ** 2, rel=1e-6)


def test_separating_planes_separate_random_disjoint_ellipsoids():
    rng = np.random.default_rng(3)
    n = 200
    semi = ellipsoid_semi_axes(rng.uniform(0.025, 0.035, (n, 2)), rng.uniform(1.0, 1.2, (n, 2)))
    R = random_rotations(2 * n, rng).reshape(n, 2, 3, 3)
    centre = np.zeros((n, 2, 3))
    centre[:, 1] = rng.normal(size=(n, 3))
    centre[:, 1] *= (rng.uniform(0.5, 1.4, n) * 0.03 / np.linalg.norm(centre[:, 1], axis=1))[
        :, None
    ]
    _, C = shape_matrices(R, semi)
    F = ellipsoid_contact(centre[:, 0], C[:, 0], centre[:, 1], C[:, 1])
    disjoint = F > 1.0
    assert disjoint.sum() > 50 and (~disjoint).sum() > 10
    normal, offset = separating_planes(centre, R, semi, np.ones((n, 2), dtype=bool))
    # surface points of both ellipsoids lie on their own side of the plane
    u = rng.normal(size=(400, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    for i, j in ((0, 1), (1, 0)):
        pts_i = centre[:, i, None] + np.einsum("nab,nb,kb->nka", R[:, i], semi[:, i], u)
        pts_j = centre[:, j, None] + np.einsum("nab,nb,kb->nka", R[:, j], semi[:, j], u)
        h_i = np.einsum("nka,na->nk", pts_i, normal[:, i, j]) - offset[:, i, j, None]
        h_j = np.einsum("nka,na->nk", pts_j, normal[:, i, j]) - offset[:, i, j, None]
        assert (h_i[disjoint] <= 1e-9).all()
        assert (h_j[disjoint] >= -1e-9).all()
    # overlapping pairs: some surface point of one lies inside the other
    Q, _ = shape_matrices(R, semi)
    pts0 = centre[:, 0, None] + np.einsum("nab,nb,kb->nka", R[:, 0], semi[:, 0], 0.999 * u)
    d = pts0 - centre[:, 1, None]
    inside = np.einsum("nka,nab,nkb->nk", d, Q[:, 1], d) < 1.0
    assert inside[~disjoint & (F < 0.9)].any(axis=1).all()


# ---------------------------------------------------------------------------- visibility


def test_sphere_on_axis_matches_closed_form():
    r, z = 0.015, 0.2
    vis = visibility(CAM_W, np.array([[[0.0, 0.0, z]]]), np.eye(3)[None, None] / r**2)
    area = np.pi * CAM_W.fx * CAM_W.fy * r**2 / (z**2 - r**2)
    assert vis.nu[0, 0] == 1.0
    assert vis.area_amodal[0, 0] == pytest.approx(area, rel=1e-12)
    assert np.allclose(vis.centre_visible[0, 0], [CAM_W.cx, CAM_W.cy], atol=1e-9)
    assert vis.z_surface[0, 0] == pytest.approx(z - r, abs=1e-12)


def test_image_border_clips_half_a_sphere():
    # principal point on the left border: an on-axis sphere projects to a circle centred on it
    cam = PinholeCamera(CAM_W.fx, CAM_W.fy, 0.0, CAM_W.cy, CAM_W.width, CAM_W.height)
    r, z = 0.015, 0.2
    vis = visibility(cam, np.array([[[0.0, 0.0, z]]]), np.eye(3)[None, None] / r**2)
    assert vis.nu[0, 0] == pytest.approx(0.5, abs=0.005)
    r_px = np.sqrt(vis.area_amodal[0, 0] / np.pi)
    shift = vis.centre_visible[0, 0, 0] - vis.centre_amodal[0, 0, 0]
    assert shift == pytest.approx(4.0 * r_px / (3.0 * np.pi), rel=0.02)  # half-disk centroid
    assert vis.box[0, 0, 0] >= 0.0


def _raster(cam, centre, Q, step=0.5):
    """Brute-force visible area and centroid by casting one ray per (sub)pixel."""
    us = np.arange(0.5 * step, cam.width, step)
    vs = np.arange(0.5 * step, cam.height, step)
    U, V = np.meshgrid(us, vs)
    x = np.stack([(U - cam.cx) / cam.fx, (V - cam.cy) / cam.fy], -1)
    w = (Q @ centre[..., None])[..., 0]
    g = np.einsum("ni,ni->n", centre, w) - 1.0
    T = np.full((len(centre),) + U.shape, np.inf)
    for i in range(len(centre)):
        t, d = _ray_hits(x, Q[i], w[i], g[i])
        T[i] = np.where(d >= 0.0, t, np.inf)
    front = np.argmin(T, axis=0)
    out = []
    for i in range(len(centre)):
        m = np.isfinite(T[i]) & (front == i)
        out.append((m.sum() * step**2, U[m].mean() if m.any() else np.nan, V[m].mean()))
    return out


def test_visibility_matches_brute_force_raster():
    rng = np.random.default_rng(11)
    errs = []
    for _ in range(12):
        n = 3
        semi = ellipsoid_semi_axes(rng.uniform(0.025, 0.035), rng.uniform(1.0, 1.2, n))
        Q, _ = shape_matrices(random_rotations(n, rng), semi)
        base = np.array([rng.uniform(-0.1, 0.1), rng.uniform(-0.06, 0.06), rng.uniform(0.13, 0.25)])
        c = base + rng.normal(0.0, 0.02, (n, 3))
        vis = visibility(CAM_W, c[None], Q[None], n_samples=512)
        for i, (a, u, v) in enumerate(_raster(CAM_W, c, Q)):
            amod = vis.area_amodal[0, i]
            assert abs(vis.area_visible[0, i] - a) / amod < 0.012
            if a > 0.1 * amod:
                rad = np.sqrt(amod / np.pi)
                errs.append(
                    np.hypot(vis.centre_visible[0, i, 0] - u, vis.centre_visible[0, i, 1] - v) / rad
                )
    errs = np.array(errs)
    assert len(errs) > 20
    assert np.sqrt(np.mean(errs**2)) < 0.006  # visible centre within about 0.3 px rms
    assert errs.max() < 0.03


def test_occluder_mask_does_not_change_visibility(worlds, robot):
    _, cfg, w = worlds
    T_G_B = w.T_G_B
    Q_B, _ = w.shapes()
    cG, QG = fruit_in_camera(T_G_B, np.nan_to_num(w.centre_B), Q_B)
    cam_G = cfg.cam_G.camera()
    mask = occluder_mask(w.sep_normal, w.sep_offset, inv_se3(T_G_B)[:, :3, 3])
    a = visibility(cam_G, cG, QG, w.fruit_valid, n_samples=256)
    b = visibility(cam_G, cG, QG, w.fruit_valid, occluders=mask, n_samples=256)
    assert np.array_equal(a.nu, b.nu)
    assert np.allclose(a.centre_visible, b.centre_visible, equal_nan=True)
    assert np.allclose(b.nu, w.nu_G)


# --------------------------------------------------------------------------------- world


def test_world_constraints(worlds):
    cell, cfg, w = worlds
    wc = cfg.world
    valid = w.fruit_valid
    # twin at rho * d_bar (README section 9)
    d = np.linalg.norm(w.centre_B[:, TWIN] - w.centre_B[:, TARGET], axis=1)
    assert np.allclose(d, cell.rho * w.d_bar, rtol=1e-12)
    # target visible at least 50 % in G
    assert (w.nu_G[:, TARGET] >= wc.min_target_vis_G).all()
    # extra fruit at >= 1 d_bar from every other fruit; no two fruit intersect
    Q, C = w.shapes()
    for i in range(w.n_slots):
        for j in range(i + 1, w.n_slots):
            both = valid[:, i] & valid[:, j]
            dij = np.linalg.norm(w.centre_B[both, i] - w.centre_B[both, j], axis=1)
            assert (dij >= wc.extra_min_rho * w.d_bar[both] - 1e-12).all()
            F = ellipsoid_contact(w.centre_B[both, i], C[both, i], w.centre_B[both, j], C[both, j])
            assert (F >= 1.0 - 1e-6).all()
    assert set(np.unique(w.n_extra + w.n_extra_dropped)) <= {0, 1, 2, 3}
    assert (valid.sum(axis=1) == 2 + w.n_extra).all()
    # plant position (README section 5) and d_bar range
    t = w.target_B
    assert ((t[:, 0] >= 0.25) & (t[:, 0] <= 0.30)).all()
    assert ((w.d_bar >= 0.025) & (w.d_bar <= 0.035)).all()


def test_lowest_point_of_an_ellipsoid():
    rng = np.random.default_rng(11)
    R = random_rotations(50, rng)
    semi = rng.uniform(0.01, 0.02, (50, 3))
    c = rng.normal(size=(50, 3))
    low = lowest_point_z(c, R, semi)
    # surface points c + R (s * u) for unit u; z = c_z + sum_k R[2, k] s_k u_k
    a = R[:, 2, :] * semi
    u = rng.normal(size=(4000, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    z = c[:, 2:3] + a @ u.T
    assert (z.min(axis=1) >= low - 1e-12).all()
    u_star = -a / np.linalg.norm(a, axis=1, keepdims=True)  # the minimiser
    assert np.allclose(c[:, 2] + np.sum(a * u_star, axis=1), low, atol=1e-15)


def test_extra_fruit_stay_above_the_table(robot):
    # rho = 3 (outside R, geometry only): the extra-fruit shell reaches below the table
    cell = Cell(3.0, 0.025, 0.10)
    cfg = SimConfig.zero_noise()
    off = dataclasses.replace(cfg, world=dataclasses.replace(cfg.world, table_z=None))
    cams = (cfg.cam_W.camera(), cfg.cam_G.camera())
    lows = []
    for c in (cfg, off):
        w = generate_worlds(300, cell, c, np.random.default_rng(3), robot, *cams)
        low = lowest_point_z(w.centre_B, w.R_B_F, w.semi_axes)
        lows.append(low[:, 2:][w.fruit_valid[:, 2:]])
        assert w.n_extra_dropped.sum() == 0
    assert cfg.world.table_z == pytest.approx(-0.0024)
    assert (lows[0] >= cfg.world.table_z).all()
    assert (lows[1] < cfg.world.table_z).any()  # without the check some would be below


def test_g_placement(worlds):
    cell, _, w = worlds
    D = cell.g_distance()
    assert D == pytest.approx(np.sqrt((0.025 - 0.0022) / 0.010))
    p_G = transform_points(w.T_G_B, w.target_B)
    assert np.allclose(p_G[:, :2], 0.0, atol=1e-12)  # target on the optical axis
    assert np.allclose(p_G[:, 2], D)  # at the distance whose axial std is sigma_z^G
    R_B_G = inv_se3(w.T_G_B)[:, :3, :3]
    assert np.allclose(R_B_G[:, 2, 0], 0.0, atol=1e-12)  # image x horizontal (no roll)
    assert np.allclose(R_B_G[:, :, 2], w.g_axis_B)
    pitch = np.rad2deg(np.arcsin(-w.g_axis_B[:, 2]))
    assert ((pitch >= 20.0 - 1e-9) & (pitch <= 35.0 + 1e-9)).all()
    ang = angle_between(w.view_dir_B, w.g_axis_B)
    assert np.allclose(ang, w.approach_angle, atol=1e-9)


def test_approach_angle_is_uniform_40_80(worlds):
    _, _, w = worlds
    deg = np.rad2deg(w.approach_angle)
    assert stats.kstest(deg, stats.uniform(40.0, 40.0).cdf).pvalue > 0.01


def test_feasible_pitch_and_g_axis_construction():
    rng = np.random.default_rng(5)
    e = np.deg2rad(rng.uniform(0.0, 75.0, 2000))
    th = np.deg2rad(rng.uniform(0.0, 90.0, 2000))
    lo, hi = feasible_pitch(e, th, (np.deg2rad(20.0), np.deg2rad(35.0)))
    ok = lo <= hi
    p = rng.uniform(lo[ok], hi[ok])
    v = np.stack([np.cos(e[ok]), np.zeros(ok.sum()), -np.sin(e[ok])], axis=-1)
    g, _ = g_axis_from_view(v, th[ok], p, np.where(rng.random(ok.sum()) < 0.5, -1, 1))
    assert np.allclose(angle_between(v, g), th[ok], atol=1e-7)
    assert np.allclose(np.arcsin(-g[:, 2]), p, atol=1e-12)
    cone = cone_directions(g, th[ok], rng.uniform(0, 2 * np.pi, ok.sum()))
    assert np.allclose(angle_between(cone, g), th[ok], atol=1e-9)


def test_twin_behind_on_g_ray_option(robot):
    cfg = SimConfig.huge_axial()
    assert cfg.world == WorldConfig(twin_direction="behind_on_g_ray", n_extra=(0, 0))
    w = generate_worlds(
        30,
        Cell(1.5, 0.025, 0.1),
        cfg,
        np.random.default_rng(2),
        robot,
        cfg.cam_W.camera(),
        cfg.cam_G.camera(),
    )
    assert np.allclose(w.twin_dir_B, w.g_axis_B)
    p_G = transform_points(w.T_G_B[:, None], w.centre_B)
    assert np.allclose(p_G[:, TWIN, :2], 0.0, atol=1e-12)
    assert (p_G[:, TWIN, 2] > p_G[:, TARGET, 2]).all()
    assert (w.nu_G[:, TARGET] == 1.0).all()


def test_world_generation_is_deterministic(robot):
    cfg = SimConfig.zero_noise()
    cell = Cell(2.0, 0.020, 0.05)
    args = (cell, cfg)
    cams = (cfg.cam_W.camera(), cfg.cam_G.camera())
    a = generate_worlds(20, *args, np.random.default_rng(9), robot, *cams)
    b = generate_worlds(20, *args, np.random.default_rng(9), robot, *cams)
    assert np.array_equal(a.centre_B, b.centre_B, equal_nan=True)
    assert np.array_equal(a.T_G_B, b.T_G_B)
    assert np.array_equal(a.nu_G, b.nu_G)
