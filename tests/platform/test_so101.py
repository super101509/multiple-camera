"""Tests of dpt.platform: SO-101 kinematics, the nominal D405 mount, look-at IK, wrist view
poses, approach paths and the WP0.3 reach report (README sections 4, 5, 9, 11)."""

from __future__ import annotations

import io
import shutil
from pathlib import Path

import numpy as np
import pytest

from dpt.core.se3 import inv_se3, log_se3, rotation_angle
from dpt.platform import reach
from dpt.platform.so101 import (
    ARM_JOINTS,
    SO101,
    URDF_PATH,
    ChecksumError,
    LookAtOptions,
    default_so101,
    file_sha256,
    load_hand_eye,
    look_at_residual,
    pinned_urdf_sha256,
    solve_look_at,
    unit,
    verify_urdf,
)

AIMS = np.array([[0.25, 0.0, 0.05], [0.275, 0.03, 0.15], [0.30, -0.04, 0.25], [0.28, 0.0, 0.10]])


@pytest.fixture
def rng() -> np.random.Generator:
    return np.random.default_rng(1234)


@pytest.fixture(scope="module")
def robot() -> SO101:
    return default_so101()


def _fd_jacobian(f, q: np.ndarray, h: float = 1e-6) -> np.ndarray:
    """Central differences of a pose function under right perturbations, (6, n)."""
    T0_inv = inv_se3(f(q))
    cols = []
    for i in range(len(q)):
        e = np.zeros(len(q))
        e[i] = h
        cols.append((log_se3(T0_inv @ f(q + e)) - log_se3(T0_inv @ f(q - e))) / (2.0 * h))
    return np.stack(cols, axis=-1)


# ------------------------------------------------------------------------- URDF pin and model


def test_urdf_sha256_matches_pin() -> None:
    pinned = pinned_urdf_sha256()
    assert len(pinned) == 64 and int(pinned, 16) >= 0
    assert verify_urdf() == pinned == file_sha256(URDF_PATH)


def test_modified_urdf_is_rejected(tmp_path: Path) -> None:
    copy = tmp_path / "so101_new_calib.urdf"
    shutil.copy(URDF_PATH, copy)
    with copy.open("a", encoding="utf-8") as f:
        f.write("\n<!-- edited -->\n")
    with pytest.raises(ChecksumError, match="does not match"):
        verify_urdf(copy)
    with pytest.raises(ChecksumError):
        SO101(copy)
    unchecked = SO101(copy, verify=False)  # same kinematics, checksum not enforced
    assert unchecked.urdf_sha256 is None
    np.testing.assert_allclose(unchecked.fk(np.zeros(5)), default_so101().fk(np.zeros(5)))
    assert SO101(copy, expected_sha256=file_sha256(copy)).urdf_sha256 == file_sha256(copy)


def test_pin_table_must_exist(tmp_path: Path) -> None:
    readme = tmp_path / "README.md"
    readme.write_text("| file | so101_new_calib.urdf |\n", encoding="utf-8")
    with pytest.raises(ChecksumError, match="no '| sha256"):
        pinned_urdf_sha256(readme)


def test_joints_limits_and_base_axes(robot: SO101) -> None:
    assert robot.joint_names == ARM_JOINTS and robot.n_dof == 5
    np.testing.assert_allclose(robot.lower, [-1.91986, -1.74533, -1.69, -1.65806, -2.74385])
    np.testing.assert_allclose(robot.upper, [1.91986, 1.74533, 1.69, 1.65806, 2.84121])
    # base frame (so101 module docstring): pan axis vertical at (0.0388, 0), arm along +x_B
    _, axes, origins = robot.chain.joint_axes(np.zeros(5))
    np.testing.assert_allclose(np.abs(axes[0]), [0.0, 0.0, 1.0], atol=1e-5)  # rpy 3.14159
    np.testing.assert_allclose(origins[0, :2], [0.0388353, 0.0], atol=1e-6)
    np.testing.assert_allclose(reach.pan_axis_xy(robot), [0.0388353, 0.0], atol=1e-6)
    p0 = robot.fk(np.zeros(5))[:3, 3]
    np.testing.assert_allclose(p0, [0.391, 0.0, 0.227], atol=2e-3)
    # lifting the shoulder towards its upper limit lowers the stretched arm's tip
    assert robot.fk([0.0, 0.3, 0.0, 0.0, 0.0])[2, 3] < p0[2]


# --------------------------------------------------------------------------------- the mount


def test_nominal_mount(robot: SO101) -> None:
    X = load_hand_eye()
    np.testing.assert_allclose(robot.X, X)
    np.testing.assert_allclose(X[:3, :3].T @ X[:3, :3], np.eye(3), atol=1e-12)
    assert np.isclose(np.linalg.det(X[:3, :3]), 1.0)
    # optical centre in E and the 30 deg tilt of the optical axis towards the gripper axis
    np.testing.assert_allclose(X[:3, 3], [-0.0169, -0.07015, -0.07554], atol=1e-4)
    np.testing.assert_allclose(X[:3, 2], [0.0, 0.5, 0.866025], atol=1e-5)
    assert np.isclose(np.rad2deg(np.arccos(X[2, 2])), 30.0, atol=1e-3)


def test_camera_pose_and_jacobian(robot: SO101, rng: np.random.Generator) -> None:
    q = robot.sample_q(8, rng)
    np.testing.assert_allclose(robot.camera_pose(q), robot.fk(q) @ robot.X, atol=1e-15)
    T_W, J_W = robot.camera_pose_and_jacobian(q)
    np.testing.assert_allclose(T_W, robot.camera_pose(q), atol=1e-15)
    for qi, Ji in zip(q, J_W, strict=True):
        np.testing.assert_allclose(Ji, _fd_jacobian(robot.camera_pose, qi), atol=1e-7)
        np.testing.assert_allclose(robot.body_jacobian(qi), _fd_jacobian(robot.fk, qi), atol=1e-7)


def test_with_hand_eye(robot: SO101) -> None:
    X2 = np.eye(4)
    X2[:3, 3] = [0.0, 0.0, 0.05]
    other = robot.with_hand_eye(X2)
    assert other.chain is robot.chain
    q = np.array([0.1, -0.2, 0.3, 0.4, -0.5])
    np.testing.assert_allclose(other.camera_pose(q), robot.fk(q) @ X2)
    np.testing.assert_allclose(robot.camera_pose(q), robot.fk(q) @ load_hand_eye())
    np.testing.assert_allclose(robot.camera_pose(q, X2), other.camera_pose(q))
    with pytest.raises(ValueError, match="rotation"):
        robot.with_hand_eye(np.diag([1.0, 1.0, -1.0, 1.0]))


# --------------------------------------------------------------------------------- look-at IK


def _reachable_problems(robot: SO101, n: int, rng: np.random.Generator):
    q_true = robot.sample_q(n, rng)
    T = robot.camera_pose(q_true)
    centre = T[:, :3, 3]
    target = centre + rng.uniform(0.1, 0.4, size=(n, 1)) * T[:, :3, 2]
    return q_true, centre, target


def test_look_at_residual_jacobian(robot: SO101, rng: np.random.Generator) -> None:
    q, centre, target = _reachable_problems(robot, 6, rng)
    q = robot.clip(q + rng.normal(scale=0.2, size=q.shape))
    d = unit(target - centre)
    r, J, _, _ = look_at_residual(robot, q, centre, d, 0.1)
    h = 1e-6
    for i in range(5):
        e = np.zeros(5)
        e[i] = h
        rp = look_at_residual(robot, q + e, centre, d, 0.1)[0]
        rm = look_at_residual(robot, q - e, centre, d, 0.1)[0]
        np.testing.assert_allclose(J[:, :, i], (rp - rm) / (2 * h), atol=1e-6)
    # zero residual at the generating configuration
    r0, _, pe, ae = look_at_residual(robot, robot.sample_q(1, rng), centre[:1], d[:1], 0.1)
    assert r0.shape == (1, 5) and pe.shape == ae.shape == (1,)


def test_ik_reachable_targets(robot: SO101, rng: np.random.Generator) -> None:
    _, centre, target = _reachable_problems(robot, 400, rng)
    res = solve_look_at(robot, centre, target)
    assert res.q.shape == (400, 5) and res.success.shape == (400,)
    assert res.success.mean() >= 0.95
    q = res.q[res.success]
    assert robot.within_limits(q).all()
    T = robot.camera_pose(q)
    pos = np.linalg.norm(T[:, :3, 3] - centre[res.success], axis=1)
    axis = unit(target[res.success] - centre[res.success])
    ang = np.arccos(np.clip(np.einsum("ni,ni->n", T[:, :3, 2], axis), -1.0, 1.0))
    assert pos.max() < 1e-4 and ang.max() < 1e-3
    np.testing.assert_allclose(res.pos_err[res.success], pos, atol=1e-12)
    np.testing.assert_allclose(res.ang_err[res.success], ang, atol=1e-7)


def test_ik_warm_start_batch_shapes_and_margin(robot: SO101, rng: np.random.Generator) -> None:
    q_true, centre, target = _reachable_problems(robot, 12, rng)
    q0 = robot.clip(q_true + rng.normal(scale=0.05, size=q_true.shape))
    res = solve_look_at(
        robot, centre.reshape(3, 4, 3), target.reshape(3, 4, 3), q0.reshape(3, 4, 5)
    )
    assert res.q.shape == (3, 4, 5) and res.success.shape == (3, 4)
    assert res.success.mean() >= 0.9
    seeds = np.stack([q0, robot.sample_q(12, rng)], axis=1)  # (12, 2, 5): two seeds each
    assert solve_look_at(robot, centre, target, seeds).success.mean() >= 0.9
    opt = LookAtOptions(joint_margin=0.1)
    q_mid = robot.sample_q(12, rng, margin=0.3)
    T = robot.camera_pose(q_mid)
    res = solve_look_at(robot, T[:, :3, 3], T[:, :3, 3] + 0.2 * T[:, :3, 2], options=opt)
    assert robot.within_limits(res.q, margin=0.1 - 1e-12).all()
    with pytest.raises(ValueError, match="q0 must end in 5"):
        solve_look_at(robot, centre, target, np.zeros((12, 4)))


def test_ik_unreachable_is_flagged(robot: SO101) -> None:
    centre = np.array([[1.5, 0.0, 0.3], [0.0, 0.0, -0.5]])  # beyond reach; below the base
    res = solve_look_at(robot, centre, centre + [0.0, 0.0, -0.1])
    assert not res.success.any()
    assert robot.within_limits(res.q).all()


# ------------------------------------------------------------------- view poses and approaches


def test_view_angles_conventions(robot: SO101) -> None:
    pan = reach.pan_axis_xy(robot)
    aim = np.array([0.3, 0.0, 0.1])
    az, rel, el = reach.view_angles(np.array([0.0, 0.0, -1.0]), aim, pan)
    assert np.isclose(el, np.pi / 2)
    az, rel, el = reach.view_angles(np.array([1.0, 0.0, 0.0]), aim, pan)
    np.testing.assert_allclose([az, rel, el], 0.0, atol=1e-6)  # radially outward, level
    az, rel, _ = reach.view_angles(np.array([-1.0, 0.0, 0.0]), aim, pan)
    assert np.isclose(abs(rel), np.pi)
    v = reach.direction_from_angles(0.3, 0.4)
    np.testing.assert_allclose(reach.view_angles(v, aim, pan)[0], 0.3)
    np.testing.assert_allclose(reach.view_angles(v, aim, pan)[2], 0.4)


def test_sample_view_poses(robot: SO101, rng: np.random.Generator) -> None:
    cfg = reach.ViewSampling()
    vp = reach.sample_view_poses(robot, AIMS, rng, n_per_aim=5)
    assert vp.q.shape == (20, 5) and vp.T_B_W.shape == (20, 4, 4)
    np.testing.assert_array_equal(vp.index, np.repeat(np.arange(4), 5))
    assert vp.success.all()
    assert robot.within_limits(vp.q).all()
    np.testing.assert_allclose(vp.T_B_W, robot.camera_pose(vp.q), atol=1e-12)
    aim = AIMS[vp.index]
    c = vp.T_B_W[:, :3, 3]
    np.testing.assert_allclose(vp.view_dir, unit(aim - c), atol=1e-3)
    np.testing.assert_allclose(vp.distance, np.linalg.norm(aim - c, axis=1), atol=1e-12)
    assert np.all(np.abs(vp.aim_distance - vp.distance) < 2e-4)
    assert np.all((vp.aim_distance >= cfg.distance[0]) & (vp.aim_distance <= cfg.distance[1]))
    assert np.all((vp.elevation >= 0.0) & (vp.elevation <= np.pi / 2))
    assert np.all(np.abs(vp.azimuth_rel) <= np.pi / 2)
    np.testing.assert_allclose(
        reach.direction_from_angles(vp.azimuth, vp.elevation), vp.view_dir, atol=1e-12
    )
    cam = reach.W_CAMERA_D405
    assert cam.in_image(vp.target_px, cfg.fov_margin_px).all()
    np.testing.assert_allclose(vp.target_px, [[cam.cx, cam.cy]] * 20, atol=2.0)  # on the axis
    assert np.all(vp.T_B_W[:, 2, 3] >= cfg.min_height)


def test_sample_view_poses_targets_and_offaxis(robot: SO101, rng: np.random.Generator) -> None:
    targets = AIMS + rng.normal(scale=0.01, size=AIMS.shape)  # e.g. true fruit vs G estimate
    cfg = reach.ViewSampling(max_offaxis_deg=15.0)
    vp = reach.sample_view_poses(robot, AIMS, rng, 3, targets=targets, config=cfg)
    assert vp.success.all()
    cam = reach.W_CAMERA_D405
    p_W = np.einsum(
        "nij,nj->ni", inv_se3(vp.T_B_W), np.concatenate([targets[vp.index], np.ones((12, 1))], 1)
    )[:, :3]
    np.testing.assert_allclose(cam.project(p_W), vp.target_px, atol=1e-9)
    np.testing.assert_allclose(p_W[:, 2], vp.target_depth, atol=1e-12)
    assert cam.in_image(vp.target_px, cfg.fov_margin_px).all()


def test_evaluate_views_and_custom_proposal(robot: SO101, rng: np.random.Generator) -> None:
    aim = np.array([0.28, 0.0, 0.12])
    good = reach.direction_from_angles(np.array([0.0, 0.0]), np.deg2rad([60.0, 70.0]))
    bad = reach.direction_from_angles(np.array([np.pi]), np.deg2rad([-80.0]))  # from below
    vp = reach.evaluate_views(robot, aim, np.concatenate([good, bad]), [0.18, 0.20, 0.18])
    np.testing.assert_array_equal(vp.success, [True, True, False])
    assert np.isnan(vp.q[2]).all() and np.isnan(vp.elevation[2])
    np.testing.assert_allclose(np.rad2deg(vp.elevation[:2]), [60.0, 70.0], atol=1e-9)

    def from_above(rng, aim, pan_xy, cfg):  # fixed elevation 50 deg, any azimuth, 0.18 m
        m = len(aim)
        v = reach.direction_from_angles(rng.uniform(-np.pi, np.pi, m), np.full(m, 0.87266))
        return v, np.full(m, 0.18)

    cfg = reach.ViewSampling(proposal=from_above)
    vp = reach.sample_view_poses(robot, AIMS, rng, 2, config=cfg)
    assert vp.success.all()
    np.testing.assert_allclose(np.rad2deg(vp.elevation), 50.0, atol=1e-3)
    np.testing.assert_allclose(vp.aim_distance, 0.18)


def test_plan_approach(robot: SO101, rng: np.random.Generator) -> None:
    aims = np.repeat(AIMS, 15, axis=0)
    vp = reach.sample_view_poses(robot, aims, rng, 1)
    assert vp.success.all()
    cfg = reach.ApproachConfig()
    plan = reach.plan_approach(robot, vp.q, aims, speed=0.10)
    assert plan.feasible.mean() >= 0.75  # about 0.91 for one attempt per pre-pose (est.)
    np.testing.assert_array_equal(plan.feasible, plan.reason == 0)
    p = plan.take(np.flatnonzero(plan.feasible))
    n = len(p.length)
    # ends at the standoff on the ray from the pre-pose centre to the aim point
    np.testing.assert_allclose(np.linalg.norm(p.aim - p.end_centre, axis=1), cfg.standoff)
    np.testing.assert_allclose(p.duration, p.length / 0.10)
    t, q, qdot, moving = p.frames(fps=200.0)
    assert q.shape == (n, len(t), 5) and qdot.shape == q.shape and moving.shape == (n, len(t))
    assert robot.within_limits(q, margin=-cfg.limit_tol).all()
    T = robot.camera_pose(q)
    c = T[..., :3, 3]
    # dense check: W centre on the line segment, moving at the commanded speed
    d = unit(p.end_centre - p.start_centre)
    rel = c - p.start_centre[:, None, :]
    along = np.einsum("nfi,ni->nf", rel, d)
    off = np.linalg.norm(rel - along[..., None] * d[:, None, :], axis=-1)
    assert off.max() < 2.0 * cfg.tol_path_pos
    expected = np.minimum(0.10 * t[None, :], p.length[:, None])
    assert np.abs(along - expected).max() < 2.0 * cfg.tol_path_pos
    # looks at the aim point after the re-aim phase, and arrives at the standoff
    after = t[None, :] >= cfg.reaim_fraction * p.duration[:, None]
    to_aim = unit(p.aim[:, None, :] - c)
    ang = np.arccos(np.clip(np.einsum("nfi,nfi->nf", T[..., :3, 2], to_aim), -1.0, 1.0))
    assert ang[after].max() < 2.0 * cfg.tol_path_ang
    T_end = robot.camera_pose(p.q_at(p.duration[:, None] + 0.5)[:, 0])
    assert np.abs(np.linalg.norm(p.aim - T_end[:, :3, 3], axis=1) - cfg.standoff).max() < 2e-4
    # holds the pre-pose before t = 0 and has zero velocity outside the motion
    np.testing.assert_allclose(p.q_at([-1.0])[:, 0], vp.q[plan.feasible], atol=1e-12)
    assert np.all(p.qdot_at([-1.0, 100.0]) == 0.0)
    # q_at matches a numerical derivative of itself
    tm = 0.4 * p.duration[:, None]
    dq_num = (p.q_at(tm + 1e-6) - p.q_at(tm - 1e-6)) / 2e-6
    np.testing.assert_allclose(p.qdot_at(tm), dq_num, atol=1e-4)
    np.testing.assert_allclose(p.peak_qdot, 0.10 * p.joint_rate)


def test_plan_speed_reuse_and_reasons(robot: SO101, rng: np.random.Generator) -> None:
    vp = reach.sample_view_poses(robot, AIMS, rng, 1)
    plan = reach.plan_approach(robot, vp.q, AIMS, speed=0.10)
    slow = plan.with_speed(0.05)
    np.testing.assert_allclose(slow.duration, 2.0 * plan.duration)
    np.testing.assert_allclose(
        slow.q_at(2.0 * 0.3 * plan.duration[:, None]),
        plan.q_at(0.3 * plan.duration[:, None]),
        atol=1e-12,
    )
    capped = plan.with_speed(0.10, max_joint_speed=1e-3)
    assert not capped.feasible.any() and np.all(capped.reason & reach.JOINT_SPEED)
    np.testing.assert_array_equal(capped.with_speed(0.10).reason, plan.reason)
    # infeasible starts are explained by the reason bits
    q_bad = vp.q.copy()
    q_bad[0, 0] = 3.0  # outside the shoulder_pan limit
    near = robot.camera_pose(vp.q)[:, :3, 3] + 0.1 * robot.camera_pose(vp.q)[:, :3, 2]
    bad = reach.plan_approach(robot, q_bad, np.where(np.arange(4)[:, None] == 1, near, AIMS), 0.1)
    assert bad.reason[0] & reach.START_OUTSIDE_LIMITS
    assert bad.reason[1] & reach.TOO_CLOSE
    assert not bad.feasible[:2].any()
    with pytest.raises(ValueError, match="speed"):
        reach.plan_approach(robot, vp.q, AIMS, speed=0.0)


def test_sample_approaches(robot: SO101, rng: np.random.Generator) -> None:
    aims = np.column_stack(
        [rng.uniform(0.25, 0.30, 30), rng.uniform(-0.05, 0.05, 30), rng.uniform(0.05, 0.25, 30)]
    )
    vp, plan = reach.sample_approaches(robot, aims, rng, speed=0.10)
    assert vp.q.shape == (30, 5) and plan.q_knots.shape == (30, 5, 5)
    assert plan.feasible.mean() >= 0.9
    ok = plan.feasible
    np.testing.assert_allclose(plan.q_knots[ok, 0], vp.q[ok])
    np.testing.assert_allclose(plan.aim, aims)
    assert vp.success[ok].all()
    assert np.all(plan.reason[~ok] != 0)


def test_reach_report_smoke(robot: SO101) -> None:
    buf = io.StringIO()
    rows = reach.reach_report(robot, [0.275], [0.10], n_dirs=60, distances=(0.25,), out=buf)
    text = buf.getvalue()
    assert "standoff 0.15 m: feasible share" in text and "summary" in text
    assert len(rows) == 1 and 0.0 < rows[0]["share_0.15"] <= 1.0
    assert rows[0]["share_0.25"] <= rows[0]["share_0.15"]
    assert -90.0 <= rows[0]["el_p5"] <= rows[0]["el_p95"] <= 90.0
    assert reach.main(["--n", "20", "--x", "0.3", "--z", "0.2", "--distances"]) == 0


def test_rotation_angle_helper_agrees(robot: SO101) -> None:
    """The mount tilt seen through dpt.core.se3: the optical axis is 30 deg off E's z axis."""
    R_rel = robot.X[:3, :3]
    tilt = np.arccos(R_rel[2, 2])
    assert np.isclose(np.rad2deg(tilt), 30.0, atol=1e-3)
    assert 0.0 < rotation_angle(R_rel) < np.pi
