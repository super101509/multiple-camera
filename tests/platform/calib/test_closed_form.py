"""Closed-form hand-eye / robot-world solutions mapped into X = T_E_W and Y = T_G_B
(README section 5; OpenCV calibrateHandEye and calibrateRobotWorldHandEye)."""

from __future__ import annotations

import numpy as np
import pytest

from dpt.core.se3 import exp_se3, inv_se3
from dpt.platform.calib import (
    ALL_METHODS,
    GF,
    README_METHODS,
    WA,
    closed_form_X,
    closed_form_Y,
    hand_eye_eye_in_hand,
    hand_eye_eye_to_hand,
    mean_pose,
    pose_difference,
    robot_world_eye_in_hand,
    robot_world_eye_to_hand,
    solve_all_pnp,
    with_noise_free,
)
from dpt.platform.calib.synthetic import default_scene


@pytest.fixture(scope="module")
def exact_poses(robot):
    """Random in-limit poses and exact camera-board poses (no images, no noise)."""
    rng = np.random.default_rng(7)
    sc = default_scene()
    T_BE = robot.fk(robot.sample_q(12, rng, margin=0.2))
    T_W_anchor = inv_se3(T_BE @ sc.X) @ sc.T_B_anchor
    T_G_flag = sc.Y @ T_BE @ sc.T_E_flag
    return sc, T_BE, T_W_anchor, T_G_flag


@pytest.mark.parametrize("method", ["tsai", "park", "horaud", "andreff", "daniilidis"])
def test_hand_eye_mapping_is_exact(exact_poses, method):
    sc, T_BE, T_W_anchor, T_G_flag = exact_poses
    for est, true in (
        (hand_eye_eye_in_hand(T_BE, T_W_anchor, method), sc.X),
        (hand_eye_eye_to_hand(T_BE, T_G_flag, method), sc.Y),
    ):
        dt, dr = pose_difference(true, est)
        assert dt < 1e-6 and dr < 1e-6


@pytest.mark.parametrize("method", ["shah", "li"])
def test_robot_world_mapping_is_exact(exact_poses, method):
    sc, T_BE, T_W_anchor, T_G_flag = exact_poses
    X, T_B_anchor = robot_world_eye_in_hand(T_BE, T_W_anchor, method)
    Y, T_E_flag = robot_world_eye_to_hand(T_BE, T_G_flag, method)
    for est, true in ((X, sc.X), (T_B_anchor, sc.T_B_anchor), (Y, sc.Y), (T_E_flag, sc.T_E_flag)):
        dt, dr = pose_difference(true, est)
        assert dt < 1e-6 and dr < 1e-6


def test_all_methods_exact_through_pnp_on_noise_free_views(session, robot):
    """Images -> PnP -> closed form recovers X, Y and both board poses (no noise)."""
    data, truth = session
    clean = with_noise_free(data, truth)
    pnp = solve_all_pnp(clean)
    iw, ig = clean.view_indices(WA), clean.view_indices(GF)
    T_BE_w = robot.fk(clean.q[[clean.views[i].pose for i in iw]])
    T_BE_g = robot.fk(clean.q[[clean.views[i].pose for i in ig]])
    xs = closed_form_X(T_BE_w, np.stack([pnp[i].T_cam_board for i in iw]))
    ys = closed_form_Y(T_BE_g, np.stack([pnp[i].T_cam_board for i in ig]))
    assert set(xs) == set(ys) == set(ALL_METHODS)
    sc = truth.scene
    for cf in xs.values():
        assert max(pose_difference(sc.X, cf.T)) < 1e-6
        assert max(pose_difference(sc.T_B_anchor, cf.board)) < 1e-6
    for cf in ys.values():
        assert max(pose_difference(sc.Y, cf.T)) < 1e-6
        assert max(pose_difference(sc.T_E_flag, cf.board)) < 1e-6


def test_noisy_closed_forms_agree_with_ba(calibrated):
    """README acceptance: Tsai, Park, Daniilidis, Shah, Li and BA within 0.5 deg and 3 mm."""
    res = calibrated
    for cal, cfs, T_ba in (("X", res.closed_form_X, res.X), ("Y", res.closed_form_Y, res.Y)):
        for m in README_METHODS:
            dt, dr = pose_difference(T_ba, cfs[m].T)
            assert dt < 3e-3 and np.rad2deg(dr) < 0.5, (cal, m, dt, dr)
    for m in README_METHODS:
        for cal in ("X", "Y"):
            assert res.acceptance.get(f"closed_form_{cal}_{m}_mm").passed
            assert res.acceptance.get(f"closed_form_{cal}_{m}_deg").passed


def test_mean_pose_and_pose_difference():
    rng = np.random.default_rng(0)
    T0 = exp_se3(np.array([0.1, -0.2, 0.3, 0.4, -0.5, 0.6]))
    xi = rng.normal(0.0, 0.01, (400, 6))
    xi -= xi.mean(axis=0)  # zero-mean perturbations: the intrinsic mean is T0
    M = mean_pose(T0 @ exp_se3(xi))
    assert max(pose_difference(T0, M)) < 1e-4
    D = exp_se3(np.array([0.003, 0.0, -0.004, 0.0, np.deg2rad(0.3), 0.0]))
    dt, dr = pose_difference(T0, T0 @ D)
    assert np.isclose(dt, 0.005) and np.isclose(dr, np.deg2rad(0.3))


def test_too_few_poses_rejected(exact_poses):
    _, T_BE, T_W_anchor, _ = exact_poses
    with pytest.raises(ValueError):
        hand_eye_eye_in_hand(T_BE[:2], T_W_anchor[:2])
