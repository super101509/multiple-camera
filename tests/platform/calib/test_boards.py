"""ChArUco boards, detection on rendered images and per-view PnP (README section 5, M0.3)."""

from __future__ import annotations

import cv2
import numpy as np
import pytest
from scipy.stats import chi2

from dpt.core.se3 import exp_se3, inv_se3, log_se3, transform_points
from dpt.platform.calib import (
    ANCHOR_BOARD,
    CAMERA_G_D435I,
    CAMERA_W_D405,
    FLAG_BOARD,
    detect_board,
    pnp_covariance,
    render_board_view,
    solve_pnp,
)
from dpt.platform.calib.boards import board_pose_facing, camera_centre_in_board


@pytest.mark.parametrize("board", [ANCHOR_BOARD, FLAG_BOARD], ids=lambda b: b.name)
def test_corners_match_opencv(board):
    cv_corners = np.asarray(board.cv_board().getChessboardCorners(), dtype=np.float64)
    np.testing.assert_allclose(board.corners, cv_corners, atol=1e-12)
    assert board.n_corners == len(cv_corners)


def test_boards_use_disjoint_markers():
    assert not set(ANCHOR_BOARD.marker_ids) & set(FLAG_BOARD.marker_ids)
    assert ANCHOR_BOARD.n_corners == 48 and FLAG_BOARD.n_corners == 16
    assert len(ANCHOR_BOARD.cv_board().getIds()) == ANCHOR_BOARD.n_markers


def _rendered_view(board, camera, distance, roll=0.2):
    T = board_pose_facing(board, [0.05, -0.03, 1.0], distance, roll=roll)
    T = T @ exp_se3(np.array([0, 0, 0, 0.25, -0.2, 0.0]))  # tilt the board (about its origin)
    img = render_board_view(board, T, camera, rng=np.random.default_rng(3))
    return T, img


@pytest.mark.parametrize(
    ("board", "camera", "distance", "min_corners"),
    [(ANCHOR_BOARD, CAMERA_W_D405, 0.25, 48), (FLAG_BOARD, CAMERA_G_D435I, 1.0, 12)],
    ids=["anchor_in_W", "flag_in_G"],
)
def test_detection_and_pnp_on_rendered_image(board, camera, distance, min_corners):
    T, img = _rendered_view(board, camera, distance)
    det = detect_board(img, board)
    assert det is not None and len(det.ids) >= min_corners
    truth = camera.project(transform_points(T, board.corners[det.ids]))
    err = np.linalg.norm(det.uv - truth, axis=1)
    assert np.median(err) < 0.3 and err.max() < 1.0  # sub-pixel ChArUco corners
    res = solve_pnp(board.corners[det.ids], det.uv, camera)
    assert res.ok and res.n_inliers == len(det.ids) and res.rms_px < 0.3
    xi = log_se3(inv_se3(res.T_cam_board) @ T)
    assert xi @ np.linalg.solve(res.cov, xi) < chi2.ppf(0.999, 6)  # error within its covariance
    pred = camera.project(transform_points(res.T_cam_board, board.corners))
    full = camera.project(transform_points(T, board.corners))
    assert np.sqrt(np.mean(np.sum((pred - full) ** 2, axis=1))) < 0.3  # all corners, not only seen


def test_board_frame_faces_camera():
    """The printed face is seen with the board z axis pointing away from the camera."""
    T = board_pose_facing(ANCHOR_BOARD, [0.0, 0.0, 1.0], 0.25)
    c = camera_centre_in_board(T)
    assert c[2] < 0.0  # camera on the -z side of the board
    flipped = T @ exp_se3(np.array([0, 0, 0, np.pi, 0, 0]))
    flipped[:3, 3] = T[:3, 3]  # back of the board towards the camera
    img = render_board_view(ANCHOR_BOARD, flipped, CAMERA_W_D405)
    assert detect_board(img, ANCHOR_BOARD) is None or camera_centre_in_board(flipped)[2] > 0


def test_detection_undistorts_with_dist():
    """Corners from a distorted image come back on the pinhole model (README section 4)."""
    cam = CAMERA_W_D405
    T, img = _rendered_view(ANCHOR_BOARD, cam, 0.25)
    dist = np.array([-0.2, 0.08, 0.001, -0.001, 0.0])  # a test value, larger than a D405's
    h, w = img.shape
    grid = np.stack(np.meshgrid(np.arange(w), np.arange(h)), -1).reshape(-1, 1, 2)
    src = cv2.undistortPoints(grid.astype(np.float64), cam.K, dist, P=cam.K).reshape(h, w, 2)
    distorted = cv2.remap(
        img, src[..., 0].astype(np.float32), src[..., 1].astype(np.float32), cv2.INTER_LINEAR
    )
    det = detect_board(distorted, ANCHOR_BOARD, K=cam.K, dist=dist)
    assert det is not None and len(det.ids) >= 40
    truth = cam.project(transform_points(T, ANCHOR_BOARD.corners[det.ids]))
    assert np.median(np.linalg.norm(det.uv - truth, axis=1)) < 0.3
    assert np.median(np.linalg.norm(det.uv_raw - truth, axis=1)) > 1.0  # distortion was real


def test_pnp_rejects_outlier_corners():
    rng = np.random.default_rng(0)
    T = board_pose_facing(ANCHOR_BOARD, [0.1, 0.05, 1.0], 0.3, roll=0.4)
    obj = ANCHOR_BOARD.corners
    uv = CAMERA_W_D405.project(transform_points(T, obj)) + rng.normal(0, 0.3, (len(obj), 2))
    bad = np.array([3, 17, 30])
    uv[bad] += np.array([25.0, -18.0])
    res = solve_pnp(obj, uv, CAMERA_W_D405, threshold_px=3.0, sigma_px=0.3)
    assert res.ok and not res.inliers[bad].any() and res.n_inliers == len(obj) - len(bad)
    xi = log_se3(inv_se3(res.T_cam_board) @ T)
    assert xi @ np.linalg.solve(res.cov, xi) < chi2.ppf(0.999, 6)


def test_pnp_covariance_matches_monte_carlo():
    """First-order PnP covariance (right perturbation, [rho; theta]) vs 300 noisy solves.

    An oblique view: a small board seen fronto-parallel from 1 m has about 3 deg of tilt
    uncertainty, where the first-order twist covariance is no longer accurate.
    """
    rng = np.random.default_rng(1)
    cam = CAMERA_G_D435I
    T = board_pose_facing(FLAG_BOARD, [0.1, 0.0, 1.0], 1.0, roll=0.3)
    C = np.eye(4)
    C[:3, 3] = FLAG_BOARD.centre
    T = T @ C @ exp_se3(np.array([0, 0, 0, 0.7, 0.2, 0.0])) @ inv_se3(C)  # 40 deg tilt
    obj = FLAG_BOARD.corners
    uv0 = cam.project(transform_points(T, obj))
    xs = []
    for _ in range(300):
        r = solve_pnp(obj, uv0 + rng.normal(0, 0.3, uv0.shape), cam, ransac=False)
        xs.append(log_se3(inv_se3(T) @ r.T_cam_board))
    emp = np.cov(np.array(xs), rowvar=False)
    pred = pnp_covariance(T, obj, cam, 0.3)
    w = np.linalg.eigvals(np.linalg.solve(pred, emp)).real  # 1 for a perfect match
    assert np.all((w > 0.65) & (w < 1.5)), w
