"""ChArUco boards, detection in real images and per-view PnP (README section 5, M0.3).

README section 5 "Calibration": "W views of the anchor board give X and the board pose in B;
G views of a flag board on the gripper give Y and the flag pose in E; G views of the anchor
board close the loop." This module defines the two boards, wraps OpenCV's ChArUco detector
for real images (with undistortion, since the BA works on undistorted pixels, README section
4), solves one PnP per view and gives its first-order covariance.

Board frame (OpenCV ChArUco convention, checked in the tests): the origin is the outer corner
of the top-left square, x along the rows, y along the columns (both in the printed plane) and
z = x cross y points *into* the board, so a camera that sees the printed face has the board's z
axis pointing away from it. Interior (ChArUco) corner ``k`` sits at
``((k % (nx - 1) + 1) s, (k // (nx - 1) + 1) s, 0)``.

Board sizes are estimates (est.): nothing has been printed or measured. They were chosen so
that the anchor fills much of the D405 image at 0.17-0.32 m and the flag's markers keep about
3-4 px per bit cell in the D435i colour image at 1.0 m (both cameras' fields of view are
UNVERIFIED vendor figures); at G = 1.5 m flag detection is marginal (UNVERIFIED).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import lru_cache

import cv2
import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import exp_so3, inv_se3, log_so3, make_pose, skew

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]
BoolArray = NDArray[np.bool_]


@dataclass(frozen=True)
class BoardSpec:
    """A ChArUco board: ``squares_x`` x ``squares_y`` squares of ``square_m`` metres.

    ``first_marker_id`` offsets the ArUco ids so that two boards from one dictionary never
    share a marker (the anchor and the flag can then be detected in the same image).
    ``legacy_pattern`` selects OpenCV's pre-4.6 layout for boards with an even number of
    rows; the defaults use odd row counts, where both layouts agree.
    """

    name: str
    squares_x: int
    squares_y: int
    square_m: float
    marker_m: float
    dictionary: int = cv2.aruco.DICT_4X4_100
    first_marker_id: int = 0
    legacy_pattern: bool = False

    def __post_init__(self) -> None:
        if self.squares_x < 2 or self.squares_y < 2:
            raise ValueError("a ChArUco board needs at least 2 x 2 squares")
        if not 0.0 < self.marker_m < self.square_m:
            raise ValueError("marker_m must lie in (0, square_m)")

    @property
    def n_corners(self) -> int:
        """Number of interior (ChArUco) corners."""
        return (self.squares_x - 1) * (self.squares_y - 1)

    @property
    def n_markers(self) -> int:
        """Number of ArUco markers (on the white squares)."""
        return (self.squares_x * self.squares_y) // 2

    @property
    def marker_ids(self) -> I64:
        """ArUco ids used by this board."""
        return np.arange(self.first_marker_id, self.first_marker_id + self.n_markers)

    @property
    def size_m(self) -> tuple[float, float]:
        """Outer size ``(width, height)`` in metres."""
        return self.squares_x * self.square_m, self.squares_y * self.square_m

    @property
    def corners(self) -> F64:
        """Interior corners in the board frame, ``(n_corners, 3)``, ordered by corner id."""
        return _board_corners(self.squares_x, self.squares_y, self.square_m)

    @property
    def centre(self) -> F64:
        """Centre of the board in its own frame, ``(3,)``."""
        w, h = self.size_m
        return np.array([0.5 * w, 0.5 * h, 0.0])

    def cv_board(self) -> cv2.aruco.CharucoBoard:
        """The OpenCV board object (cached per spec)."""
        return _cv_board(self)

    def as_dict(self) -> dict[str, object]:
        """JSON-friendly description (sizes in metres)."""
        return {
            "name": self.name,
            "squares_x": self.squares_x,
            "squares_y": self.squares_y,
            "square_m": self.square_m,
            "marker_m": self.marker_m,
            "dictionary": _DICT_NAMES.get(self.dictionary, str(self.dictionary)),
            "first_marker_id": self.first_marker_id,
            "legacy_pattern": self.legacy_pattern,
        }


_DICT_NAMES = {
    getattr(cv2.aruco, n): n for n in dir(cv2.aruco) if n.startswith("DICT_") and n.isupper()
}


@lru_cache(maxsize=32)
def _board_corners(nx: int, ny: int, s: float) -> F64:
    k = np.arange((nx - 1) * (ny - 1))
    out = np.stack([(k % (nx - 1) + 1) * s, (k // (nx - 1) + 1) * s, np.zeros(len(k))], axis=1)
    out.setflags(write=False)
    return out


@lru_cache(maxsize=32)
def _cv_board(spec: BoardSpec) -> cv2.aruco.CharucoBoard:
    board = cv2.aruco.CharucoBoard(
        (spec.squares_x, spec.squares_y),
        spec.square_m,
        spec.marker_m,
        cv2.aruco.getPredefinedDictionary(spec.dictionary),
        spec.marker_ids.astype(np.int32),
    )
    board.setLegacyPattern(spec.legacy_pattern)
    return board


# Anchor board on the table (README section 5: "anchor ChArUco board fixed to the table, visible
# to G and reachable by W"): 9 x 7 squares of 25 mm (225 x 175 mm, A4 printable), 48 corners.
# Sizes est.; the synthetic scene mounts it on a 30 deg wedge facing G (est.).
ANCHOR_BOARD = BoardSpec("anchor", 9, 7, 0.025, 0.018, cv2.aruco.DICT_4X4_100, first_marker_id=0)
# Flag board on the gripper: 5 x 5 squares of 24 mm (120 x 120 mm), 16 corners; marker ids 40-51
# so they never collide with the anchor's 0-30. Sizes est.
FLAG_BOARD = BoardSpec("flag", 5, 5, 0.024, 0.018, cv2.aruco.DICT_4X4_100, first_marker_id=40)


# ------------------------------------------------------------------------------- detection


@dataclass(frozen=True)
class BoardDetection:
    """ChArUco corners of one board found in one image.

    ``uv`` are undistorted pixel coordinates (pinhole with the given ``K``), the input of the
    BA; ``uv_raw`` are the detector's (distorted) coordinates.
    """

    board: str
    ids: I64
    uv: F64
    uv_raw: F64
    marker_ids: I64


def _gray(image: NDArray) -> NDArray[np.uint8]:
    img = np.asarray(image)
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY if img.shape[2] == 3 else cv2.COLOR_BGRA2GRAY)
    if img.dtype != np.uint8:
        raise ValueError(f"expected an 8-bit image, got {img.dtype}")
    return img


def detect_board(
    image: NDArray,
    board: BoardSpec,
    *,
    K: ArrayLike | None = None,
    dist: ArrayLike | None = None,
    min_corners: int = 4,
    detector_params: cv2.aruco.DetectorParameters | None = None,
    charuco_params: cv2.aruco.CharucoParameters | None = None,
) -> BoardDetection | None:
    """Detect one ChArUco board in an 8-bit image; ``None`` if fewer than ``min_corners``.

    With distortion coefficients ``dist`` (OpenCV order) the corners are undistorted to the
    pinhole model with intrinsics ``K`` (README section 4: "detections are undistorted").
    Corner refinement uses OpenCV's defaults for ChArUco (sub-pixel refinement of the
    interpolated chessboard corners).
    """
    detector = cv2.aruco.CharucoDetector(
        board.cv_board(),
        cv2.aruco.CharucoParameters() if charuco_params is None else charuco_params,
        cv2.aruco.DetectorParameters() if detector_params is None else detector_params,
    )
    corners, ids, _marker_corners, marker_ids = detector.detectBoard(_gray(image))
    if ids is None or corners is None or len(ids) < min_corners:
        return None
    ids = np.asarray(ids, dtype=np.int64).reshape(-1)
    uv_raw = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
    order = np.argsort(ids, kind="stable")
    ids, uv_raw = ids[order], uv_raw[order]
    uv = uv_raw
    if dist is not None and np.any(np.asarray(dist, dtype=np.float64) != 0.0):
        if K is None:
            raise ValueError("undistortion needs K")
        Km = np.asarray(K, dtype=np.float64)
        uv = cv2.undistortPoints(
            uv_raw.reshape(-1, 1, 2), Km, np.asarray(dist, dtype=np.float64), P=Km
        ).reshape(-1, 2)
    mids = np.zeros(0, np.int64) if marker_ids is None else np.asarray(marker_ids).reshape(-1)
    return BoardDetection(board.name, ids, uv, uv_raw, mids.astype(np.int64))


# ------------------------------------------------------------------------------------- PnP


@dataclass(frozen=True)
class PnPResult:
    """Pose of a board in a camera from one view.

    ``cov`` is the 6 x 6 first-order covariance of the right perturbation
    ``T_cam_board = T_hat @ exp_se3(xi)``, ``xi = [rho; theta]`` in the board frame (README
    section 4), from ``sigma_px`` isotropic pixel noise on the inlier corners.
    """

    ok: bool
    T_cam_board: F64
    inliers: BoolArray
    rms_px: float
    sigma_px: float
    cov: F64 = field(repr=False)

    @property
    def n_inliers(self) -> int:
        return int(self.inliers.sum())


def _failed(n: int) -> PnPResult:
    nan = np.full((4, 4), np.nan)
    return PnPResult(False, nan, np.zeros(n, bool), np.nan, np.nan, np.full((6, 6), np.nan))


def board_projection_jacobian(T_cam_board: F64, obj: F64, camera: PinholeCamera) -> F64:
    """``d uv / d xi`` for a right perturbation of ``T_cam_board``, ``(n, 2, 6)``."""
    R = T_cam_board[:3, :3]
    p = obj @ R.T + T_cam_board[:3, 3]
    dp = np.empty((len(obj), 3, 6))
    dp[:, :, :3] = R
    dp[:, :, 3:] = -R @ skew(obj)
    return camera.jacobian(p) @ dp


def pnp_covariance(T_cam_board: F64, obj: F64, camera: PinholeCamera, sigma_px: float) -> F64:
    """First-order covariance ``sigma^2 (J^T J)^-1`` of a board pose (right perturbation)."""
    J = board_projection_jacobian(T_cam_board, obj, camera).reshape(-1, 6)
    return sigma_px**2 * np.linalg.pinv(J.T @ J)


def _rt_to_pose(rvec: NDArray, tvec: NDArray) -> F64:
    return make_pose(exp_so3(np.asarray(rvec, np.float64).reshape(3)), np.ravel(tvec))


def solve_pnp(
    obj: ArrayLike,
    uv: ArrayLike,
    camera: PinholeCamera,
    *,
    ransac: bool = True,
    threshold_px: float = 3.0,
    sigma_px: float | None = None,
    min_points: int = 6,
    seed: int = 0,
) -> PnPResult:
    """Board pose from undistorted corners: RANSAC, planar IPPE on inliers, LM refinement.

    RANSAC (optional) rejects corners farther than ``threshold_px`` from the consensus
    pose; IPPE gives both planar solutions on the inliers and the one with the lower error
    is refined by Levenberg-Marquardt; inliers are re-selected once with the refined pose.
    ``sigma_px`` (default: estimated from the inlier residuals) sets the covariance.
    """
    obj = np.ascontiguousarray(obj, dtype=np.float64).reshape(-1, 3)
    uv = np.ascontiguousarray(uv, dtype=np.float64).reshape(-1, 2)
    n = len(obj)
    if n < max(min_points, 4):
        return _failed(n)
    K = camera.K
    inl = np.ones(n, dtype=bool)
    if ransac and n > 6:
        cv2.setRNGSeed(seed)
        ok, rvec, tvec, idx = cv2.solvePnPRansac(
            obj,
            uv,
            K,
            None,
            iterationsCount=200,
            reprojectionError=float(threshold_px),
            confidence=0.999,
            flags=cv2.SOLVEPNP_SQPNP,
        )
        if ok and idx is not None and len(idx) >= max(min_points, 4):
            inl = np.zeros(n, dtype=bool)
            inl[np.asarray(idx).reshape(-1)] = True
    best = None
    for _ in range(2):
        o, u = obj[inl], uv[inl]
        if len(o) < max(min_points, 4):
            return _failed(n)
        cnt, rvecs, tvecs, _ = cv2.solvePnPGeneric(o, u, K, None, flags=cv2.SOLVEPNP_IPPE)
        if cnt == 0:
            return _failed(n)
        cands = []
        for rv, tv in zip(rvecs, tvecs, strict=True):
            rv, tv = cv2.solvePnPRefineLM(o, u, K, None, rv.copy(), tv.copy())
            T = _rt_to_pose(rv, tv)
            p = o @ T[:3, :3].T + T[:3, 3]
            err = (
                np.inf if np.any(p[:, 2] <= 0) else np.mean(np.sum((camera.project(p) - u) ** 2, 1))
            )
            cands.append((err, T))
        err, T = min(cands, key=lambda c: c[0])
        if not np.isfinite(err):
            return _failed(n)
        best = T
        if not ransac:
            break
        p_all = obj @ T[:3, :3].T + T[:3, 3]
        new_inl = (p_all[:, 2] > 0) & (
            np.linalg.norm(camera.project(p_all) - uv, axis=1) <= threshold_px
        )
        if np.array_equal(new_inl, inl) or new_inl.sum() < max(min_points, 4):
            break
        inl = new_inl
    assert best is not None
    p = obj[inl] @ best[:3, :3].T + best[:3, 3]
    r2 = np.sum((camera.project(p) - uv[inl]) ** 2, 1)
    rms = float(np.sqrt(np.mean(r2)))
    m = int(inl.sum())
    sig = float(np.sqrt(r2.sum() / max(2 * m - 6, 1))) if sigma_px is None else float(sigma_px)
    cov = pnp_covariance(best, obj[inl], camera, sig)
    return PnPResult(True, best, inl, rms, sig, cov)


def pose_rvec_tvec(T: ArrayLike) -> tuple[F64, F64]:
    """OpenCV ``(rvec, tvec)`` of a pose (rotation vector = so(3) log)."""
    T = np.asarray(T, dtype=np.float64)
    return log_so3(T[:3, :3]), T[:3, 3].copy()


# ----------------------------------------------------------------------- synthetic images


def render_board_view(
    board: BoardSpec,
    T_cam_board: ArrayLike,
    camera: PinholeCamera,
    *,
    px_per_square: int = 80,
    background: int = 140,
    blur_sigma: float = 0.7,
    noise_std: float = 2.0,
    rng: np.random.Generator | None = None,
) -> NDArray[np.uint8]:
    """Render a pinhole image of the board (planar homography warp), for tests and demos.

    The board image from ``CharucoBoard.generateImage`` maps board point ``(x, y)`` to
    board-image pixel ``(x, y) * px_per_square / square_m - 0.5`` (pixel centres on integers),
    and the camera sees the plane through ``H = K [r1 r2 t]``.
    """
    T = np.asarray(T_cam_board, dtype=np.float64)
    w_px = board.squares_x * px_per_square
    h_px = board.squares_y * px_per_square
    tex = board.cv_board().generateImage((w_px, h_px), marginSize=0, borderBits=1)
    ppm = px_per_square / board.square_m
    A = np.array([[1.0 / ppm, 0.0, 0.5 / ppm], [0.0, 1.0 / ppm, 0.5 / ppm], [0.0, 0.0, 1.0]])
    H = camera.K @ np.column_stack([T[:3, 0], T[:3, 1], T[:3, 3]]) @ A
    # a white quiet zone around the board, as on a printed sheet
    pad = px_per_square // 2
    tex = cv2.copyMakeBorder(tex, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    shift = np.array([[1.0, 0.0, -pad], [0.0, 1.0, -pad], [0.0, 0.0, 1.0]])
    img = cv2.warpPerspective(
        tex,
        H @ shift,
        (camera.width, camera.height),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=background,
    ).astype(np.float64)
    if blur_sigma > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur_sigma)
    if noise_std > 0:
        rng = np.random.default_rng(0) if rng is None else rng
        img = img + rng.normal(0.0, noise_std, img.shape)
    return np.clip(np.rint(img), 0, 255).astype(np.uint8)


def board_pose_facing(
    board: BoardSpec, camera_from_board_centre: ArrayLike, distance: float, roll: float = 0.0
) -> F64:
    """``T_cam_board`` with the board centre on the ray ``camera_from_board_centre`` (unit,
    camera frame) at ``distance`` and the board facing the camera (z along the ray), rolled
    by ``roll`` about the ray. Used by tests and demos."""
    z = np.asarray(camera_from_board_centre, dtype=np.float64)
    z = z / np.linalg.norm(z)
    ref = np.array([0.0, 1.0, 0.0]) if abs(z[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(ref, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.column_stack([x, y, z]) @ exp_so3(np.array([0.0, 0.0, roll]))
    t = distance * z - R @ board.centre
    return make_pose(R, t)


def camera_centre_in_board(T_cam_board: ArrayLike) -> F64:
    """Camera optical centre expressed in the board frame."""
    return inv_se3(np.asarray(T_cam_board, dtype=np.float64))[..., :3, 3]
