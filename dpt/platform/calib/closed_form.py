"""Closed-form hand-eye and robot-world solutions with OpenCV (README section 5, ADR-028).

README section 5: "OpenCV's closed-form solvers (``calibrateHandEye``,
``calibrateRobotWorldHandEye``) initialise one Huber-robust bundle adjustment"; acceptance
asks that "Tsai, Park, Daniilidis, Shah, Li and BA agree within 0.5 deg and 3 mm".

Mapping into this project's conventions (README section 4: ``T_a_b`` maps b into a;
``X = T_E_W``, ``Y = T_G_B``, ``fk(q) = T_B_E``). OpenCV names a transform "a2b" when it
maps points from a into b, i.e. ``a2b = T_b_a``.

* Eye-in-hand, ``calibrateHandEye`` (Tsai, Park, Horaud, Andreff, Daniilidis):
  ``gripper2base = T_B_E = fk(q_i)``, ``target2cam = T_W_anchor,i`` (PnP) and the output
  ``cam2gripper = T_E_W = X``.
* Eye-to-hand, ``calibrateHandEye`` with inverted robot poses (OpenCV's documented trick):
  the flag on the gripper satisfies ``T_E_B,i T_B_G T_G_flag,i = T_E_flag`` (constant), which
  is the eye-in-hand equation with ``gripper2base := T_E_B,i = fk(q_i)^-1``,
  ``target2cam := T_G_flag,i`` and output ``cam2gripper = T_B_G = Y^-1``.
* Robot-world, ``calibrateRobotWorldHandEye`` (Shah, Li) solves ``A_i X' = Z B_i`` with
  ``A_i = world2cam = T_cam_world``, ``B_i = base2gripper = T_gripper_base``,
  ``X' = base2world = T_world_base`` and ``Z = gripper2cam = T_cam_gripper``.
  For W: world = anchor, cam = W, gripper = E: inputs ``T_W_anchor,i`` and ``fk(q_i)^-1``;
  outputs ``T_anchor_B`` and ``T_W_E = X^-1``.
  For G: the "camera" is the flag (it moves with the gripper) and the "world" is G: inputs
  ``T_flag_G,j = T_G_flag,j^-1`` and ``fk(q_j)^-1``; outputs ``T_G_B = Y`` and
  ``T_flag_E = T_E_flag^-1``.

The board poses that the BA also estimates come from the same views:
``T_B_anchor = mean_i fk(q_i) X T_W_anchor,i`` and ``T_E_flag = mean_j fk(q_j)^-1 Y^-1
T_G_flag,j`` (a chordal mean on SE(3)).
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.se3 import exp_se3, inv_se3, log_se3, make_pose, rotation_angle

F64 = NDArray[np.float64]

HAND_EYE_METHODS: dict[str, int] = {
    "tsai": cv2.CALIB_HAND_EYE_TSAI,
    "park": cv2.CALIB_HAND_EYE_PARK,
    "horaud": cv2.CALIB_HAND_EYE_HORAUD,
    "andreff": cv2.CALIB_HAND_EYE_ANDREFF,
    "daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
}
ROBOT_WORLD_METHODS: dict[str, int] = {
    "shah": cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH,
    "li": cv2.CALIB_ROBOT_WORLD_HAND_EYE_LI,
}
ALL_METHODS = tuple(HAND_EYE_METHODS) + tuple(ROBOT_WORLD_METHODS)
# The methods named in the README acceptance rule (section 5).
README_METHODS = ("tsai", "park", "daniilidis", "shah", "li")


def _split(T: F64) -> tuple[list[F64], list[F64]]:
    T = np.asarray(T, dtype=np.float64).reshape(-1, 4, 4)
    return [np.ascontiguousarray(t[:3, :3]) for t in T], [
        np.ascontiguousarray(t[:3, 3:4]) for t in T
    ]


def _pose(R: ArrayLike, t: ArrayLike) -> F64:
    R = np.asarray(R, dtype=np.float64)
    U, _, Vt = np.linalg.svd(R)
    R = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt
    return make_pose(R, np.asarray(t, dtype=np.float64).reshape(3))


def _check(n: int) -> None:
    if n < 3:
        raise ValueError(f"closed-form hand-eye needs >= 3 poses, got {n}")


def hand_eye_eye_in_hand(T_B_E: ArrayLike, T_W_target: ArrayLike, method: str = "park") -> F64:
    """``X = T_E_W`` from ``fk(q_i)`` and the PnP poses ``T_W_target,i`` of a static target."""
    R_g2b, t_g2b = _split(np.asarray(T_B_E))
    R_t2c, t_t2c = _split(np.asarray(T_W_target))
    _check(len(R_g2b))
    R, t = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=HAND_EYE_METHODS[method.lower()])
    return _pose(R, t)


def hand_eye_eye_to_hand(T_B_E: ArrayLike, T_G_target: ArrayLike, method: str = "park") -> F64:
    """``Y = T_G_B`` from ``fk(q_j)`` and the PnP poses ``T_G_target,j`` of a target that
    moves with the gripper (eye-to-hand)."""
    R_g2b, t_g2b = _split(inv_se3(np.asarray(T_B_E, dtype=np.float64)))
    R_t2c, t_t2c = _split(np.asarray(T_G_target))
    _check(len(R_g2b))
    R, t = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=HAND_EYE_METHODS[method.lower()])
    return inv_se3(_pose(R, t))


def robot_world_eye_in_hand(
    T_B_E: ArrayLike, T_W_target: ArrayLike, method: str = "shah"
) -> tuple[F64, F64]:
    """``(X = T_E_W, T_B_target)`` by ``calibrateRobotWorldHandEye`` (W on the gripper)."""
    R_w2c, t_w2c = _split(np.asarray(T_W_target))
    R_b2g, t_b2g = _split(inv_se3(np.asarray(T_B_E, dtype=np.float64)))
    _check(len(R_w2c))
    R_b2w, t_b2w, R_g2c, t_g2c = cv2.calibrateRobotWorldHandEye(
        R_w2c, t_w2c, R_b2g, t_b2g, method=ROBOT_WORLD_METHODS[method.lower()]
    )
    T_target_B = _pose(R_b2w, t_b2w)
    T_W_E = _pose(R_g2c, t_g2c)
    return inv_se3(T_W_E), inv_se3(T_target_B)


def robot_world_eye_to_hand(
    T_B_E: ArrayLike, T_G_target: ArrayLike, method: str = "shah"
) -> tuple[F64, F64]:
    """``(Y = T_G_B, T_E_target)`` by ``calibrateRobotWorldHandEye`` (target on the gripper)."""
    R_w2c, t_w2c = _split(inv_se3(np.asarray(T_G_target, dtype=np.float64)))
    R_b2g, t_b2g = _split(inv_se3(np.asarray(T_B_E, dtype=np.float64)))
    _check(len(R_w2c))
    R_b2w, t_b2w, R_g2c, t_g2c = cv2.calibrateRobotWorldHandEye(
        R_w2c, t_w2c, R_b2g, t_b2g, method=ROBOT_WORLD_METHODS[method.lower()]
    )
    Y = _pose(R_b2w, t_b2w)
    T_target_E = _pose(R_g2c, t_g2c)
    return Y, inv_se3(T_target_E)


def mean_pose(T: ArrayLike, weights: ArrayLike | None = None, iters: int = 5) -> F64:
    """Weighted mean on SE(3): chordal start (SVD projection), then Gauss-Newton steps on the
    right-perturbation twists (an intrinsic mean)."""
    T = np.asarray(T, dtype=np.float64).reshape(-1, 4, 4)
    w = np.ones(len(T)) if weights is None else np.asarray(weights, dtype=np.float64)
    w = w / w.sum()
    M = _pose(np.einsum("n,nij->ij", w, T[:, :3, :3]), np.einsum("n,ni->i", w, T[:, :3, 3]))
    for _ in range(iters):
        xi = np.einsum("n,ni->i", w, log_se3(inv_se3(M) @ T))
        M = M @ exp_se3(xi)
        if np.linalg.norm(xi) < 1e-12:
            break
    return M


def anchor_in_base(T_B_E: ArrayLike, X: ArrayLike, T_W_anchor: ArrayLike) -> F64:
    """``T_B_anchor`` = mean over views of ``fk(q_i) X T_W_anchor,i``."""
    return mean_pose(np.asarray(T_B_E) @ np.asarray(X) @ np.asarray(T_W_anchor))


def flag_in_ee(T_B_E: ArrayLike, Y: ArrayLike, T_G_flag: ArrayLike) -> F64:
    """``T_E_flag`` = mean over views of ``fk(q_j)^-1 Y^-1 T_G_flag,j``."""
    T_B_E = np.asarray(T_B_E, dtype=np.float64)
    return mean_pose(inv_se3(T_B_E) @ inv_se3(np.asarray(Y)) @ np.asarray(T_G_flag))


@dataclass(frozen=True)
class ClosedForm:
    """One closed-form estimate: ``T`` is X (W side) or Y (G side); ``board`` is the matching
    board pose (``T_B_anchor`` or ``T_E_flag``)."""

    method: str
    T: F64
    board: F64


def closed_form_X(
    T_B_E: ArrayLike, T_W_anchor: ArrayLike, methods: tuple[str, ...] = ALL_METHODS
) -> dict[str, ClosedForm]:
    """X from W views of the anchor by every requested method (failures are skipped)."""
    out: dict[str, ClosedForm] = {}
    for m in methods:
        try:
            if m in HAND_EYE_METHODS:
                X = hand_eye_eye_in_hand(T_B_E, T_W_anchor, m)
            else:
                X, _ = robot_world_eye_in_hand(T_B_E, T_W_anchor, m)
        except cv2.error:
            continue
        if np.all(np.isfinite(X)):
            out[m] = ClosedForm(m, X, anchor_in_base(T_B_E, X, T_W_anchor))
    return out


def closed_form_Y(
    T_B_E: ArrayLike, T_G_flag: ArrayLike, methods: tuple[str, ...] = ALL_METHODS
) -> dict[str, ClosedForm]:
    """Y from G views of the flag by every requested method (failures are skipped)."""
    out: dict[str, ClosedForm] = {}
    for m in methods:
        try:
            if m in HAND_EYE_METHODS:
                Y = hand_eye_eye_to_hand(T_B_E, T_G_flag, m)
            else:
                Y, _ = robot_world_eye_to_hand(T_B_E, T_G_flag, m)
        except cv2.error:
            continue
        if np.all(np.isfinite(Y)):
            out[m] = ClosedForm(m, Y, flag_in_ee(T_B_E, Y, T_G_flag))
    return out


def pose_difference(T_a: ArrayLike, T_b: ArrayLike) -> tuple[float, float]:
    """``(translation m, rotation rad)`` of ``T_a^-1 T_b``: for ``X = T_E_W`` the distance of
    the two W centres and the angle between the two W frames."""
    D = inv_se3(np.asarray(T_a, dtype=np.float64)) @ np.asarray(T_b, dtype=np.float64)
    return float(np.linalg.norm(D[:3, 3])), float(rotation_angle(D[:3, :3]))
