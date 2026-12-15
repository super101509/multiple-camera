"""Test fixture: a 5-DOF SO-101-like arm (product of exponentials) and a G/W scene.

Not the SO-101 model (``dpt.platform`` owns that); only a smooth serial chain with the
same joint layout (pan, three pitch joints, wrist roll) so that ``J_q`` and ``J_t v`` can be
checked against the exact nonlinear chain ``fk(q + dq)`` (README M2, test M2-A1).
Twists are ``[v; omega]`` and ``fk(q + dq) ~ fk(q) Exp(J_b dq)`` (right perturbation).
"""

from __future__ import annotations

import numpy as np
import scipy.linalg

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import adjoint_se3, exp_se3, inv_se3, make_pose, skew

# Joint axes and points on the axes in B at q = 0 (m); layout only, not SO-101 values.
_AXES = np.array([[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 1, 0], [1, 0, 0]], dtype=float)
_POINTS = np.array(
    [[0, 0, 0], [0.0, 0, 0.10], [0.11, 0, 0.10], [0.24, 0, 0.10], [0.24, 0, 0.10]], dtype=float
)
SPACE_TWISTS = np.concatenate([-np.cross(_AXES, _POINTS), _AXES], axis=1)  # (5, 6)
# Home flange pose: z_E (approach) along +x_B, x_E along +z_B.
HOME = make_pose(np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]], dtype=float), [0.34, 0.0, 0.10])


def fk(q: np.ndarray) -> np.ndarray:
    """Space product of exponentials ``T_B_E(q)``, batched over ``(..., 5)``."""
    q = np.asarray(q, dtype=float)
    T = np.broadcast_to(np.eye(4), q.shape[:-1] + (4, 4)).copy()
    for k in range(5):
        T = T @ exp_se3(SPACE_TWISTS[k] * q[..., k, None])
    return T @ HOME


def body_jacobian(q: np.ndarray) -> np.ndarray:
    """6x5 body Jacobian with rows ``[v; omega]``: ``fk(q + dq) ~ fk(q) Exp(J_b dq)``."""
    q = np.asarray(q, dtype=float)
    cols = []
    P = np.broadcast_to(np.eye(4), q.shape[:-1] + (4, 4)).copy()
    for k in range(5):
        cols.append((adjoint_se3(P) @ SPACE_TWISTS[k])[..., :])
        P = P @ exp_se3(SPACE_TWISTS[k] * q[..., k, None])
    J_s = np.stack(cols, axis=-1)  # space Jacobian (..., 6, 5)
    return adjoint_se3(inv_se3(fk(q))) @ J_s


def hat(xi: np.ndarray) -> np.ndarray:
    """4x4 twist matrix of ``[rho; theta]`` (complex-safe)."""
    out = np.zeros((4, 4), dtype=np.result_type(xi, float))
    out[:3, :3] = (
        skew(xi[3:].real) + 1j * skew(xi[3:].imag) if np.iscomplexobj(xi) else skew(xi[3:])
    )
    out[:3, 3] = xi[:3]
    return out


def expm_twist(xi: np.ndarray) -> np.ndarray:
    """``Exp(xi)`` by the matrix exponential (analytic, so usable for complex steps)."""
    return scipy.linalg.expm(hat(xi))


def fk_complex(q: np.ndarray) -> np.ndarray:
    """Unbatched ``fk`` with the matrix exponential, for complex-step differentiation."""
    T = np.eye(4, dtype=np.result_type(q, float))
    for k in range(5):
        T = T @ expm_twist(SPACE_TWISTS[k] * q[k])
    return T @ HOME


def look_at(eye: np.ndarray, target: np.ndarray, up: np.ndarray) -> np.ndarray:
    """Pose of an OpenCV optical frame (x right, y down, z forward) in the world frame."""
    z = target - eye
    z = z / np.linalg.norm(z)
    x = np.cross(z, up)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return make_pose(np.stack([x, y, z], axis=1), eye)


# W mount T_E_W (hand-eye X): W looks along the approach axis, 4 cm up and 6 cm back,
# tilted by 12 deg; values are fixture choices, not the D405 mount.
X_MOUNT = make_pose(
    np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], dtype=float), [0.04, 0.0, -0.06]
) @ exp_se3(np.array([0, 0, 0, 0.0, np.deg2rad(12.0), 0.0]))

Q0 = np.array([0.25, -0.35, 0.65, 0.45, 0.30])
QDOT0 = np.array([0.20, -0.30, 0.45, 0.25, -0.40])  # rad/s

CAM_W = PinholeCamera.from_fov(848, 480, 87.0, 58.0)  # D405 FOV about 87 x 58 deg, UNVERIFIED
CAM_G = PinholeCamera.from_fov(1920, 1080, 69.0, 42.0)  # D435i colour, UNVERIFIED


def scene(D_G: float = 1.0) -> dict[str, np.ndarray]:
    """Nominal G, B, E, W chain: ``T_B_E = fk(Q0)``, ``X``, and G at distance ``D_G`` (m)."""
    T_B_E = fk(Q0)
    T_B_W = T_B_E @ X_MOUNT
    target = T_B_W[:3, 3] + 0.18 * T_B_W[:3, 2]  # a point 18 cm in front of W
    direction = np.array([-0.35, -0.85, 0.40])
    eye = target + D_G * direction / np.linalg.norm(direction)
    T_B_G = look_at(eye, target, np.array([0.0, 0.0, 1.0]))
    return {
        "T_B_E": T_B_E,
        "X": X_MOUNT,
        "Y": inv_se3(T_B_G),
        "J_b": body_jacobian(Q0),
        "q": Q0,
        "q_dot": QDOT0,
        "T_G_W": inv_se3(T_B_G) @ T_B_W,
    }


def ledger_cov(mu_G: np.ndarray, sigma_z: float, sigma_lat: float) -> np.ndarray:
    """Covariance with ``sigma_z`` along the G ray and ``sigma_lat`` across it (in G)."""
    mu_G = np.atleast_2d(mu_G)
    out = []
    for mu in mu_G:
        z = mu / np.linalg.norm(mu)
        a = np.cross(z, [1.0, 0.0, 0.0])
        a /= np.linalg.norm(a)
        b = np.cross(z, a)
        Rr = np.stack([a, b, z], axis=1)
        out.append(Rr @ np.diag([sigma_lat**2, sigma_lat**2, sigma_z**2]) @ Rr.T)
    return np.array(out)


def fruit_in_W(points_W: np.ndarray, sc: dict[str, np.ndarray]) -> np.ndarray:
    """Map fruit centres given in W to ledger means in G."""
    p = np.atleast_2d(points_W)
    T = sc["T_G_W"]
    return p @ T[:3, :3].T + T[:3, 3]
