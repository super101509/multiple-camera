"""SO(3) and SE(3) algebra with the project's conventions.

* Twists are ordered ``xi = [rho; theta]`` (translation first), as in Sola et al.,
  "A micro Lie theory for state estimation in robotics" (arXiv 1812.01537).
* Uncertainty uses right perturbations: ``T = T_hat @ exp_se3(xi)``.
* ``T_a_b`` maps points from frame b into frame a.

All functions accept a leading batch shape: ``(..., 3)`` vectors, ``(..., 3, 3)``
rotations, ``(..., 6)`` twists and ``(..., 4, 4)`` poses. Everything is float64.
"""

from __future__ import annotations

import numpy as np
from numpy.typing import ArrayLike, NDArray

F64 = NDArray[np.float64]

_SMALL = 1e-8


def _f64(x: ArrayLike) -> F64:
    return np.asarray(x, dtype=np.float64)


def skew(w: ArrayLike) -> F64:
    """Skew-symmetric matrix ``[w]_x`` with ``[w]_x @ v == cross(w, v)``."""
    w = _f64(w)
    out = np.zeros(w.shape[:-1] + (3, 3))
    out[..., 0, 1] = -w[..., 2]
    out[..., 0, 2] = w[..., 1]
    out[..., 1, 0] = w[..., 2]
    out[..., 1, 2] = -w[..., 0]
    out[..., 2, 0] = -w[..., 1]
    out[..., 2, 1] = w[..., 0]
    return out


def vee(W: ArrayLike) -> F64:
    """Inverse of :func:`skew` (uses the antisymmetric part)."""
    W = _f64(W)
    return 0.5 * np.stack(
        [W[..., 2, 1] - W[..., 1, 2], W[..., 0, 2] - W[..., 2, 0], W[..., 1, 0] - W[..., 0, 1]],
        axis=-1,
    )


def _one_minus_cos_over_sq(a: F64) -> F64:
    """``(1 - cos a) / a^2`` in the half-angle form ``2 sin^2(a / 2) / a^2``.

    The direct form loses about ``eps / a^2`` to cancellation (relative ``2e-8`` just above
    the ``1e-4`` series switch); the half-angle form is accurate to rounding everywhere.
    """
    s = np.sin(0.5 * a)
    return 2.0 * s * s / (a * a)


def exp_so3(theta: ArrayLike) -> F64:
    """Rotation matrix ``Exp(theta)`` (Rodrigues), stable for small angles."""
    theta = _f64(theta)
    angle = np.linalg.norm(theta, axis=-1)[..., None, None]
    K = skew(theta)
    K2 = K @ K
    small = angle < 1e-4
    safe = np.where(small, 1.0, angle)
    a = np.where(small, 1.0 - angle**2 / 6.0, np.sin(safe) / safe)
    b = np.where(small, 0.5 - angle**2 / 24.0, _one_minus_cos_over_sq(safe))
    return np.eye(3) + a * K + b * K2


def _rot_to_quat(R: F64) -> F64:
    """Unit quaternion ``[w, x, y, z]`` with ``w >= 0`` (Shepperd's method)."""
    m00, m11, m22 = R[..., 0, 0], R[..., 1, 1], R[..., 2, 2]
    tr = m00 + m11 + m22
    cands = np.stack([tr, m00, m11, m22], axis=-1)
    k = np.argmax(cands, axis=-1)
    q = np.empty(R.shape[:-2] + (4,))
    # case 0: w largest
    s0 = np.sqrt(np.maximum(1.0 + tr, 1e-300)) * 2.0
    q0 = np.stack(
        [
            0.25 * s0,
            (R[..., 2, 1] - R[..., 1, 2]) / s0,
            (R[..., 0, 2] - R[..., 2, 0]) / s0,
            (R[..., 1, 0] - R[..., 0, 1]) / s0,
        ],
        axis=-1,
    )
    s1 = np.sqrt(np.maximum(1.0 + m00 - m11 - m22, 1e-300)) * 2.0
    q1 = np.stack(
        [
            (R[..., 2, 1] - R[..., 1, 2]) / s1,
            0.25 * s1,
            (R[..., 0, 1] + R[..., 1, 0]) / s1,
            (R[..., 0, 2] + R[..., 2, 0]) / s1,
        ],
        axis=-1,
    )
    s2 = np.sqrt(np.maximum(1.0 + m11 - m00 - m22, 1e-300)) * 2.0
    q2 = np.stack(
        [
            (R[..., 0, 2] - R[..., 2, 0]) / s2,
            (R[..., 0, 1] + R[..., 1, 0]) / s2,
            0.25 * s2,
            (R[..., 1, 2] + R[..., 2, 1]) / s2,
        ],
        axis=-1,
    )
    s3 = np.sqrt(np.maximum(1.0 + m22 - m00 - m11, 1e-300)) * 2.0
    q3 = np.stack(
        [
            (R[..., 1, 0] - R[..., 0, 1]) / s3,
            (R[..., 0, 2] + R[..., 2, 0]) / s3,
            (R[..., 1, 2] + R[..., 2, 1]) / s3,
            0.25 * s3,
        ],
        axis=-1,
    )
    allq = np.stack([q0, q1, q2, q3], axis=-2)
    q = np.take_along_axis(allq, k[..., None, None], axis=-2)[..., 0, :]
    q = q * np.where(q[..., :1] < 0.0, -1.0, 1.0)
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def log_so3(R: ArrayLike) -> F64:
    """Rotation vector ``theta = Log(R)`` with ``|theta| <= pi`` (quaternion based)."""
    R = _f64(R)
    q = _rot_to_quat(R)
    w = q[..., 0]
    v = q[..., 1:]
    n = np.linalg.norm(v, axis=-1)
    small = n < _SMALL
    safe_n = np.where(small, 1.0, n)
    angle = 2.0 * np.arctan2(n, w)
    # 2 * atan2(n, w) / n -> 2 / w as n -> 0 (w -> 1)
    scale = np.where(small, 2.0 / np.where(np.abs(w) < _SMALL, 1.0, w), angle / safe_n)
    return v * scale[..., None]


def left_jacobian_so3(theta: ArrayLike) -> F64:
    """Left Jacobian ``J_l(theta)`` of SO(3); also the ``V`` matrix of SE(3)."""
    theta = _f64(theta)
    angle = np.linalg.norm(theta, axis=-1)[..., None, None]
    K = skew(theta)
    small = angle < 1e-4
    safe = np.where(small, 1.0, angle)
    a = np.where(small, 0.5 - angle**2 / 24.0, _one_minus_cos_over_sq(safe))
    b = np.where(small, 1.0 / 6.0 - angle**2 / 120.0, (safe - np.sin(safe)) / safe**3)
    return np.eye(3) + a * K + b * (K @ K)


def left_jacobian_inv_so3(theta: ArrayLike) -> F64:
    """Inverse of :func:`left_jacobian_so3`."""
    theta = _f64(theta)
    angle = np.linalg.norm(theta, axis=-1)[..., None, None]
    K = skew(theta)
    small = angle < 1e-4
    safe = np.where(small, 1.0, angle)
    c = np.where(
        small,
        1.0 / 12.0 + angle**2 / 720.0,
        1.0 / safe**2 - (1.0 + np.cos(safe)) / (2.0 * safe * np.sin(safe)),
    )
    return np.eye(3) - 0.5 * K + c * (K @ K)


def exp_se3(xi: ArrayLike) -> F64:
    """Pose ``Exp(xi)`` for ``xi = [rho; theta]``."""
    xi = _f64(xi)
    rho, theta = xi[..., :3], xi[..., 3:]
    T = np.zeros(xi.shape[:-1] + (4, 4))
    T[..., :3, :3] = exp_so3(theta)
    T[..., :3, 3] = (left_jacobian_so3(theta) @ rho[..., None])[..., 0]
    T[..., 3, 3] = 1.0
    return T


def log_se3(T: ArrayLike) -> F64:
    """Twist ``xi = [rho; theta] = Log(T)``."""
    T = _f64(T)
    theta = log_so3(T[..., :3, :3])
    rho = (left_jacobian_inv_so3(theta) @ T[..., :3, 3, None])[..., 0]
    return np.concatenate([rho, theta], axis=-1)


def make_pose(R: ArrayLike, t: ArrayLike) -> F64:
    """Assemble a 4x4 pose from a rotation and a translation."""
    R = _f64(R)
    t = _f64(t)
    T = np.zeros(np.broadcast_shapes(R.shape[:-2], t.shape[:-1]) + (4, 4))
    T[..., :3, :3] = R
    T[..., :3, 3] = t
    T[..., 3, 3] = 1.0
    return T


def inv_se3(T: ArrayLike) -> F64:
    """Inverse pose, using the rotation transpose."""
    T = _f64(T)
    R = T[..., :3, :3]
    t = T[..., :3, 3]
    Rt = np.swapaxes(R, -1, -2)
    return make_pose(Rt, -(Rt @ t[..., None])[..., 0])


def transform_points(T: ArrayLike, p: ArrayLike) -> F64:
    """Apply ``T`` (``(..., 4, 4)``) to points ``p`` (``(..., 3)``)."""
    T = _f64(T)
    p = _f64(p)
    return (T[..., :3, :3] @ p[..., None])[..., 0] + T[..., :3, 3]


def adjoint_se3(T: ArrayLike) -> F64:
    """6x6 adjoint for ``[rho; theta]`` ordering: ``T Exp(xi) T^-1 = Exp(Ad_T xi)``."""
    T = _f64(T)
    R = T[..., :3, :3]
    t = T[..., :3, 3]
    Ad = np.zeros(T.shape[:-2] + (6, 6))
    Ad[..., :3, :3] = R
    Ad[..., :3, 3:] = skew(t) @ R
    Ad[..., 3:, 3:] = R
    return Ad


def perturb_right(T: ArrayLike, xi: ArrayLike) -> F64:
    """Right perturbation ``T @ Exp(xi)``."""
    return _f64(T) @ exp_se3(xi)


def sample_twists(cov: ArrayLike, n: int, rng: np.random.Generator) -> F64:
    """Draw ``n`` zero-mean Gaussian twists, ``(n, d)``, with ``d x d`` covariance ``cov``.

    ``cov`` must be symmetric positive semi-definite. The square-root factor comes from an
    eigendecomposition, so singular covariances are valid: a zero-variance axis, the all-zero
    covariance of a zero-noise run (README section 9 sanity tests) or a rank-deficient FK
    covariance (README section 5, "FK chain error"). Eigenvalues down to ``-1e-9`` times the
    largest one are treated as round-off and clipped to 0; a clearly indefinite or
    non-symmetric ``cov`` raises ``ValueError``.
    """
    cov = _f64(cov)
    if cov.ndim != 2 or cov.shape[0] != cov.shape[1]:
        raise ValueError(f"cov must be a square matrix, got shape {cov.shape}")
    if not np.all(np.isfinite(cov)):
        raise ValueError("cov must be finite")
    scale = float(np.abs(cov).max(initial=0.0))
    if not np.allclose(cov, cov.T, rtol=0.0, atol=1e-9 * scale):
        raise ValueError("cov must be symmetric")
    lam, V = np.linalg.eigh(0.5 * (cov + cov.T))
    if lam.size and lam.min() < -1e-9 * float(np.abs(lam).max()):
        raise ValueError(f"cov is not positive semi-definite (min eigenvalue {lam.min():.3g})")
    L = V * np.sqrt(np.clip(lam, 0.0, None))  # L @ L.T == cov
    return rng.standard_normal((n, cov.shape[0])) @ L.T


def rotation_angle(R: ArrayLike) -> F64:
    """Geodesic rotation angle in radians."""
    return np.linalg.norm(log_so3(R), axis=-1)
