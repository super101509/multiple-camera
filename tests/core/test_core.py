import numpy as np
import pytest

from dpt.core import se3
from dpt.core.camera import PinholeCamera
from dpt.core.stats import chi2_gate, chi2_mean_band, mahalanobis_sq, wilson_interval


@pytest.fixture
def rng():
    return np.random.default_rng(1234)


def random_twists(rng, n, scale=1.0):
    """Random twists whose rotation angle stays below pi (where Log is unique)."""
    xi = rng.normal(size=(n, 6))
    th = xi[:, 3:] * scale
    norm = np.linalg.norm(th, axis=1, keepdims=True)
    xi[:, 3:] = np.where(norm > 3.0, th * (3.0 / norm), th)
    return xi


def test_exp_log_so3_round_trip(rng):
    theta = rng.normal(size=(500, 3))
    theta *= (rng.uniform(0, np.pi - 1e-3, size=500) / np.linalg.norm(theta, axis=1))[:, None]
    R = se3.exp_so3(theta)
    np.testing.assert_allclose(
        R @ np.swapaxes(R, -1, -2), np.broadcast_to(np.eye(3), R.shape), atol=1e-12
    )
    np.testing.assert_allclose(np.linalg.det(R), 1.0, atol=1e-12)
    np.testing.assert_allclose(se3.log_so3(R), theta, atol=1e-9)


def test_small_angles(rng):
    theta = rng.normal(size=(100, 3)) * 1e-9
    np.testing.assert_allclose(se3.log_so3(se3.exp_so3(theta)), theta, atol=1e-15)
    xi = rng.normal(size=(100, 6)) * 1e-9
    np.testing.assert_allclose(se3.log_se3(se3.exp_se3(xi)), xi, atol=1e-15)


def test_exp_log_se3_round_trip(rng):
    xi = random_twists(rng, 500, scale=0.8)
    T = se3.exp_se3(xi)
    np.testing.assert_allclose(se3.log_se3(T), xi, atol=1e-9)
    np.testing.assert_allclose(se3.exp_se3(se3.log_se3(T)), T, atol=1e-12)


def test_translation_first_ordering():
    T = se3.exp_se3([0.1, 0.2, 0.3, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(T[:3, 3], [0.1, 0.2, 0.3])
    np.testing.assert_allclose(T[:3, :3], np.eye(3))


def test_inverse_and_chain(rng):
    T = se3.exp_se3(random_twists(rng, 50))
    np.testing.assert_allclose(T @ se3.inv_se3(T), np.broadcast_to(np.eye(4), T.shape), atol=1e-12)
    p = rng.normal(size=(50, 3))
    np.testing.assert_allclose(
        se3.transform_points(se3.inv_se3(T), se3.transform_points(T, p)), p, atol=1e-12
    )


def test_adjoint_identity(rng):
    T = se3.exp_se3(random_twists(rng, 50))
    xi = random_twists(rng, 50, scale=0.5) * 0.3
    lhs = T @ se3.exp_se3(xi) @ se3.inv_se3(T)
    rhs = se3.exp_se3((se3.adjoint_se3(T) @ xi[..., None])[..., 0])
    np.testing.assert_allclose(lhs, rhs, atol=1e-10)


def test_right_perturbation_first_order(rng):
    """README M2: Exp(-xi) p ~ p - rho + [p]x theta."""
    p = rng.normal(size=3)
    xi = rng.normal(size=6) * 1e-6
    exact = se3.transform_points(se3.exp_se3(-xi), p)
    approx = p - xi[:3] + np.cross(p, xi[3:])
    np.testing.assert_allclose(exact, approx, atol=1e-11)


def test_left_jacobian_inverse(rng):
    theta = rng.normal(size=(100, 3))
    J = se3.left_jacobian_so3(theta)
    Jinv = se3.left_jacobian_inv_so3(theta)
    np.testing.assert_allclose(J @ Jinv, np.broadcast_to(np.eye(3), J.shape), atol=1e-10)


def test_camera_projection_and_jacobian(rng):
    cam = PinholeCamera.from_fov(848, 480, 87.0, 58.0)
    assert cam.fx == pytest.approx(447.0, abs=1.0)  # README section 5: f ~ 447 px
    p = np.column_stack(
        [rng.uniform(-0.1, 0.1, 200), rng.uniform(-0.1, 0.1, 200), rng.uniform(0.1, 0.5, 200)]
    )
    J = cam.jacobian(p)
    eps = 1e-7
    for k in range(3):
        dp = np.zeros(3)
        dp[k] = eps
        fd = (cam.project(p + dp) - cam.project(p - dp)) / (2 * eps)
        np.testing.assert_allclose(J[:, :, k], fd, rtol=1e-6, atol=1e-6)
    uv = cam.project(p)
    np.testing.assert_allclose(cam.back_project(uv, p[:, 2]), p, atol=1e-12)


def test_wilson_and_gates():
    p, lo, hi = wilson_interval(500, 20000)
    assert p == pytest.approx(0.025)
    # README section 9: half-width about +-0.22 points at 2.5 % with 20,000 draws
    assert (hi - lo) / 2 == pytest.approx(0.0022, abs=0.0001)
    assert chi2_gate(2) == pytest.approx(11.62, abs=0.01)
    assert chi2_gate(3) == pytest.approx(13.93, abs=0.01)
    lo2, hi2 = chi2_mean_band(2, 100)
    assert (lo2, hi2) == pytest.approx((1.63, 2.41), abs=0.01)
    lo3, hi3 = chi2_mean_band(3, 100)
    assert (lo3, hi3) == pytest.approx((2.54, 3.50), abs=0.01)
    lo20, hi20 = chi2_mean_band(2, 20)
    assert (lo20, hi20) == pytest.approx((1.22, 2.97), abs=0.01)  # README G0 inflation screen


def test_mahalanobis(rng):
    A = rng.normal(size=(10, 3, 3))
    S = A @ np.swapaxes(A, -1, -2) + 0.1 * np.eye(3)
    nu = rng.normal(size=(10, 3))
    ref = np.array([n @ np.linalg.inv(s) @ n for n, s in zip(nu, S, strict=True)])
    np.testing.assert_allclose(mahalanobis_sq(nu, S), ref, rtol=1e-10)
