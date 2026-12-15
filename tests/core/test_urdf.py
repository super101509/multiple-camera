"""Tests of dpt.core.urdf: URDF parsing, batched FK and the body Jacobian (README section 4)."""

from __future__ import annotations

import threading
import urllib.request
import warnings
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dpt.core.se3 import exp_so3, inv_se3, log_se3, make_pose
from dpt.core.urdf import SerialChain, UrdfError, load_chain, parse_urdf, rpy_to_matrix

URDF = Path(__file__).resolve().parents[2] / "hardware" / "so101" / "so101_new_calib.urdf"
ARM = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")

# A small chain with every supported joint type, a fixed joint in the middle and a fixed tip.
TOY = """<?xml version="1.0"?>
<robot name="toy">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="l4"/>
  <link name="tip"/><link name="side"/>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="l1"/>
    <origin xyz="0.1 0 0.2" rpy="0.1 -0.2 0.3"/><axis xyz="0 0 1"/>
    <limit lower="-1.5" upper="1.5" effort="1" velocity="2"/>
  </joint>
  <joint name="j2" type="prismatic">
    <parent link="l1"/><child link="l2"/>
    <origin xyz="0 0.05 0" rpy="0 0.4 0"/><axis xyz="1 1 0"/>
    <limit lower="-0.1" upper="0.2" effort="1" velocity="1"/>
  </joint>
  <joint name="f1" type="fixed">
    <parent link="l2"/><child link="l3"/>
    <origin xyz="0.02 0 -0.03" rpy="0.5 0 -0.2"/>
  </joint>
  <joint name="j3" type="continuous">
    <parent link="l3"/><child link="l4"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="ftip" type="fixed">
    <parent link="l4"/><child link="tip"/>
    <origin xyz="0.07 -0.01 0.02" rpy="-0.3 0.2 1.0"/>
  </joint>
  <joint name="jside" type="revolute">
    <parent link="l1"/><child link="side"/>
    <axis xyz="1 0 0"/><limit lower="-1" upper="1"/>
  </joint>
</robot>
"""


@pytest.fixture
def rng() -> np.random.Generator:
    return np.random.default_rng(1234)


@pytest.fixture(scope="module")
def toy() -> SerialChain:
    return parse_urdf(TOY).chain("base", "tip")


@pytest.fixture(scope="module")
def so101() -> SerialChain:
    return load_chain(URDF, "base_link", "gripper_frame_link")


def _rot(axis: np.ndarray, angle: float) -> np.ndarray:
    return exp_so3(np.asarray(axis, dtype=np.float64) / np.linalg.norm(axis) * angle)


def _toy_fk_reference(q: np.ndarray) -> np.ndarray:
    """Hand-written composition of the TOY joints (origin @ motion, in URDF order)."""
    model = parse_urdf(TOY)
    j = model.joints
    T = j["j1"].origin @ make_pose(_rot([0, 0, 1], q[0]), np.zeros(3))
    a2 = np.array([1.0, 1.0, 0.0]) / np.sqrt(2.0)
    T = T @ j["j2"].origin @ make_pose(np.eye(3), a2 * q[1])
    T = T @ j["f1"].origin
    T = T @ j["j3"].origin @ make_pose(_rot([0, 1, 0], q[2]), np.zeros(3))
    return T @ j["ftip"].origin


def _fd_body_jacobian(chain: SerialChain, q: np.ndarray, h: float = 1e-6) -> np.ndarray:
    """Central differences of the right perturbation: log(T(q)^-1 T(q +- h e_i)) / 2h."""
    T0_inv = inv_se3(chain.fk(q))
    cols = []
    for i in range(chain.n_dof):
        e = np.zeros(chain.n_dof)
        e[i] = h
        xp = log_se3(T0_inv @ chain.fk(q + e))
        xm = log_se3(T0_inv @ chain.fk(q - e))
        cols.append((xp - xm) / (2.0 * h))
    return np.stack(cols, axis=-1)


def test_rpy_is_fixed_axis_xyz(rng: np.random.Generator) -> None:
    rpy = rng.uniform(-np.pi, np.pi, size=(50, 3))
    expected = Rotation.from_euler("xyz", rpy).as_matrix()  # extrinsic: Rz(y) Ry(p) Rx(r)
    np.testing.assert_allclose(rpy_to_matrix(rpy), expected, atol=1e-12)
    r, p, y = rpy[0]
    manual = _rot([0, 0, 1], y) @ _rot([0, 1, 0], p) @ _rot([1, 0, 0], r)
    np.testing.assert_allclose(rpy_to_matrix(rpy[0]), manual, atol=1e-12)


def test_parse_toy_chain(toy: SerialChain) -> None:
    model = parse_urdf(TOY)
    assert model.name == "toy"
    assert toy.joint_names == ("j1", "j2", "j3")
    assert [j.name for j in toy.joints] == ["j1", "j2", "f1", "j3", "ftip"]
    np.testing.assert_allclose(toy.lower, [-1.5, -0.1, -np.inf])
    np.testing.assert_allclose(toy.upper, [1.5, 0.2, np.inf])
    np.testing.assert_allclose(model.joints["j2"].axis, np.array([1.0, 1.0, 0.0]) / np.sqrt(2.0))
    np.testing.assert_allclose(model.joints["jside"].origin, np.eye(4))  # no <origin>
    assert model.joints["j1"].velocity == 2.0 and model.joints["j1"].effort == 1.0
    assert model.joint_to_child("base") is None


def test_toy_fk_matches_composition(toy: SerialChain, rng: np.random.Generator) -> None:
    q = rng.uniform([-1.5, -0.1, -4.0], [1.5, 0.2, 4.0], size=(20, 3))
    T = toy.fk(q)
    for qi, Ti in zip(q, T, strict=True):
        np.testing.assert_allclose(Ti, _toy_fk_reference(qi), atol=1e-12)
    # batching over several leading axes and a single configuration
    assert toy.fk(q.reshape(4, 5, 3)).shape == (4, 5, 4, 4)
    np.testing.assert_allclose(toy.fk(q[3]), T[3], atol=1e-14)


@pytest.mark.parametrize("name", ["toy", "so101"])
def test_body_jacobian_matches_finite_differences(
    name: str, toy: SerialChain, so101: SerialChain, rng: np.random.Generator
) -> None:
    chain = toy if name == "toy" else so101
    lo = np.where(np.isfinite(chain.lower), chain.lower, -np.pi)
    hi = np.where(np.isfinite(chain.upper), chain.upper, np.pi)
    q = rng.uniform(lo, hi, size=(25, chain.n_dof))
    T, J = chain.fk_and_body_jacobian(q)
    np.testing.assert_allclose(T, chain.fk(q), atol=1e-14)
    np.testing.assert_allclose(chain.body_jacobian(q), J, atol=1e-14)
    assert J.shape == (25, 6, chain.n_dof)
    for qi, Ji in zip(q, J, strict=True):
        np.testing.assert_allclose(Ji, _fd_body_jacobian(chain, qi), atol=1e-7)


def test_body_jacobian_first_order(so101: SerialChain, rng: np.random.Generator) -> None:
    """T(q + dq) ~ T(q) exp(J_b dq): the remainder shrinks quadratically."""
    from dpt.core.se3 import exp_se3

    q = rng.uniform(so101.lower, so101.upper)
    T, J = so101.fk_and_body_jacobian(q)
    d = rng.normal(size=5)
    errs = []
    for eps in (1e-2, 1e-3):
        pred = T @ exp_se3(J @ (eps * d))
        errs.append(np.abs(log_se3(inv_se3(pred) @ so101.fk(q + eps * d))).max())
    assert errs[1] < errs[0] / 50.0


def test_frames_and_axes_consistent(so101: SerialChain, rng: np.random.Generator) -> None:
    q = rng.uniform(so101.lower, so101.upper, size=(10, 5))
    T_tip, T_joints = so101.fk_frames(q)
    T2, axes, origins = so101.joint_axes(q)
    np.testing.assert_allclose(T_tip, so101.fk(q), atol=1e-14)
    np.testing.assert_allclose(T2, T_tip, atol=1e-14)
    assert T_joints.shape == (10, 5, 4, 4)
    np.testing.assert_allclose(origins, T_joints[..., :3, 3], atol=1e-14)
    local = np.stack([j.axis for j in so101.active])
    np.testing.assert_allclose(axes, np.einsum("nkij,kj->nki", T_joints[..., :3, :3], local))
    # moving joint i about its own axis does not move the frame origin of joint i
    e = np.zeros(5)
    e[2] = 0.3
    _, o2 = so101.fk_frames(q + e)
    np.testing.assert_allclose(o2[:, 2, :3, 3], origins[:, 2], atol=1e-12)


def test_so101_chain_from_pinned_urdf(so101: SerialChain) -> None:
    assert so101.joint_names == ARM
    np.testing.assert_allclose(so101.lower, [-1.91986, -1.74533, -1.69, -1.65806, -2.74385])
    np.testing.assert_allclose(so101.upper, [1.91986, 1.74533, 1.69, 1.65806, 2.84121])
    # q = 0 stretches the arm along +x_B (dpt.platform.so101 docstring)
    np.testing.assert_allclose(so101.fk(np.zeros(5))[:3, 3], [0.391, 0.0, 0.227], atol=2e-3)


def _import_ikpy_chain():  # pragma: no cover - depends on the optional cross-check package
    """Import ikpy.chain with ikpy 4.8's import-time analytics request turned into a no-op.

    ikpy's ``__init__`` starts a thread that requests a tracking pixel; the test replaces
    ``urllib.request.urlopen`` while the import runs and joins that thread before restoring.
    """
    real = urllib.request.urlopen
    urllib.request.urlopen = lambda *args, **kwargs: None  # type: ignore[assignment]
    try:
        module = pytest.importorskip("ikpy.chain")
        for t in threading.enumerate():
            target = getattr(t, "_target", None)
            if getattr(target, "__name__", "") == "_scarf_analytics":
                t.join(timeout=5.0)
    finally:
        urllib.request.urlopen = real  # type: ignore[assignment]
    return module


def test_fk_matches_ikpy(so101: SerialChain, rng: np.random.Generator) -> None:
    ikpy_chain = _import_ikpy_chain()
    with warnings.catch_warnings():
        # ikpy notes the (harmless) axis on the fixed gripper_frame_joint of the pinned URDF
        warnings.simplefilter("ignore", UserWarning)
        chain = ikpy_chain.Chain.from_urdf_file(
            str(URDF),
            base="base_link",
            tip="gripper_frame_link",
            active_links_mask=[0.0, True, True, True, True, True, 0.0],
        )
    assert len(chain.links) == 7
    q = rng.uniform(so101.lower, so101.upper, size=(100, 5))
    T = so101.fk(q)
    for qi, Ti in zip(q, T, strict=True):
        full = np.zeros(len(chain.links))
        full[1:6] = qi
        np.testing.assert_allclose(Ti, chain.forward_kinematics(full), atol=1e-12)


def test_limits_and_clip(so101: SerialChain) -> None:
    q = np.array([[0.0, 0.0, 0.0, 0.0, 0.0], [2.0, 0.0, 0.0, 0.0, -3.0]])
    np.testing.assert_array_equal(so101.within_limits(q), [True, False])
    c = so101.clip(q)
    assert so101.within_limits(c).all()
    np.testing.assert_allclose(c[1], [1.91986, 0.0, 0.0, 0.0, -2.74385])
    assert so101.within_limits(q[1], tol=1.0)


@pytest.mark.parametrize(
    ("xml", "match"),
    [
        (TOY.replace('type="continuous"', 'type="floating"'), "not supported"),
        (TOY.replace('<limit lower="-1" upper="1"/>', ""), "need a <limit>"),
        (TOY.replace('name="f1"', 'name="j1"'), "duplicate joint"),
        (TOY.replace('<child link="side"/>', '<child link="l2"/>'), "more than one parent"),
        (TOY.replace('<origin xyz="0 0 0.1" rpy="0 0 0"/>', '<origin xyz="0 0.1"/>'), "3 numbers"),
        ("<robot_model/>", "expected 'robot'"),
    ],
)
def test_parse_errors(xml: str, match: str) -> None:
    with pytest.raises(UrdfError, match=match):
        parse_urdf(xml)


def test_chain_errors(toy: SerialChain) -> None:
    model = parse_urdf(TOY)
    with pytest.raises(UrdfError, match="unknown link"):
        model.chain("base", "nope")
    with pytest.raises(UrdfError, match="not a descendant"):
        model.chain("side", "tip")
    with pytest.raises(ValueError, match="shape"):
        toy.fk(np.zeros(4))
