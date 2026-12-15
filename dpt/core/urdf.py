"""Minimal URDF reader and batched kinematics of a serial chain (README section 4).

Only the kinematic part of a URDF is read: joint origins, axes, types and limits.
Meshes, inertias and transmissions are ignored. The conventions are those of
README section 4, "Notation and frames":

* ``T_a_b`` (4x4 float64) maps points from frame b into frame a.
* Joint origins use the URDF fixed-axis roll-pitch-yaw convention,
  ``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``.
* The body Jacobian of the tip is ordered ``[v; omega]`` (translation first) and
  expressed in the tip frame, so that ``T(q + dq) ~ T(q) @ exp_se3(J_b(q) @ dq)``
  (right perturbation, as in ``dpt.core.se3``).

Everything is batched over leading axes: ``q`` has shape ``(..., n)``, poses
``(..., 4, 4)`` and Jacobians ``(..., 6, n)``.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.se3 import make_pose, skew

F64 = NDArray[np.float64]

JOINT_TYPES = ("revolute", "continuous", "prismatic", "fixed")
_MOVING = ("revolute", "continuous", "prismatic")


class UrdfError(ValueError):
    """Raised for URDF content this reader does not support or cannot resolve."""


def rpy_to_matrix(rpy: ArrayLike) -> F64:
    """Rotation of URDF fixed-axis angles ``(roll, pitch, yaw)``: ``Rz(yaw) Ry(pitch) Rx(roll)``."""
    rpy = np.asarray(rpy, dtype=np.float64)
    r, p, y = rpy[..., 0], rpy[..., 1], rpy[..., 2]
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    R = np.empty(rpy.shape[:-1] + (3, 3))
    R[..., 0, 0] = cy * cp
    R[..., 0, 1] = cy * sp * sr - sy * cr
    R[..., 0, 2] = cy * sp * cr + sy * sr
    R[..., 1, 0] = sy * cp
    R[..., 1, 1] = sy * sp * sr + cy * cr
    R[..., 1, 2] = sy * sp * cr - cy * sr
    R[..., 2, 0] = -sp
    R[..., 2, 1] = cp * sr
    R[..., 2, 2] = cp * cr
    return R


@dataclass(frozen=True)
class UrdfJoint:
    """One URDF joint.

    ``origin`` is ``T_parent_child`` at zero joint value; ``axis`` is a unit vector
    in the child (joint) frame. Limits are ``(-inf, inf)`` for continuous and fixed
    joints and for joints without a ``<limit>`` element.
    """

    name: str
    joint_type: str
    parent: str
    child: str
    origin: F64
    axis: F64
    lower: float = -np.inf
    upper: float = np.inf
    velocity: float | None = None
    effort: float | None = None

    @property
    def is_moving(self) -> bool:
        return self.joint_type in _MOVING


def _floats(text: str | None, n: int, default: Sequence[float]) -> F64:
    if text is None:
        return np.asarray(default, dtype=np.float64)
    vals = [float(t) for t in text.split()]
    if len(vals) != n:
        raise UrdfError(f"expected {n} numbers, got {text!r}")
    return np.asarray(vals, dtype=np.float64)


def _parse_joint(el: ET.Element) -> UrdfJoint:
    name = el.get("name")
    jtype = el.get("type")
    if name is None or jtype is None:
        raise UrdfError("joint without name or type")
    if jtype not in JOINT_TYPES:
        raise UrdfError(f"joint {name!r}: type {jtype!r} is not supported ({JOINT_TYPES})")
    parent_el, child_el = el.find("parent"), el.find("child")
    if parent_el is None or child_el is None:
        raise UrdfError(f"joint {name!r} lacks parent or child")
    origin_el = el.find("origin")
    xyz = _floats(None if origin_el is None else origin_el.get("xyz"), 3, (0.0, 0.0, 0.0))
    rpy = _floats(None if origin_el is None else origin_el.get("rpy"), 3, (0.0, 0.0, 0.0))
    axis_el = el.find("axis")
    axis = _floats(None if axis_el is None else axis_el.get("xyz"), 3, (1.0, 0.0, 0.0))
    norm = float(np.linalg.norm(axis))
    if jtype in _MOVING:
        if norm < 1e-12:
            raise UrdfError(f"joint {name!r}: zero axis")
        axis = axis / norm
    lower, upper, velocity, effort = -np.inf, np.inf, None, None
    limit_el = el.find("limit")
    if limit_el is not None:
        velocity = float(limit_el.get("velocity")) if limit_el.get("velocity") else None
        effort = float(limit_el.get("effort")) if limit_el.get("effort") else None
        if jtype in ("revolute", "prismatic"):
            lower = float(limit_el.get("lower", 0.0))
            upper = float(limit_el.get("upper", 0.0))
    if jtype in ("revolute", "prismatic") and limit_el is None:
        raise UrdfError(f"joint {name!r}: {jtype} joints need a <limit> element")
    return UrdfJoint(
        name=name,
        joint_type=jtype,
        parent=str(parent_el.get("link")),
        child=str(child_el.get("link")),
        origin=make_pose(rpy_to_matrix(rpy), xyz),
        axis=axis,
        lower=lower,
        upper=upper,
        velocity=velocity,
        effort=effort,
    )


@dataclass(frozen=True)
class UrdfModel:
    """Links and joints of a URDF (kinematics only)."""

    name: str
    links: tuple[str, ...]
    joints: dict[str, UrdfJoint] = field(repr=False)

    def joint_to_child(self, link: str) -> UrdfJoint | None:
        """The joint whose child is ``link`` (None for the root)."""
        for j in self.joints.values():
            if j.child == link:
                return j
        return None

    def chain(self, base: str, tip: str) -> SerialChain:
        """Serial chain of joints from link ``base`` to link ``tip``."""
        for link in (base, tip):
            if link not in self.links:
                raise UrdfError(f"unknown link {link!r}")
        path: list[UrdfJoint] = []
        link = tip
        while link != base:
            j = self.joint_to_child(link)
            if j is None:
                raise UrdfError(f"link {tip!r} is not a descendant of {base!r}")
            path.append(j)
            link = j.parent
        return SerialChain(base, tip, tuple(reversed(path)))


def parse_urdf(source: str | Path) -> UrdfModel:
    """Parse a URDF file path, or URDF XML text if ``source`` starts with ``<``."""
    text = source if isinstance(source, str) and source.lstrip().startswith("<") else None
    root = ET.fromstring(text) if text is not None else ET.parse(Path(source)).getroot()
    if root.tag != "robot":
        raise UrdfError(f"root element is {root.tag!r}, expected 'robot'")
    links = tuple(str(el.get("name")) for el in root.findall("link"))
    joints: dict[str, UrdfJoint] = {}
    for el in root.findall("joint"):
        j = _parse_joint(el)
        if j.name in joints:
            raise UrdfError(f"duplicate joint {j.name!r}")
        joints[j.name] = j
    children = [j.child for j in joints.values()]
    if len(children) != len(set(children)):
        raise UrdfError("a link has more than one parent joint")
    return UrdfModel(name=str(root.get("name")), links=links, joints=joints)


def load_chain(path: str | Path, base: str, tip: str) -> SerialChain:
    """Parse ``path`` and return the serial chain ``base -> tip``."""
    return parse_urdf(path).chain(base, tip)


class SerialChain:
    """Kinematics of the serial chain between two links of a URDF.

    The moving joints, in base-to-tip order, define ``q``; fixed joints are folded
    into constant transforms. ``fk(q)`` returns ``T_base_tip`` and
    ``body_jacobian(q)`` the 6 x n Jacobian of the tip twist ``[v; omega]`` in the
    tip frame for right perturbations (README section 4).
    """

    def __init__(self, base: str, tip: str, joints: Sequence[UrdfJoint]):
        self.base = base
        self.tip = tip
        self.joints: tuple[UrdfJoint, ...] = tuple(joints)
        self.active: tuple[UrdfJoint, ...] = tuple(j for j in self.joints if j.is_moving)
        # pre[i]: constant transform from the frame after active joint i-1 (or the base)
        # to the frame of active joint i at zero motion; post: after the last joint to tip.
        pre: list[F64] = []
        acc = np.eye(4)
        for j in self.joints:
            acc = acc @ j.origin
            if j.is_moving:
                pre.append(acc)
                acc = np.eye(4)
        n = len(pre)
        pre_arr = np.stack(pre) if pre else np.zeros((0, 4, 4))
        self._post = acc
        self._axes = np.stack([j.axis for j in self.active]) if n else np.zeros((0, 3))
        self._prismatic = np.array([j.joint_type == "prismatic" for j in self.active], dtype=bool)
        K = skew(self._axes)
        # pre_R @ Rot(axis, q) = A + sin(q) B + (1 - cos(q)) C (Rodrigues), A = pre_R.
        self._A = pre_arr[:, :3, :3]
        self._B = self._A @ K
        self._C = self._A @ K @ K
        self._tpre = pre_arr[:, :3, 3]
        self.lower = np.array([j.lower for j in self.active], dtype=np.float64)
        self.upper = np.array([j.upper for j in self.active], dtype=np.float64)

    @property
    def n_dof(self) -> int:
        return len(self.active)

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(j.name for j in self.active)

    def _check_q(self, q: ArrayLike) -> F64:
        q = np.asarray(q, dtype=np.float64)
        if q.shape[-1:] != (self.n_dof,):
            raise ValueError(f"q must have shape (..., {self.n_dof}), got {q.shape}")
        return q

    def _forward(self, q: ArrayLike, frames: bool) -> tuple[F64, F64, F64 | None, F64 | None]:
        """Flat forward pass: tip rotation (M,3,3), tip position (M,3) and, if ``frames``,
        the rotations (M,n,3,3) and origins (M,n,3) of the joint frames after their motion."""
        q = self._check_q(q).reshape(-1, self.n_dof)
        m = q.shape[0]
        s, c = np.sin(q), np.cos(q)
        R = np.broadcast_to(np.eye(3), (m, 3, 3))
        t = np.zeros((m, 3))
        Rs = np.empty((m, self.n_dof, 3, 3)) if frames else None
        ts = np.empty((m, self.n_dof, 3)) if frames else None
        for i in range(self.n_dof):
            t = t + R @ self._tpre[i]
            if self._prismatic[i]:
                R = R @ self._A[i]
                t = t + q[:, i, None] * (R @ self._axes[i])
            else:
                Rl = (
                    self._A[i]
                    + s[:, i, None, None] * self._B[i]
                    + (1.0 - c[:, i, None, None]) * self._C[i]
                )
                R = R @ Rl
            if frames:
                Rs[:, i] = R
                ts[:, i] = t
        t_tip = t + R @ self._post[:3, 3]
        return R @ self._post[:3, :3], t_tip, Rs, ts

    def fk(self, q: ArrayLike) -> F64:
        """Forward kinematics ``T_base_tip(q)``, ``(..., 4, 4)``."""
        q = self._check_q(q)
        R, t, _, _ = self._forward(q, frames=False)
        return make_pose(R, t).reshape(q.shape[:-1] + (4, 4))

    def fk_frames(self, q: ArrayLike) -> tuple[F64, F64]:
        """``(T_base_tip (..., 4, 4), T_base_joint (..., n, 4, 4))``.

        ``T_base_joint[..., i, :, :]`` is the frame of active joint i after its motion
        (its origin lies on the joint axis and the axis is constant in it).
        """
        q = self._check_q(q)
        R, t, Rs, ts = self._forward(q, frames=True)
        batch = q.shape[:-1]
        return (
            make_pose(R, t).reshape(batch + (4, 4)),
            make_pose(Rs, ts).reshape(batch + (self.n_dof, 4, 4)),
        )

    def joint_axes(self, q: ArrayLike) -> tuple[F64, F64, F64]:
        """``(T_base_tip, axes, origins)``: unit joint axes ``(..., n, 3)`` and points on them
        ``(..., n, 3)``, both in the base frame (the spatial screw axes at ``q``)."""
        q = self._check_q(q)
        R, t, Rs, ts = self._forward(q, frames=True)
        batch = q.shape[:-1]
        axes = (Rs @ self._axes[:, :, None])[..., 0]
        return (
            make_pose(R, t).reshape(batch + (4, 4)),
            axes.reshape(batch + (self.n_dof, 3)),
            ts.reshape(batch + (self.n_dof, 3)),
        )

    def fk_and_body_jacobian(self, q: ArrayLike) -> tuple[F64, F64]:
        """``(T_base_tip, J_b)`` with ``J_b`` of shape ``(..., 6, n)`` (see class docstring).

        Column i is ``Ad(T_tip_i) xi_i`` with ``xi_i = [0; a_i]`` (revolute) or ``[a_i; 0]``
        (prismatic); evaluated as ``R_tip^T [(o_i - p_tip) x w_i; w_i]`` from the spatial
        axes ``w_i`` through ``o_i``.
        """
        T, w, o = self.joint_axes(q)
        Rt = np.swapaxes(T[..., :3, :3], -1, -2)
        rev = ~self._prismatic
        v = np.where(rev[:, None], np.cross(o - T[..., None, :3, 3], w), w)
        om = np.where(rev[:, None], w, 0.0)
        J = np.empty(T.shape[:-2] + (6, self.n_dof))
        J[..., :3, :] = Rt @ np.swapaxes(v, -1, -2)
        J[..., 3:, :] = Rt @ np.swapaxes(om, -1, -2)
        return T, J

    def body_jacobian(self, q: ArrayLike) -> F64:
        """Body Jacobian ``J_b(q)``, ``(..., 6, n)``: ``T(q + dq) ~ T(q) exp_se3(J_b dq)``."""
        return self.fk_and_body_jacobian(q)[1]

    def within_limits(self, q: ArrayLike, tol: float = 0.0) -> NDArray[np.bool_]:
        """True where every joint lies in ``[lower - tol, upper + tol]``."""
        q = self._check_q(q)
        return np.all((q >= self.lower - tol) & (q <= self.upper + tol), axis=-1)

    def clip(self, q: ArrayLike) -> F64:
        """Clip ``q`` to the joint limits."""
        return np.clip(self._check_q(q), self.lower, self.upper)
