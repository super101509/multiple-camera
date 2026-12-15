"""Pinhole camera model for undistorted detections (README section 4).

Optical frames follow OpenCV: x right, y down, z forward. Pixel coordinates are
``u = fx * x / z + cx`` and ``v = fy * y / z + cy``.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

F64 = NDArray[np.float64]


@dataclass(frozen=True)
class PinholeCamera:
    """Intrinsics of an undistorted pinhole camera, in pixels."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_fov(cls, width: int, height: int, hfov_deg: float, vfov_deg: float) -> PinholeCamera:
        """Build intrinsics from image size and full fields of view (synthetic cameras).

        The principal point is ``(W / 2, H / 2)``: the centre of the image in the continuous
        convention (pixel edges at integers). In the OpenCV pixel-centre convention used by
        :meth:`in_image` the image centre is ``((W - 1) / 2, (H - 1) / 2)``, half a pixel up
        and left of it; the offset is immaterial for synthetic data, where predictions and
        detections share this model, and real intrinsics come from calibration.
        """
        fx = 0.5 * width / np.tan(0.5 * np.deg2rad(hfov_deg))
        fy = 0.5 * height / np.tan(0.5 * np.deg2rad(vfov_deg))
        return cls(float(fx), float(fy), 0.5 * width, 0.5 * height, int(width), int(height))

    @property
    def K(self) -> F64:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    def project(self, p: ArrayLike) -> F64:
        """Project points ``(..., 3)`` in the optical frame to pixels ``(..., 2)``."""
        p = np.asarray(p, dtype=np.float64)
        z = p[..., 2]
        return np.stack([self.fx * p[..., 0] / z + self.cx, self.fy * p[..., 1] / z + self.cy], -1)

    def jacobian(self, p: ArrayLike) -> F64:
        """``J_pi = d pi / d p`` as ``(..., 2, 3)``."""
        p = np.asarray(p, dtype=np.float64)
        x, y, z = p[..., 0], p[..., 1], p[..., 2]
        J = np.zeros(p.shape[:-1] + (2, 3))
        J[..., 0, 0] = self.fx / z
        J[..., 0, 2] = -self.fx * x / z**2
        J[..., 1, 1] = self.fy / z
        J[..., 1, 2] = -self.fy * y / z**2
        return J

    def jacobian_with_depth(self, p: ArrayLike) -> F64:
        """``H = [J_pi; e3^T]`` as ``(..., 3, 3)`` for an RGB-D innovation ``(u, v, z)``."""
        p = np.asarray(p, dtype=np.float64)
        H = np.zeros(p.shape[:-1] + (3, 3))
        H[..., :2, :] = self.jacobian(p)
        H[..., 2, 2] = 1.0
        return H

    def back_project(self, uv: ArrayLike, z: ArrayLike) -> F64:
        """Pixels ``(..., 2)`` and depths ``(...)`` to points ``(..., 3)``."""
        uv = np.asarray(uv, dtype=np.float64)
        z = np.asarray(z, dtype=np.float64)
        x = (uv[..., 0] - self.cx) / self.fx * z
        y = (uv[..., 1] - self.cy) / self.fy * z
        return np.stack([x, y, z], axis=-1)

    def in_image(self, uv: ArrayLike, margin: float = 0.0) -> NDArray[np.bool_]:
        """True where pixels lie inside the image with a margin in pixels."""
        uv = np.asarray(uv, dtype=np.float64)
        return (
            (uv[..., 0] >= margin)
            & (uv[..., 0] <= self.width - 1 - margin)
            & (uv[..., 1] >= margin)
            & (uv[..., 1] <= self.height - 1 - margin)
        )
