"""Lossless PNG images of the sidecars (README section 5, "Recording format"; ADR-031).

Depth is canonical as raw ``uint16`` in device units plus the per-device ``depth_scale_m``,
stored as 16-bit PNG; metres are ``raw * depth_scale_m`` and raw 0 means "no depth". Colour
frames are stored as 8-bit RGB PNG until the LeRobot copy (MP4) exists (WP1); arrays in memory
are RGB, PNG files are standard RGB PNGs (OpenCV's BGR order is handled here).
"""

from __future__ import annotations

import hashlib
from pathlib import Path

import cv2
import numpy as np

from dpt.platform.capture.frame import depth_to_m

__all__ = [
    "encode_png",
    "write_png_bytes",
    "read_depth_png",
    "read_color_png",
    "depth_to_m",
]


def encode_png(data: np.ndarray, kind: str, compression: int = 1) -> tuple[bytes, str]:
    """Encode a frame losslessly; returns ``(png_bytes, sha256_hex)``.

    ``kind`` is ``"depth"`` (2-D ``uint16``), ``"color"`` (``(H, W, 3)`` RGB ``uint8``) or
    ``"infrared"`` (2-D ``uint8`` or ``uint16``). ``compression`` is zlib level 0-9 (1: fast).
    """
    a = np.asarray(data)
    if kind == "depth":
        if a.dtype != np.uint16 or a.ndim != 2:
            raise ValueError(f"depth must be 2-D uint16 raw device units, got {a.dtype} {a.shape}")
        img = a
    elif kind == "color":
        if a.dtype != np.uint8 or a.ndim != 3 or a.shape[2] != 3:
            raise ValueError(f"colour must be (H, W, 3) uint8 RGB, got {a.dtype} {a.shape}")
        img = np.ascontiguousarray(a[..., ::-1])  # RGB -> BGR for OpenCV
    elif kind == "infrared":
        if a.ndim != 2 or a.dtype not in (np.uint8, np.uint16):
            raise ValueError(f"infrared must be 2-D uint8/uint16, got {a.dtype} {a.shape}")
        img = a
    else:
        raise ValueError(f"unknown image kind {kind!r}")
    ok, buf = cv2.imencode(".png", img, [cv2.IMWRITE_PNG_COMPRESSION, int(compression)])
    if not ok:
        raise RuntimeError("PNG encoding failed")
    b = buf.tobytes()
    return b, hashlib.sha256(b).hexdigest()


def write_png_bytes(path: str | Path, png: bytes) -> None:
    """Write PNG bytes to a new file (refuses to overwrite)."""
    with open(path, "xb") as f:
        f.write(png)


def read_depth_png(path: str | Path) -> np.ndarray:
    """Raw depth (``uint16`` device units) from a 16-bit PNG."""
    img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if img is None:
        raise OSError(f"cannot read {path}")
    if img.dtype != np.uint16 or img.ndim != 2:
        raise ValueError(f"{path}: expected 16-bit single-channel PNG, got {img.dtype} {img.shape}")
    return img


def read_color_png(path: str | Path) -> np.ndarray:
    """RGB ``uint8`` ``(H, W, 3)`` from an 8-bit colour PNG."""
    img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if img is None:
        raise OSError(f"cannot read {path}")
    if img.dtype != np.uint8 or img.ndim != 3 or img.shape[2] != 3:
        raise ValueError(f"{path}: expected 8-bit RGB PNG, got {img.dtype} {img.shape}")
    return np.ascontiguousarray(img[..., ::-1])
