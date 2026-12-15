"""Lossless 16-bit depth PNG with ``depth_scale_m`` (ADR-031) and 8-bit RGB PNG."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from dpt.platform.recorder.manifest import file_sha256
from dpt.platform.recorder.pngio import (
    depth_to_m,
    encode_png,
    read_color_png,
    read_depth_png,
    write_png_bytes,
)


@pytest.mark.parametrize("depth_scale_m", [1e-3, 1e-4])
def test_depth_png_round_trip_is_exact_and_scales_to_metres(
    tmp_path: Path, depth_scale_m: float
) -> None:
    rng = np.random.default_rng(1)
    raw = rng.integers(0, 65536, size=(48, 64), dtype=np.uint16)
    raw[0, :4] = [0, 1, 65534, 65535]
    png, sha = encode_png(raw, "depth")
    path = tmp_path / "000000.png"
    write_png_bytes(path, png)
    assert file_sha256(path) == sha
    back = read_depth_png(path)
    assert back.dtype == np.uint16 and np.array_equal(back, raw)
    metres = depth_to_m(back, depth_scale_m)
    valid = raw > 0
    np.testing.assert_allclose(metres[valid], raw[valid] * depth_scale_m, rtol=1e-6)
    assert np.isnan(metres[~valid]).all()
    # the raw unit is the camera's: the same PNG means 6.5535 m or 65.535 m, so the scale
    # travels with every frame (ADR-031)
    assert np.nanmax(metres) == pytest.approx(65535 * depth_scale_m, rel=1e-6)


def test_color_png_round_trip_keeps_rgb_order(tmp_path: Path) -> None:
    img = np.zeros((8, 10, 3), np.uint8)
    img[..., 0] = 200  # red
    img[2, 3] = (1, 2, 3)
    png, _ = encode_png(img, "color", compression=9)
    write_png_bytes(tmp_path / "c.png", png)
    back = read_color_png(tmp_path / "c.png")
    assert np.array_equal(back, img)


def test_png_writes_never_overwrite(tmp_path: Path) -> None:
    png, _ = encode_png(np.ones((2, 2), np.uint16), "depth")
    write_png_bytes(tmp_path / "x.png", png)
    with pytest.raises(FileExistsError):
        write_png_bytes(tmp_path / "x.png", png)


@pytest.mark.parametrize(
    ("data", "kind"),
    [
        (np.ones((4, 4), np.float32), "depth"),
        (np.ones((4, 4), np.uint8), "depth"),
        (np.ones((4, 4, 3), np.uint16), "color"),
        (np.ones((4, 4), np.uint8), "thermal"),
    ],
)
def test_encode_png_rejects_lossy_or_unknown_inputs(data: np.ndarray, kind: str) -> None:
    with pytest.raises(ValueError):
        encode_png(data, kind)


def test_reading_an_8_bit_png_as_depth_fails(tmp_path: Path) -> None:
    png, _ = encode_png(np.ones((4, 4), np.uint8), "infrared")
    write_png_bytes(tmp_path / "ir.png", png)
    with pytest.raises(ValueError):
        read_depth_png(tmp_path / "ir.png")
