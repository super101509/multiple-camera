"""Shared helpers for the capture and recorder tests (fake devices only, no hardware)."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from dpt.platform.capture.checks import FrameColumns, JointTimes
from dpt.platform.capture.frame import Device, Frame
from dpt.platform.recorder.joints import JointReader, JointSample


def collect(dev: Device) -> list[Frame]:
    """Start a finite device, drain it and stop it."""
    dev.start()
    try:
        return list(dev.frames())
    finally:
        dev.stop()


def read_all(reader: JointReader, n: int) -> list[JointSample]:
    reader.connect()
    try:
        return [reader.read() for _ in range(n)]
    finally:
        reader.disconnect()


def columns(frames: Sequence[Frame]) -> FrameColumns:
    return FrameColumns.from_frames(list(frames))


def joint_times(samples: Sequence[JointSample]) -> JointTimes:
    def col(name: str) -> np.ndarray:
        return np.array([getattr(s, name) for s in samples], dtype=np.int64)

    return JointTimes(
        col("t_request_ns"),
        col("t_response_ns"),
        col("t_request_mono_ns"),
        col("t_response_mono_ns"),
    )
