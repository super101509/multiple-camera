"""Device timestamps to the common timeline at mid-exposure (README section 5; ADR-027).

README section 5: "Frames use the SDK's device-derived global timestamp converted to
mid-exposure"; "host arrival is logged but never used when a device timestamp exists". This
module holds the pure conversions, so the SDK backends and the fakes share them.

What the SDK timestamp marks (the ``stamp_reference``):

* ``"readout_start"``: librealsense. ``rs2_get_frame_timestamp`` is in milliseconds
  (``rs_frame.h``); with metadata the D400 timestamp reader returns the UVC header timestamp
  (``ds-timestamp.cpp``), which is also the ``FRAME_TIMESTAMP`` metadata, "set by device clock
  when data readout and transmit commence. usec" (``rs_frame.h``), and the global-time reader
  maps that value to the host clock (``global_timestamp_reader.cpp``). ``SENSOR_TIMESTAMP`` is
  "the middle of sensor's exposure calculated by device. usec" (``rs_frame.h``); for RS4xx it is
  computed as ``FRAME_TIMESTAMP`` minus a payload offset that the source comments describe as
  ``Actual_Exposure / 2`` (``metadata-parser.h``, ``md_rs400_sensor_timestamp``). Hence the
  mid-exposure global time is ``t_sdk - (FRAME_TIMESTAMP - SENSOR_TIMESTAMP)``, both offsets in
  device-clock microseconds; without ``SENSOR_TIMESTAMP`` the fallback is ``t_sdk -
  ACTUAL_EXPOSURE / 2``. Sources read from librealsense ``master`` on 2026-12-15:
  https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h
  and ``src/ds/ds-timestamp.cpp``, ``src/global_timestamp_reader.cpp``,
  ``src/metadata-parser.h``, ``src/ds/d400/d400-device.cpp``. That the installed
  pyrealsense2 behaves the same on the D405 and the D435i is UNVERIFIED: the checks in
  :mod:`dpt.platform.capture.day5` test it on G0 day 5.
* ``"end_of_exposure"`` / ``"middle_of_exposure"`` / ``"start_of_exposure"``: Orbbec SDK v2.
  Its timestamp guide (https://github.com/orbbec/OrbbecSDK_v2/blob/main/docs/tutorial/timestamp.md,
  read 2026-12-15) says the global timestamp maps the frame timestamp to the host clock
  "without changing the instant it represents", which is the end of exposure on Gemini 330
  long-baseline devices, the middle on short-baseline devices, or the start when the
  intra-camera sync reference is set so. Which one the project's Gemini 336 uses is UNVERIFIED.

The device clock of the D400 family is "a 32-bit microsecond counter; it wraps every 2^32 us
(~71.6 minutes)" (comment in ``global_timestamp_reader.cpp``); differences of device-clock
values are folded with :func:`wrap_diff_us`.
"""

from __future__ import annotations

from typing import Literal

from dpt.platform.capture.clock import ClockSample

__all__ = [
    "DEVICE_CLOCK_WRAP_US",
    "StampReference",
    "STAMP_REFERENCES",
    "MidExposureMethod",
    "wrap_diff_us",
    "ms_to_ns",
    "us_to_ns",
    "to_mid_exposure_ns",
    "mono_for_realtime",
]

DEVICE_CLOCK_WRAP_US = 1 << 32  # librealsense global_timestamp_reader.cpp (master, 2026-12-15)

StampReference = Literal[
    "readout_start", "end_of_exposure", "middle_of_exposure", "start_of_exposure"
]
STAMP_REFERENCES: tuple[str, ...] = (
    "readout_start",
    "end_of_exposure",
    "middle_of_exposure",
    "start_of_exposure",
)

MidExposureMethod = Literal[
    "sensor_timestamp", "half_exposure", "as_stamped", "plus_half_exposure", "none"
]


def wrap_diff_us(a_us: int, b_us: int, modulus: int = DEVICE_CLOCK_WRAP_US) -> int:
    """Signed ``a - b`` of two device-clock readings, folded into ``[-modulus/2, modulus/2)``."""
    half = modulus // 2
    return (int(a_us) - int(b_us) + half) % modulus - half


def ms_to_ns(t_ms: float) -> int:
    """SDK milliseconds (float) to int64 ns, rounded (librealsense ``get_timestamp()``)."""
    return round(float(t_ms) * 1e6)


def us_to_ns(t_us: int) -> int:
    """Microseconds (int) to ns (Orbbec ``get_*_timestamp_us()``)."""
    return int(t_us) * 1000


def to_mid_exposure_ns(
    t_sdk_ns: int,
    reference: str,
    *,
    frame_timestamp_us: int | None = None,
    sensor_timestamp_us: int | None = None,
    actual_exposure_us: int | float | None = None,
) -> tuple[int | None, MidExposureMethod]:
    """Convert an SDK timestamp to mid-exposure on the same clock (README section 5).

    Args:
        t_sdk_ns: SDK timestamp in ns, already on the host clock (global time).
        reference: what ``t_sdk_ns`` marks, one of :data:`STAMP_REFERENCES`.
        frame_timestamp_us, sensor_timestamp_us: device-clock metadata (librealsense
            ``FRAME_TIMESTAMP`` and ``SENSOR_TIMESTAMP``), used for ``"readout_start"``.
        actual_exposure_us: exposure time in us (``ACTUAL_EXPOSURE``; unit UNVERIFIED for
            the D435i colour sensor and for Orbbec, see :mod:`dpt.platform.capture.day5`).

    Returns:
        ``(t_mid_ns, method)``; ``t_mid_ns`` is None (method ``"none"``) when the metadata the
        conversion needs are missing.
    """
    if reference not in STAMP_REFERENCES:
        raise ValueError(f"unknown stamp reference {reference!r}; expected {STAMP_REFERENCES}")
    t = int(t_sdk_ns)
    if reference == "middle_of_exposure":
        return t, "as_stamped"
    if reference == "readout_start":
        if frame_timestamp_us is not None and sensor_timestamp_us is not None:
            offset_us = wrap_diff_us(frame_timestamp_us, sensor_timestamp_us)
            return t - offset_us * 1000, "sensor_timestamp"
        if actual_exposure_us is not None:
            return t - round(float(actual_exposure_us) * 500.0), "half_exposure"
        return None, "none"
    if actual_exposure_us is None:
        return None, "none"
    half_ns = round(float(actual_exposure_us) * 500.0)
    if reference == "end_of_exposure":
        return t - half_ns, "half_exposure"
    return t + half_ns, "plus_half_exposure"  # start_of_exposure


def mono_for_realtime(t_ns: int, arrival: ClockSample) -> int:
    """``CLOCK_MONOTONIC`` instant of the REALTIME instant ``t_ns``, via the offset at arrival."""
    return int(t_ns) - arrival.offset_ns
