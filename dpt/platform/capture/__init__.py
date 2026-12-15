"""Capture layer (M0, WP0.6; README sections 4, 5 and 12): frames with per-frame metadata checks.

Modules:

* :mod:`~dpt.platform.capture.clock`: host ``CLOCK_REALTIME`` / ``CLOCK_MONOTONIC`` readings
  and a fake clock with injectable REALTIME steps;
* :mod:`~dpt.platform.capture.timing`: SDK timestamps to mid-exposure on the common timeline;
* :mod:`~dpt.platform.capture.frame`: the :class:`Frame` record, :class:`DeviceInfo`, the
  metadata support report and the :class:`Device` protocol;
* :mod:`~dpt.platform.capture.fake`: :class:`FakeDevice` with injectable faults;
* :mod:`~dpt.platform.capture.checks`: the README section 5 integrity checks and per-frame
  flags (frames without metadata are kept out of timing-critical use);
* :mod:`~dpt.platform.capture.realsense` (pyrealsense2) and
  :mod:`~dpt.platform.capture.orbbec` (pyorbbecsdk2, minimal): SDK backends; the SDK imports
  are guarded, so this package works without them;
* :mod:`~dpt.platform.capture.day5`: the G0 day-5 checks that turn each UNVERIFIED SDK
  assumption into a measurement on the real device.

Nothing here has run on a camera yet (README section 5: nothing has been bought or measured).
"""

from dpt.platform.capture.checks import (
    TIMING_CRITICAL_MASK,
    CheckReport,
    CheckResult,
    EpisodeChecks,
    FrameColumns,
    JointTimes,
    run_episode_checks,
)
from dpt.platform.capture.clock import Clock, ClockSample, FakeClock, SystemClock
from dpt.platform.capture.fake import FakeDevice, FakeFaults
from dpt.platform.capture.frame import (
    CAMERAS,
    STREAMS,
    BackendUnavailable,
    Device,
    DeviceInfo,
    EndOfStream,
    Frame,
    MetadataSupport,
    MetadataTally,
    StreamSpec,
    make_frame,
    parse_stream_spec,
)
from dpt.platform.capture.timing import to_mid_exposure_ns

__all__ = [
    "CAMERAS",
    "STREAMS",
    "TIMING_CRITICAL_MASK",
    "BackendUnavailable",
    "CheckReport",
    "CheckResult",
    "Clock",
    "ClockSample",
    "Device",
    "DeviceInfo",
    "EndOfStream",
    "EpisodeChecks",
    "FakeClock",
    "FakeDevice",
    "FakeFaults",
    "Frame",
    "FrameColumns",
    "JointTimes",
    "MetadataSupport",
    "MetadataTally",
    "StreamSpec",
    "SystemClock",
    "make_frame",
    "parse_stream_spec",
    "run_episode_checks",
    "to_mid_exposure_ns",
]
