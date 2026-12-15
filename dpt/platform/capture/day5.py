"""G0 day-5 capture checks: every UNVERIFIED SDK assumption becomes a check on the real device.

README section 9 (days 5-7): "capture verified (USB 3, per-frame metadata)"; README section 5:
per-frame metadata are "verified for the D405 and the G camera on the stock Ubuntu 24.04 kernel
on G0 day 5; if it is missing, the librealsense kernel patch or an RSUSB-backend build is used".
:data:`ASSUMPTIONS` lists what the backends assume about the SDKs and which check tests it;
:func:`analyse_day5` runs the checks on frames recorded from a device (pure, tested with the
fake device); :func:`run_realsense_day5` records those frames from a connected RealSense
(auto exposure, then fixed exposures) and is the procedure for day 5:

    python -m dpt.platform.capture.day5 --camera wrist --serial <serial> \
        --out dpt-data/sidecar/day5_wrist.json [--reference-distance-m 0.300]

``--reference-distance-m`` is the distance from the camera to a flat target filling the
central image region, measured independently (for example by ChArUco PnP); it checks the depth
scale. The Orbbec path records with auto exposure only (``--backend orbbec``).

Thresholds here are est. (not measured on this robot); the procedure has never run on hardware.
"""

from __future__ import annotations

import argparse
import json
import platform
import sys
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from dpt.platform.capture.checks import (
    CheckReport,
    CheckResult,
    check_metadata,
    check_monotonic,
    check_usb3,
)
from dpt.platform.capture.frame import DeviceInfo, Frame, StreamSpec, parse_stream_spec
from dpt.platform.capture.timing import wrap_diff_us

__all__ = [
    "Assumption",
    "ASSUMPTIONS",
    "ExposureSegment",
    "RS_COLOR_EXPOSURE_OPTION_UNIT_US",
    "exposure_option_unit_us",
    "exposure_option_value",
    "check_global_time_base",
    "check_sensor_offset_vs_exposure",
    "check_exposure_units",
    "check_frame_period",
    "check_domain_warmup",
    "check_arrival_latency",
    "check_depth_scale_reference",
    "check_depth_units_option",
    "check_global_time_enabled",
    "analyse_day5",
    "run_realsense_day5",
    "main",
]


@dataclass(frozen=True)
class Assumption:
    """An SDK behaviour the capture layer relies on, its source and the check that tests it."""

    id: str
    backend: str
    statement: str
    source: str
    check: str

    def to_dict(self) -> dict[str, str]:
        return {
            "id": self.id,
            "backend": self.backend,
            "statement": self.statement,
            "source": self.source,
            "check": self.check,
        }


_LRS = "librealsense master (read 2026-12-15)"
_OBG = "Orbbec timestamp guide (OrbbecSDK_v2 docs/tutorial/timestamp.md, read 2026-12-15)"

#: Every UNVERIFIED assumption of the RealSense (RS-*) and Orbbec (OB-*) backends.
ASSUMPTIONS: tuple[Assumption, ...] = (
    Assumption(
        "RS-A1",
        "realsense",
        "get_timestamp() in the global_time domain is the host-clock image of FRAME_TIMESTAMP "
        "(readout start), in ms",
        f"{_LRS}: rs_frame.h, ds-timestamp.cpp, global_timestamp_reader.cpp",
        "check_global_time_base",
    ),
    Assumption(
        "RS-A2",
        "realsense",
        "FRAME_TIMESTAMP - SENSOR_TIMESTAMP = ACTUAL_EXPOSURE / 2 (SENSOR_TIMESTAMP is "
        "mid-exposure), all in us, for the depth and the colour sensor",
        f"{_LRS}: rs_frame.h; metadata-parser.h md_rs400_sensor_timestamp",
        "check_sensor_offset_vs_exposure",
    ),
    Assumption(
        "RS-A3",
        "realsense",
        "the exposure option is in us on the stereo (depth) sensor and in 100 us units on a "
        "colour-only sensor (D435i RGB); with auto exposure off ACTUAL_EXPOSURE equals the "
        "option value read back (same unit)",
        f"{_LRS}: rs_frame.h says usec; ds-color-common.cpp registers the colour option as an "
        "unscaled UVC control; mf-uvc.cpp converts it to 100 us units",
        "check_exposure_units",
    ),
    Assumption(
        "RS-A4",
        "realsense",
        "FRAME_TIMESTAMP is a 32-bit microsecond device clock (wraps every 2^32 us)",
        f"{_LRS}: global_timestamp_reader.cpp comment",
        "check_frame_period",
    ),
    Assumption(
        "RS-A5",
        "realsense",
        "get_depth_scale() is metres per raw unit, equals the depth_units option and the "
        "per-frame get_units(); D405 default 1e-4 m",
        f"{_LRS}: d400-device.cpp",
        "check_depth_units_option, check_depth_scale_reference, check depth_scale",
    ),
    Assumption(
        "RS-A6",
        "realsense",
        "with global_time_enabled = 1 frames report global_time once the clock fit is ready; "
        "earlier frames report hardware_clock",
        f"{_LRS}: global_timestamp_reader.cpp",
        "check_global_time_enabled, check_domain_warmup",
    ),
    Assumption(
        "RS-A7",
        "realsense",
        "camera_info.usb_type_descriptor reads '3.x' when the camera enumerates as USB 3",
        "UNVERIFIED (pyrealsense2 camera_info)",
        "check_usb3",
    ),
    Assumption(
        "RS-A8",
        "realsense",
        "per-frame metadata are available on the stock Ubuntu 24.04 kernel",
        "README section 5 (to verify on G0 day 5)",
        "check_metadata",
    ),
    Assumption(
        "RS-A9",
        "realsense",
        "global timestamps are strictly increasing per stream (librealsense may hold the last "
        "value after a small backward step of its clock fit)",
        f"{_LRS}: global_timestamp_reader.cpp enforce_monotonicity",
        "check_monotonic",
    ),
    Assumption(
        "RS-A10",
        "realsense",
        "host arrival follows the mid-exposure global time by 0-100 ms (est.)",
        "consequence of RS-A1 and RS-A2",
        "check_arrival_latency",
    ),
    Assumption(
        "OB-A1",
        "orbbec",
        "get_global_timestamp_us() maps the frame timestamp to the host clock (same instant); "
        "0 means unavailable",
        _OBG,
        "check_domain_warmup (global_time share), check_arrival_latency",
    ),
    Assumption(
        "OB-A2",
        "orbbec",
        "the Gemini 336 (short baseline) frame timestamp marks the middle of exposure "
        "(long-baseline 336L: end of exposure)",
        _OBG,
        "intra_camera_sync_reference property readout; LED box M0.4-d (WP1)",
    ),
    Assumption(
        "OB-A3",
        "orbbec",
        "the SDK host clock is REALTIME (std::chrono::system_clock) by default",
        _OBG,
        "OrbbecDevice.start refuses any other clock type; check_arrival_latency",
    ),
    Assumption(
        "OB-A4",
        "orbbec",
        "DepthFrame.get_depth_scale() is millimetres per raw unit",
        "UNVERIFIED (pyorbbecsdk2 bindings)",
        "check_depth_scale_reference",
    ),
    Assumption(
        "OB-A5",
        "orbbec",
        "the EXPOSURE metadata is in microseconds",
        "UNVERIFIED (pyorbbecsdk2 bindings)",
        "manual exposure readout (not automated)",
    ),
    Assumption(
        "OB-A6",
        "orbbec",
        "DeviceInfo.get_connection_type() names the USB type, e.g. 'USB3.2'",
        "UNVERIFIED (pyorbbecsdk2 bindings)",
        "check_usb3",
    ),
    Assumption(
        "OB-A7",
        "orbbec",
        "Frame.get_index() is a per-stream frame counter that increments by one per frame",
        "UNVERIFIED (pyorbbecsdk2 bindings)",
        "counter_gaps in dpt.platform.capture.checks",
    ),
)


#: Unit of the ``exposure`` option of a colour-only RealSense sensor (the D435i RGB camera), in
#: us: the UVC "exposure time, absolute" unit. librealsense registers that option unscaled
#: (ds-color-common.cpp) and its Windows backend converts it to 100 us units (mf-uvc.cpp).
#: UNVERIFIED on the device (RS-A3); the stereo (depth) sensor's option is in us.
RS_COLOR_EXPOSURE_OPTION_UNIT_US: float = 100.0


def exposure_option_unit_us(stream_kinds: set[str] | frozenset[str]) -> float:
    """Unit in us of a RealSense sensor's ``exposure`` option, from the streams it delivers.

    A sensor that delivers colour only (the D435i RGB camera) has the UVC unit
    :data:`RS_COLOR_EXPOSURE_OPTION_UNIT_US`; any other sensor is in us: the stereo module of
    the D435i, and that of the D405, which also delivers the D405 colour stream (RS-A3,
    UNVERIFIED; README section 5 lists the cameras).
    """
    return RS_COLOR_EXPOSURE_OPTION_UNIT_US if set(stream_kinds) == {"color"} else 1.0


def exposure_option_value(exposure_us: float, unit_us: float, lo: float, hi: float) -> float:
    """Option value for an exposure time in us: rounded to the option unit, clamped to range."""
    return float(min(max(round(float(exposure_us) / unit_us), lo), hi))


@dataclass
class ExposureSegment:
    """Frames recorded at one exposure setting (``set_exposure_us`` None: auto exposure).

    ``option_values`` holds the ``exposure`` option value read back after the switch, per stream
    kind, in the unit of the sensor delivering that stream (RS-A3); empty when not recorded,
    in which case ACTUAL_EXPOSURE is compared with ``set_exposure_us``.
    """

    set_exposure_us: int | None
    frames: list[Frame] = field(default_factory=list)
    option_values: dict[str, float] = field(default_factory=dict)


def _arr(values: Sequence[int | None]) -> tuple[np.ndarray, np.ndarray]:
    valid = np.array([v is not None for v in values], dtype=bool)
    out = np.array([0 if v is None else int(v) for v in values], dtype=np.int64)
    return out, valid


def _wrap_diff(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    half = 1 << 31
    return (a - b + half) % (1 << 32) - half


def check_global_time_base(
    t_sdk_ns: Sequence[int | None],
    frame_timestamp_us: Sequence[int | None],
    sensor_timestamp_us: Sequence[int | None],
    scope: str = "",
    min_offset_change_us: float = 200.0,
    max_residual_us: float = 100.0,
) -> CheckResult:
    """RS-A1: the global timestamp follows FRAME_TIMESTAMP (readout start), not
    SENSOR_TIMESTAMP (mid-exposure).

    The two device stamps differ by ``exposure / 2``, so they can only be told apart where the
    exposure changes between consecutive frames: on those pairs (``|change of FRAME_TS -
    SENSOR_TS| >= min_offset_change_us``) the step of the global timestamp must match the step
    of FRAME_TIMESTAMP within ``max_residual_us`` and match it better than the step of
    SENSOR_TIMESTAMP. Inconclusive without exposure changes. Thresholds est.
    """
    t, vt = _arr(t_sdk_ns)
    f, vf = _arr(frame_timestamp_us)
    s, vs = _arr(sensor_timestamp_us)
    ok = vt & vf & vs
    pair = ok[1:] & ok[:-1]
    d_sdk = np.diff(t) / 1000.0
    d_frame = _wrap_diff(f[1:], f[:-1]).astype(np.float64)
    d_sensor = _wrap_diff(s[1:], s[:-1]).astype(np.float64)
    informative = pair & (np.abs(d_frame - d_sensor) >= min_offset_change_us)
    n = int(informative.sum())
    if n == 0:
        return CheckResult(
            "global_time_base",
            None,
            scope,
            None,
            max_residual_us,
            f"inconclusive: no exposure change of >= {2 * min_offset_change_us:.0f} us between "
            f"consecutive frames ({int(pair.sum())} pairs); vary the exposure",
        )
    r_frame = float(np.median(np.abs(d_sdk - d_frame)[informative]))
    r_sensor = float(np.median(np.abs(d_sdk - d_sensor)[informative]))
    detail = (
        f"{n} pairs with an exposure change: median |d(t_sdk) - d(FRAME_TS)| {r_frame:.1f} us, "
        f"|d(t_sdk) - d(SENSOR_TS)| {r_sensor:.1f} us"
    )
    passed = r_frame <= max_residual_us and r_frame < r_sensor
    return CheckResult("global_time_base", passed, scope, r_frame, max_residual_us, detail)


def check_sensor_offset_vs_exposure(
    frame_timestamp_us: Sequence[int | None],
    sensor_timestamp_us: Sequence[int | None],
    actual_exposure_us: Sequence[int | None],
    scope: str = "",
    tol: float = 0.1,
) -> CheckResult:
    """RS-A2: ``(FRAME_TS - SENSOR_TS) / (ACTUAL_EXPOSURE / 2)`` has median 1 within ``tol``
    (est. 10 %); the slope of the offset on exposure (expected 0.5) is reported when the
    exposure varies. A ratio near 100 or 0.01 means an exposure unit of 100 us (RS-A3)."""
    f, vf = _arr(frame_timestamp_us)
    s, vs = _arr(sensor_timestamp_us)
    e, ve = _arr(actual_exposure_us)
    ok = vf & vs & ve & (e > 0)
    if ok.sum() < 3:
        return CheckResult("sensor_offset_vs_exposure", None, scope, None, None, "no metadata")
    off = _wrap_diff(f, s)[ok].astype(np.float64)
    exp = e[ok].astype(np.float64)
    ratio = float(np.median(off / (exp / 2.0)))
    detail = f"median offset/(exposure/2) = {ratio:.3f}"
    if np.ptp(exp) > 0:
        slope = float(np.polyfit(exp, off, 1)[0])
        detail += f"; slope of offset on exposure {slope:.3f} (mid-exposure: 0.5)"
    return CheckResult(
        "sensor_offset_vs_exposure", abs(ratio - 1.0) <= tol, scope, ratio, f"1 +- {tol}", detail
    )


def check_exposure_units(
    option_value: float,
    actual_exposure_us: Sequence[int | None],
    scope: str = "",
    tol: float = 0.05,
) -> CheckResult:
    """RS-A3: with auto exposure off, ``ACTUAL_EXPOSURE`` equals the exposure option value
    (in the sensor's option unit, read back after setting it) within ``tol`` (est. 5 %)."""
    e, ve = _arr(actual_exposure_us)
    if not ve.any():
        return CheckResult("exposure_units", None, scope, None, None, "no ACTUAL_EXPOSURE")
    ratio = float(np.median(e[ve])) / float(option_value)
    return CheckResult(
        "exposure_units",
        abs(ratio - 1.0) <= tol,
        scope,
        ratio,
        f"1 +- {tol}",
        f"option value {option_value:g}, median metadata {np.median(e[ve]):.0f}",
    )


def check_frame_period(
    frame_timestamp_us: Sequence[int | None], fps: float, scope: str = "", tol: float = 0.01
) -> CheckResult:
    """RS-A4: median FRAME_TIMESTAMP step equals ``1e6 / fps`` us within ``tol`` (est. 1 %),
    differences folded at 2^32 us."""
    f, vf = _arr(frame_timestamp_us)
    pair = vf[1:] & vf[:-1]
    if pair.sum() < 3:
        return CheckResult("frame_period", None, scope, None, None, "no FRAME_TIMESTAMP")
    d = np.array(
        [wrap_diff_us(a, b) for a, b in zip(f[1:][pair], f[:-1][pair], strict=True)], float
    )
    med = float(np.median(d))
    expected = 1e6 / fps
    return CheckResult(
        "frame_period",
        abs(med / expected - 1.0) <= tol,
        scope,
        med,
        f"{expected:.1f} us +- {tol:.0%}",
        "",
    )


def check_domain_warmup(
    domains: Sequence[str], expected: str = "global_time", scope: str = ""
) -> CheckResult:
    """RS-A6 / OB-A1: frames reach the expected domain and never leave it; the value is the
    number of warm-up frames before the first one in the expected domain."""
    d = list(domains)
    if expected not in d:
        return CheckResult("domain_warmup", False, scope, len(d), expected, "never reached")
    first = d.index(expected)
    later_bad = sum(x != expected for x in d[first:])
    return CheckResult(
        "domain_warmup",
        later_bad == 0,
        scope,
        first,
        expected,
        f"{first} warm-up frames; {later_bad} later frames left {expected}",
    )


def check_arrival_latency(
    t_arrival_ns: Sequence[int],
    t_ns: Sequence[int],
    scope: str = "",
    max_ns: int = 100_000_000,
) -> CheckResult:
    """RS-A10 / OB-A3: ``0 < arrival - t_ns <= max_ns`` (est. 100 ms) for every frame."""
    lat = np.asarray(t_arrival_ns, dtype=np.int64) - np.asarray(t_ns, dtype=np.int64)
    if lat.size == 0:
        return CheckResult("arrival_latency", None, scope, None, None, "no frames")
    bad = (lat <= 0) | (lat > max_ns)
    return CheckResult(
        "arrival_latency",
        not bad.any(),
        scope,
        float(np.median(lat)),
        f"(0, {max_ns}] ns",
        f"median {np.median(lat) / 1e6:.2f} ms, min {lat.min() / 1e6:.2f}, "
        f"max {lat.max() / 1e6:.2f}",
        flagged=bad,
    )


def check_depth_scale_reference(
    depth_raw: np.ndarray,
    depth_scale_m: float,
    reference_m: float,
    scope: str = "",
    tol: float = 0.02,
    roi_frac: float = 0.2,
) -> CheckResult:
    """RS-A5 / OB-A4: the median depth of the central ROI times the depth scale matches an
    independently measured distance to a flat target within ``tol`` (est. 2 %)."""
    h, w = depth_raw.shape
    dh, dw = max(int(h * roi_frac / 2), 1), max(int(w * roi_frac / 2), 1)
    roi = depth_raw[h // 2 - dh : h // 2 + dh, w // 2 - dw : w // 2 + dw]
    valid = roi[roi > 0]
    if valid.size == 0:
        return CheckResult("depth_scale_reference", None, scope, None, None, "no valid depth")
    z = float(np.median(valid)) * depth_scale_m
    return CheckResult(
        "depth_scale_reference",
        abs(z / reference_m - 1.0) <= tol,
        scope,
        z,
        f"{reference_m} m +- {tol:.0%}",
        f"median ROI depth {z:.4f} m with depth_scale_m {depth_scale_m:g}",
    )


def check_depth_units_option(
    depth_scale_m: float | None, depth_units_option: float | None, scope: str = ""
) -> CheckResult:
    """RS-A5: ``get_depth_scale()`` equals the ``depth_units`` option."""
    if depth_scale_m is None or depth_units_option is None:
        return CheckResult("depth_units_option", None, scope, None, None, "not readable")
    ok = bool(np.isclose(depth_scale_m, depth_units_option, rtol=1e-6, atol=0.0))
    return CheckResult(
        "depth_units_option",
        ok,
        scope,
        depth_scale_m,
        depth_units_option,
        "get_depth_scale() vs depth_units option",
    )


def check_global_time_enabled(readback: Mapping[str, float | None], scope: str = "") -> CheckResult:
    """RS-A6: every sensor with the ``global_time_enabled`` option reads back 1."""
    have = {k: v for k, v in readback.items() if v is not None}
    if not have:
        return CheckResult("global_time_enabled", False, scope, None, 1, "no sensor has it")
    off = [k for k, v in have.items() if v != 1.0]
    return CheckResult(
        "global_time_enabled", not off, scope, len(have), 1, f"off on {off}" if off else ""
    )


def analyse_day5(
    segments: Sequence[ExposureSegment],
    info: DeviceInfo,
    *,
    reference_distance_m: float | None = None,
) -> CheckReport:
    """Run the day-5 checks on recorded segments of one device (see :data:`ASSUMPTIONS`)."""
    rep = CheckReport()
    cam = info.camera
    rep.results.append(check_usb3(info.usb_descriptor, cam))
    if info.backend == "realsense":
        rep.results.append(
            check_global_time_enabled(info.extra.get("global_time_enabled", {}), cam)
        )
        rep.results.append(
            check_depth_units_option(info.depth_scale_m, info.extra.get("depth_units_option"), cam)
        )
    frames = [f for seg in segments for f in seg.frames]
    fps = {s.kind: s.fps for s in info.streams}
    for stream in sorted({f.stream for f in frames}):
        scope = f"{cam}/{stream}"
        fs = [f for f in frames if f.stream == stream]
        rep.results.append(check_metadata([bool(f.metadata_missing) for f in fs], scope))
        rep.results.append(
            check_domain_warmup([f.timestamp_domain for f in fs], info.expected_domain, scope)
        )
        dev = [f for f in fs if f.has_device_time]
        rep.results.append(check_monotonic([f.t_ns for f in dev], scope))
        rep.results.append(
            check_arrival_latency([f.t_arrival_ns for f in dev], [f.t_ns for f in dev], scope)
        )
        if info.stamp_reference == "readout_start":
            rep.results.append(
                check_global_time_base(
                    [f.t_sdk_ns if f.timestamp_domain == "global_time" else None for f in fs],
                    [f.frame_timestamp_us for f in fs],
                    [f.sensor_timestamp_us for f in fs],
                    scope,
                )
            )
            rep.results.append(
                check_sensor_offset_vs_exposure(
                    [f.frame_timestamp_us for f in fs],
                    [f.sensor_timestamp_us for f in fs],
                    [f.actual_exposure_us for f in fs],
                    scope,
                )
            )
        if stream in fps:
            rep.results.append(
                check_frame_period([f.frame_timestamp_us for f in fs], fps[stream], scope)
            )
        for seg in segments:
            if seg.set_exposure_us is None:
                continue
            sf = [f for f in seg.frames if f.stream == stream]
            if sf:
                r = check_exposure_units(
                    seg.option_values.get(stream, float(seg.set_exposure_us)),
                    [f.actual_exposure_us for f in sf],
                    f"{scope}@{seg.set_exposure_us}",
                )
                rep.results.append(r)
        if stream == "depth" and reference_distance_m is not None:
            last = next((f for f in reversed(fs) if f.data is not None), None)
            if last is not None and last.depth_scale_m is not None:
                rep.results.append(
                    check_depth_scale_reference(
                        last.data, last.depth_scale_m, reference_distance_m, scope
                    )
                )
    return rep


def _collect_schedule(
    device: Any,
    schedule: Sequence[tuple[int | None, float]],
    apply: Any = None,
    settle_s: float = 0.5,
) -> list[ExposureSegment]:
    """Iterate the device once, switching exposure settings at the segment boundaries.

    ``schedule`` holds ``(set_exposure_us or None, seconds)``; ``apply(setting)`` changes the
    device (None: auto exposure) and may return the option values read back per stream kind,
    kept in :attr:`ExposureSegment.option_values`. Frames from the first ``settle_s`` of a
    segment are dropped.
    """
    segments = [ExposureSegment(e) for e, _ in schedule]
    if not schedule:
        return segments

    def switch(k: int) -> None:
        if apply is not None:
            applied = apply(schedule[k][0])
            if applied:
                segments[k].option_values.update(applied)

    i = 0
    switch(0)
    t0 = time.monotonic()
    for f in device.frames():
        now = time.monotonic()
        while i < len(schedule) and now - t0 >= settle_s + schedule[i][1]:
            i += 1
            if i < len(schedule):
                switch(i)
                t0 = now
        if i >= len(schedule):
            break
        if now - t0 >= settle_s:
            segments[i].frames.append(f)
    return segments


def run_realsense_day5(
    camera: str,
    *,
    serial: str | None = None,
    streams: Sequence[StreamSpec] = (
        StreamSpec("color", 848, 480, 30),
        StreamSpec("depth", 848, 480, 30),
    ),
    seconds_auto: float = 5.0,
    manual_exposures_us: Sequence[int] = (2000, 8000, 2000, 8000),
    seconds_per_exposure: float = 2.0,
    reference_distance_m: float | None = None,
) -> tuple[CheckReport, DeviceInfo, list[ExposureSegment]]:
    """Record from a connected RealSense and run :func:`analyse_day5` (hardware only).

    Segments: auto exposure, then each manual exposure time (us) on every sensor that has the
    ``exposure`` option (frames from the first 0.5 s of each segment are discarded); auto
    exposure is restored at the end. Alternating exposures give several segment boundaries,
    the frame pairs on which RS-A1 is decided (:func:`check_global_time_base`). Each time is
    converted to the sensor's option unit (:func:`exposure_option_unit_us`: 100 us on the
    D435i colour sensor, so 2000 us is option value 20 there, not 0.2 s), and the value read
    back is kept per segment and stream for RS-A3; each sensor's option range is recorded in
    ``info.extra["exposure_option"]``. Never run in CI; UNVERIFIED until it has run once on
    the D405 and the D435i.
    """
    from dpt.platform.capture.realsense import RealSenseDevice, require_realsense

    rs = require_realsense()
    kinds = {rs.stream.color: "color", rs.stream.depth: "depth", rs.stream.infrared: "infrared"}
    dev = RealSenseDevice(camera, serial=serial, streams=streams)
    dev.start()
    try:
        sensors: list[tuple[Any, float, frozenset[str]]] = []
        options: dict[str, dict[str, Any]] = {}
        for s in dev.sdk_device().query_sensors():
            if not (s.supports(rs.option.exposure) and s.supports(rs.option.enable_auto_exposure)):
                continue
            sk = frozenset(
                kinds[p.stream_type()] for p in s.get_stream_profiles() if p.stream_type() in kinds
            )
            unit_us = exposure_option_unit_us(sk)
            sensors.append((s, unit_us, sk))
            rng = s.get_option_range(rs.option.exposure)
            name = str(s.get_info(rs.camera_info.name)) if s.supports(rs.camera_info.name) else ""
            options[name or f"sensor{len(options)}"] = {
                "streams": sorted(sk),
                "unit_us_assumed": unit_us,
                "min": float(rng.min),
                "max": float(rng.max),
                "step": float(rng.step),
                "default": float(rng.default),
            }

        def apply(setting: int | None) -> dict[str, float]:
            applied: dict[str, float] = {}
            for s, unit_us, sk in sensors:
                if setting is None:
                    s.set_option(rs.option.enable_auto_exposure, 1.0)
                    continue
                s.set_option(rs.option.enable_auto_exposure, 0.0)
                rng = s.get_option_range(rs.option.exposure)
                value = exposure_option_value(setting, unit_us, float(rng.min), float(rng.max))
                s.set_option(rs.option.exposure, value)
                readback = float(s.get_option(rs.option.exposure))
                applied.update(dict.fromkeys(sk, readback))
            return applied

        schedule = [(None, seconds_auto)] + [
            (int(e), seconds_per_exposure) for e in manual_exposures_us
        ]
        segments = _collect_schedule(dev, schedule, apply)
        apply(None)
    finally:
        dev.stop()
    info = dev.info()
    info.extra["exposure_option"] = options
    report = analyse_day5(segments, info, reference_distance_m=reference_distance_m)
    return report, info, segments


def _run_orbbec(
    camera: str, serial: str | None, streams: Sequence[StreamSpec], seconds: float
) -> tuple[CheckReport, DeviceInfo, list[ExposureSegment]]:
    from dpt.platform.capture.orbbec import OrbbecDevice

    dev = OrbbecDevice(camera, serial=serial, streams=streams)
    dev.start()
    try:
        segments = _collect_schedule(dev, [(None, seconds)])
    finally:
        dev.stop()
    info = dev.info()
    return analyse_day5(segments, info), info, segments


def main(argv: Sequence[str] | None = None) -> int:
    """CLI of the day-5 procedure; exit 0 if every gating check passed, else 1."""
    p = argparse.ArgumentParser(prog="python -m dpt.platform.capture.day5", description=__doc__)
    p.add_argument("--camera", choices=("global", "wrist"), required=True)
    p.add_argument("--backend", choices=("realsense", "orbbec"), default="realsense")
    p.add_argument("--serial", default=None)
    p.add_argument("--color", default="848x480@30", help="colour stream WxH@FPS")
    p.add_argument("--depth", default="848x480@30", help="depth stream WxH@FPS")
    p.add_argument("--seconds", type=float, default=5.0)
    p.add_argument(
        "--exposures-us",
        default="2000,8000,2000,8000",
        help="manual exposure times in us (RealSense), converted to each sensor's option unit",
    )
    p.add_argument("--reference-distance-m", type=float, default=None)
    p.add_argument("--out", type=Path, default=None, help="write the JSON report here")
    a = p.parse_args(argv)
    streams = (parse_stream_spec("color", a.color), parse_stream_spec("depth", a.depth))
    if a.backend == "realsense":
        exposures = tuple(int(x) for x in a.exposures_us.split(",") if x.strip())
        report, info, segments = run_realsense_day5(
            a.camera,
            serial=a.serial,
            streams=streams,
            seconds_auto=a.seconds,
            manual_exposures_us=exposures,
            reference_distance_m=a.reference_distance_m,
        )
    else:
        report, info, segments = _run_orbbec(a.camera, a.serial, streams, a.seconds)
    for line in report.summary_lines():
        print(line)
    doc = {
        "schema": "dpt.capture.day5",
        "schema_version": 1,
        "host": {"system": platform.system(), "kernel": platform.release()},
        "device": info.to_dict(),
        "segments": [
            {
                "set_exposure_us": s.set_exposure_us,
                "option_values": dict(s.option_values),
                "n_frames": len(s.frames),
            }
            for s in segments
        ],
        "assumptions": [x.to_dict() for x in ASSUMPTIONS if x.backend == info.backend],
        "report": report.to_dict(),
    }
    if a.out is not None:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(doc, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        print(f"wrote {a.out}")
    return 0 if report.passed else 1


if __name__ == "__main__":
    sys.exit(main())
