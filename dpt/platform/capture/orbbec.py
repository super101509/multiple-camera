"""Orbbec backend on pyorbbecsdk2 (the G alternative, Gemini 336; README section 5). Minimal.

Nothing here has run on an Orbbec device: every SDK call is UNVERIFIED. The call names and
signatures were read from the installed bindings (``import pyorbbecsdk``, SDK 2.x); the timing
semantics come from the Orbbec timestamp guide
(https://github.com/orbbec/OrbbecSDK_v2/blob/main/docs/tutorial/timestamp.md, read 2026-12-15):

* ``get_timestamp_us()`` is the frame (device) timestamp, or a host fallback on devices without
  device timestamps; ``get_system_timestamp_us()`` is host receipt; ``get_global_timestamp_us()``
  is the frame timestamp mapped to the host clock, "representing the same instant during
  exposure", and 0 when unavailable;
* that instant is the end of exposure on Gemini 330 long-baseline devices, the middle on
  short-baseline devices, or the start when the intra-camera sync reference says so; the
  project's Gemini 336 is assumed short-baseline, so ``exposure_reference`` defaults to
  ``"middle_of_exposure"`` (OB-A2, UNVERIFIED; the device's
  ``OB_PROP_INTRA_CAMERA_SYNC_REFERENCE_INT`` is recorded when readable);
* the host clock is ``REALTIME`` (``std::chrono::system_clock``) by default (OB-A3).

Further assumptions, each checked on G0 day 5 (:mod:`dpt.platform.capture.day5`):
``DepthFrame.get_depth_scale()`` is millimetres per raw unit (OB-A4); the ``EXPOSURE`` metadata
is in microseconds (OB-A5); ``DeviceInfo.get_connection_type()`` names the USB type, for
example ``"USB3.2"`` (OB-A6); ``Frame.get_index()`` is a per-stream frame counter (OB-A7).

The SDK import is guarded: without pyorbbecsdk2 (``uv sync --extra orbbec``) this module imports
and :func:`orbbec_available` returns False.
"""

from __future__ import annotations

import importlib
import threading
from collections.abc import Iterator, Sequence
from types import ModuleType
from typing import Any

import numpy as np

from dpt.platform.capture.clock import Clock, ClockSample, SystemClock
from dpt.platform.capture.frame import (
    BackendUnavailable,
    DeviceInfo,
    Frame,
    MetadataSupport,
    MetadataTally,
    StreamSpec,
    make_frame,
)
from dpt.platform.capture.timing import STAMP_REFERENCES, us_to_ns

__all__ = [
    "OB_REQUIRED_METADATA",
    "orbbec_available",
    "require_orbbec",
    "convert_ob_frame",
    "OrbbecDevice",
]

#: Metadata an Orbbec frame must carry (counter from ``get_index()``, exposure metadata).
OB_REQUIRED_METADATA: tuple[str, ...] = ("frame_counter", "actual_exposure")


def _try_import() -> ModuleType | None:
    try:
        return importlib.import_module("pyorbbecsdk")
    except ImportError:
        return None


def orbbec_available() -> bool:
    """True if pyorbbecsdk2 (module ``pyorbbecsdk``) can be imported."""
    return _try_import() is not None


def require_orbbec() -> ModuleType:
    """The pyorbbecsdk module, or :class:`BackendUnavailable` with an install hint."""
    ob = _try_import()
    if ob is None:
        raise BackendUnavailable(
            "pyorbbecsdk2 is not installed; install the 'orbbec' extra (uv sync --extra orbbec)"
        )
    return ob


def _metadata(frame: Any, ob: Any, name: str) -> int | None:
    key = getattr(ob.OBFrameMetadataType, name, None)  # UNVERIFIED
    if key is None or not frame.has_metadata(key):  # UNVERIFIED
        return None
    return int(frame.get_metadata_value(key))  # UNVERIFIED


def convert_ob_frame(
    frame: Any,
    *,
    camera: str,
    stream: str,
    arrival: ClockSample,
    ob: Any,
    exposure_reference: str,
) -> Frame:
    """One Orbbec colour or depth frame to a :class:`Frame` (every call UNVERIFIED)."""
    global_us = int(frame.get_global_timestamp_us())  # 0 = unavailable (timestamp guide)
    device_us = int(frame.get_timestamp_us())
    if global_us > 0:
        domain, t_sdk = "global_time", us_to_ns(global_us)
    else:  # device clock or host fallback; provenance unknown (timestamp guide)
        domain, t_sdk = "hardware_clock", us_to_ns(device_us)
    exposure = _metadata(frame, ob, "EXPOSURE")  # unit assumed us (OB-A5)
    sensor_ts = _metadata(frame, ob, "SENSOR_TIMESTAMP")  # semantics UNVERIFIED; kept raw
    w, h = int(frame.get_width()), int(frame.get_height())
    raw = np.asarray(frame.get_data())
    depth_scale_m: float | None = None
    if stream == "depth":
        data = raw.view(np.uint16).reshape(h, w).copy()
        scale_mm = float(frame.as_depth_frame().get_depth_scale())  # mm per unit (OB-A4)
        depth_scale_m = scale_mm * 1e-3 if scale_mm > 0 else None
    else:
        if frame.get_format() != ob.OBFormat.RGB:  # only RGB is requested
            raise RuntimeError(f"unexpected Orbbec colour format {frame.get_format()}")
        data = raw.reshape(h, w, 3).copy()
    return make_frame(
        camera=camera,
        stream=stream,
        arrival=arrival,
        t_sdk_ns=t_sdk,
        timestamp_domain=domain,
        expected_domain="global_time",
        stamp_reference=exposure_reference,
        frame_counter=int(frame.get_index()),  # OB-A7
        frame_timestamp_us=device_us,
        sensor_timestamp_us=sensor_ts,
        actual_exposure_us=exposure,
        depth_scale_m=depth_scale_m,
        required_metadata=OB_REQUIRED_METADATA,
        extra_metadata={"system_timestamp_us": int(frame.get_system_timestamp_us())},
        data=data,
    )


class OrbbecDevice:
    """An Orbbec camera through ``ob.Pipeline`` (minimal; every SDK call UNVERIFIED).

    Args:
        camera: ``"global"`` (the Orbbec is only planned as the G alternative).
        serial: device serial (default: the first device).
        streams: colour (RGB) and depth (Y16) streams; the G mode is fixed in M0.2 (README).
        exposure_reference: what the global timestamp marks (see the module docstring).
        clock, wait_timeout_ms, max_idle_s: as for
            :class:`~dpt.platform.capture.realsense.RealSenseDevice`.
        ob_module: inject a pyorbbecsdk-like module (tests).
    """

    REQUIRED_METADATA = OB_REQUIRED_METADATA
    EXPECTED_DOMAIN = "global_time"

    def __init__(
        self,
        camera: str = "global",
        *,
        serial: str | None = None,
        streams: Sequence[StreamSpec] = (
            StreamSpec("color", 1280, 800, 30),
            StreamSpec("depth", 848, 480, 30),
        ),
        exposure_reference: str = "middle_of_exposure",
        clock: Clock | None = None,
        wait_timeout_ms: int = 1000,
        max_idle_s: float = 5.0,
        ob_module: Any | None = None,
    ) -> None:
        if exposure_reference not in STAMP_REFERENCES or exposure_reference == "readout_start":
            raise ValueError(f"invalid exposure_reference {exposure_reference!r}")
        self.camera = camera
        self.serial = serial
        self.streams = tuple(streams)
        self.exposure_reference = exposure_reference
        self.clock = clock if clock is not None else SystemClock()
        self.wait_timeout_ms = int(wait_timeout_ms)
        self.max_idle_s = float(max_idle_s)
        self._ob_module = ob_module
        self._ob: Any = None
        self._pipeline: Any = None
        self._usb: str | None = None
        self._info_obj: DeviceInfo | None = None
        self._tally = MetadataTally(self.REQUIRED_METADATA)
        self._stop = threading.Event()

    def start(self) -> None:
        ob = self._ob = self._ob_module if self._ob_module is not None else require_orbbec()
        ctx = ob.Context()  # UNVERIFIED
        clock_type = str(ctx.get_timestamp_clock_type())  # OB-A3: REALTIME expected
        if "REALTIME" not in clock_type.upper():
            # The guide: MONOTONIC mode uses CLOCK_MONOTONIC_RAW on Linux, comparable neither
            # with the common timeline (CLOCK_REALTIME, README section 5) nor CLOCK_MONOTONIC.
            raise RuntimeError(
                f"Orbbec host timestamp clock is {clock_type}; global timestamps must be on "
                "CLOCK_REALTIME (README section 5)"
            )
        devices = ctx.query_devices()  # UNVERIFIED
        if devices.get_count() == 0:
            raise RuntimeError("no Orbbec device connected")
        dev = (
            devices.get_device_by_serial_number(self.serial)
            if self.serial
            else devices.get_device_by_index(0)
        )
        dinfo = dev.get_device_info()  # UNVERIFIED
        self._usb = str(dinfo.get_connection_type())  # OB-A6
        global_ts = bool(dev.is_global_timestamp_supported())  # UNVERIFIED
        if global_ts:
            dev.enable_global_timestamp(True)  # UNVERIFIED
        sync_ref: int | None = None
        prop = getattr(ob.OBPropertyID, "OB_PROP_INTRA_CAMERA_SYNC_REFERENCE_INT", None)
        if prop is not None and dev.is_property_supported(
            prop, ob.OBPermissionType.PERMISSION_READ
        ):
            sync_ref = int(dev.get_int_property(prop))  # OB-A2 evidence, UNVERIFIED
        self._pipeline = ob.Pipeline(dev)
        config = ob.Config()
        kinds = {
            "color": (ob.OBSensorType.COLOR_SENSOR, ob.OBFormat.RGB),
            "depth": (ob.OBSensorType.DEPTH_SENSOR, ob.OBFormat.Y16),
        }
        for spec in self.streams:
            if spec.kind not in kinds:
                raise ValueError(f"Orbbec backend supports colour and depth only, not {spec.kind}")
            sensor, fmt = kinds[spec.kind]
            profiles = self._pipeline.get_stream_profile_list(sensor)
            config.enable_stream(
                profiles.get_video_stream_profile(spec.width, spec.height, fmt, spec.fps)
            )
        self._stop.clear()
        self._pipeline.start(config)  # UNVERIFIED
        self._info_obj = DeviceInfo(
            camera=self.camera,
            backend="orbbec",
            name=str(dinfo.get_name()),
            serial=str(dinfo.get_serial_number()),
            firmware=str(dinfo.get_firmware_version()),
            usb_descriptor=self._usb,
            sdk_version=str(ob.get_version()) if hasattr(ob, "get_version") else None,
            depth_scale_m=None,  # per frame (DepthFrame.get_depth_scale); set on first frame
            expected_domain=self.EXPECTED_DOMAIN,
            stamp_reference=self.exposure_reference,
            required_metadata=self.REQUIRED_METADATA,
            streams=self.streams,
            extra={
                "host_clock_type": clock_type,
                "global_timestamp_supported": global_ts,
                "intra_camera_sync_reference": sync_ref,
                "unverified": "Orbbec backend never ran on a device (README section 5)",
            },
        )

    def stop(self) -> None:
        self._stop.set()
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except RuntimeError:
                pass

    def usb_descriptor(self) -> str | None:
        return self._usb

    def metadata_support(self) -> MetadataSupport:
        return self._tally.report()

    def info(self) -> DeviceInfo:
        if self._info_obj is None:
            raise RuntimeError("start() the device first")
        return self._info_obj

    def frames(self) -> Iterator[Frame]:
        if self._pipeline is None:
            raise RuntimeError("start() the device first")
        ob = self._ob
        last = self.clock.now().mono_ns
        while not self._stop.is_set():
            frameset = self._pipeline.wait_for_frames(self.wait_timeout_ms)  # None on timeout
            arrival = self.clock.now()
            if frameset is None:
                if arrival.mono_ns - last > self.max_idle_s * 1e9 and not self._stop.is_set():
                    raise TimeoutError(f"{self.camera}: no Orbbec frame for {self.max_idle_s} s")
                continue
            last = arrival.mono_ns
            for stream, getter in (
                ("color", frameset.get_color_frame),
                ("depth", frameset.get_depth_frame),
            ):
                f = getter()
                if f is None:
                    continue
                frame = convert_ob_frame(
                    f,
                    camera=self.camera,
                    stream=stream,
                    arrival=arrival,
                    ob=ob,
                    exposure_reference=self.exposure_reference,
                )
                if stream == "depth" and self._info_obj is not None:
                    if self._info_obj.depth_scale_m is None:
                        self._info_obj.depth_scale_m = frame.depth_scale_m
                self._tally.update(frame)
                yield frame
