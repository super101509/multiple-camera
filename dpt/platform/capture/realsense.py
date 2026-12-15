"""RealSense backend on pyrealsense2: the D405 wrist camera and the D435i global camera.

README section 12 explains why the project has its own capture layer: LeRobot's RealSense class
stamps frames with ``perf_counter()`` after post-processing and reads neither SDK metadata nor
the depth scale. This backend, per README section 5:

* enables librealsense global time (option ``global_time_enabled``) on every sensor that has
  it, so frame timestamps are device-clock values "converted to OS system clock by constantly
  measure the difference" (``RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME`` in ``rs_frame.h``);
* reads per-frame metadata: ``FRAME_COUNTER``, ``FRAME_TIMESTAMP`` (device clock, "when data
  readout and transmit commence", us), ``SENSOR_TIMESTAMP`` ("middle of sensor's exposure",
  us), ``ACTUAL_EXPOSURE`` (us) and the timestamp domain, and keeps ``TIME_OF_ARRIVAL`` and
  ``BACKEND_TIMESTAMP`` raw in ``extra_metadata``;
* reads the depth scale from the depth sensor every session (``get_depth_scale()``) and the
  per-frame depth units (``depth_frame.get_units()``): mm are never assumed, librealsense
  defaults the D405 to 0.1 mm (``d400-device.cpp``; ADR-031);
* reads the USB type descriptor (``camera_info.usb_type_descriptor``);
* converts the global timestamp to mid-exposure (:mod:`dpt.platform.capture.timing`).

Sources (librealsense ``master``, read 2026-12-15): ``include/librealsense2/h/rs_frame.h``
(https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h),
``src/ds/ds-timestamp.cpp``, ``src/global_timestamp_reader.cpp``, ``src/metadata-parser.h``,
``src/ds/d400/d400-device.cpp``, ``src/ds/d400/d400-color.cpp``. Everything that depends on
how the installed SDK and firmware behave on this project's cameras is UNVERIFIED until G0
day 5; each such assumption has a check in :mod:`dpt.platform.capture.day5` (IDs ``RS-A*``).
Two design choices are also UNVERIFIED: the pipeline is started with a ``frame_queue``
(``keep_frames=True``) so frames are buffered rather than dropped while Python is busy, and
items may arrive as framesets or single frames (both are handled; a frame re-delivered in a
later frameset, same stream and counter, is skipped).

The SDK import is guarded: without pyrealsense2 (``uv sync --extra realsense``) this module
imports and :func:`realsense_available` returns False.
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
    METADATA_KEYS,
    BackendUnavailable,
    DeviceInfo,
    Frame,
    MetadataSupport,
    MetadataTally,
    StreamSpec,
    make_frame,
)
from dpt.platform.capture.timing import ms_to_ns

__all__ = [
    "RS_REQUIRED_METADATA",
    "RS_EXTRA_METADATA",
    "BackendUnavailable",
    "realsense_available",
    "require_realsense",
    "read_rs_metadata",
    "rs_domain_name",
    "rs_stream_name",
    "convert_rs_frame",
    "list_realsense_devices",
    "RealSenseDevice",
]

#: Metadata every RealSense frame must carry for timing-critical use (README section 5).
RS_REQUIRED_METADATA: tuple[str, ...] = METADATA_KEYS
#: Further metadata kept raw (units not relied on; ``TIME_OF_ARRIVAL`` unit UNVERIFIED).
RS_EXTRA_METADATA: tuple[str, ...] = (
    "time_of_arrival",
    "backend_timestamp",
    "auto_exposure",
    "gain_level",
    "actual_fps",
)

_DOMAINS = {"global_time", "hardware_clock", "system_time"}


def _try_import() -> ModuleType | None:
    try:
        return importlib.import_module("pyrealsense2")
    except ImportError:
        return None


def realsense_available() -> bool:
    """True if pyrealsense2 can be imported."""
    return _try_import() is not None


def require_realsense() -> ModuleType:
    """The pyrealsense2 module, or :class:`BackendUnavailable` with an install hint."""
    rs = _try_import()
    if rs is None:
        raise BackendUnavailable(
            "pyrealsense2 is not installed; install the 'realsense' extra (uv sync --extra "
            "realsense) to use RealSense cameras (README section 12)"
        )
    return rs


def read_rs_metadata(frame: Any, rs: Any, keys: Sequence[str]) -> dict[str, int | None]:
    """Per-frame metadata values by name (``rs.frame_metadata_value.<name>``); None where the
    frame does not support the key (for example without the kernel metadata patch)."""
    out: dict[str, int | None] = {}
    for name in keys:
        key = getattr(rs.frame_metadata_value, name, None)
        if key is not None and frame.supports_frame_metadata(key):
            out[name] = int(frame.get_frame_metadata(key))
        else:
            out[name] = None
    return out


def rs_domain_name(domain: Any) -> str:
    """Normalised name of an ``rs.timestamp_domain`` value."""
    name = getattr(domain, "name", None) or str(domain).rsplit(".", 1)[-1]
    return name if name in _DOMAINS else "unknown"


def rs_stream_name(frame: Any, rs: Any) -> str | None:
    """``"color"``, ``"depth"`` or ``"infrared"`` from the frame's profile; None otherwise."""
    st = frame.get_profile().stream_type()
    if st == rs.stream.depth:
        return "depth"
    if st == rs.stream.color:
        return "color"
    if st == rs.stream.infrared:
        return "infrared"
    return None


def convert_rs_frame(
    frame: Any,
    *,
    camera: str,
    arrival: ClockSample,
    rs: Any,
    session_depth_scale_m: float | None,
    expected_domain: str = "global_time",
    copy: bool = True,
) -> Frame | None:
    """One ``rs.frame`` (not a frameset) to a :class:`Frame`; None for unsupported streams.

    ``get_timestamp()`` is in ms ("retrieve timestamp from frame handle in milliseconds",
    ``rs_frame.h``) and, in the ``global_time`` domain, marks the readout start mapped to the
    host clock (``stamp_reference="readout_start"``; assumption RS-A1, UNVERIFIED on device).
    """
    stream = rs_stream_name(frame, rs)
    if stream is None:
        return None
    md = read_rs_metadata(frame, rs, RS_REQUIRED_METADATA + RS_EXTRA_METADATA)
    domain = rs_domain_name(frame.get_frame_timestamp_domain())
    t_sdk_ns = ms_to_ns(frame.get_timestamp())
    depth_scale: float | None = None
    if stream == "depth":
        units = float(frame.as_depth_frame().get_units())
        depth_scale = units if units > 0 else session_depth_scale_m
    data = np.asanyarray(frame.get_data())
    if copy:
        data = data.copy()
    extra = {k: v for k in RS_EXTRA_METADATA if (v := md.get(k)) is not None}
    return make_frame(
        camera=camera,
        stream=stream,
        arrival=arrival,
        t_sdk_ns=t_sdk_ns,
        timestamp_domain=domain,
        expected_domain=expected_domain,
        stamp_reference="readout_start",
        frame_counter=md["frame_counter"],
        frame_timestamp_us=md["frame_timestamp"],
        sensor_timestamp_us=md["sensor_timestamp"],
        actual_exposure_us=md["actual_exposure"],
        depth_scale_m=depth_scale,
        required_metadata=RS_REQUIRED_METADATA,
        extra_metadata=extra,
        data=data,
    )


def _info(obj: Any, rs: Any, name: str) -> str | None:
    key = getattr(rs.camera_info, name, None)
    if key is None or not obj.supports(key):
        return None
    return str(obj.get_info(key))


def list_realsense_devices(rs_module: Any | None = None) -> list[dict[str, str | None]]:
    """Connected RealSense devices (name, serial, firmware, USB type); [] without the SDK."""
    rs = rs_module if rs_module is not None else _try_import()
    if rs is None:
        return []
    out = []
    for dev in rs.context().query_devices():
        out.append(
            {
                "name": _info(dev, rs, "name"),
                "serial": _info(dev, rs, "serial_number"),
                "firmware": _info(dev, rs, "firmware_version"),
                "usb_type_descriptor": _info(dev, rs, "usb_type_descriptor"),
                "product_id": _info(dev, rs, "product_id"),
            }
        )
    return out


class RealSenseDevice:
    """A RealSense camera through ``rs.pipeline``; implements :class:`Device`.

    Args:
        camera: ``"global"`` or ``"wrist"``.
        serial: device serial; may be omitted when exactly one RealSense is connected.
        streams: requested streams (README section 5 "Planned mode": W RGB-D 848x480 at 30 Hz;
            G RGB 1920x1080 and depth 848x480 at 30 Hz).
        clock: host clock used to stamp arrival (default :class:`SystemClock`).
        queue_capacity: frames buffered between the SDK and Python (est. 64).
        wait_timeout_ms: timeout of one queue wait; the iterator re-checks for :meth:`stop`.
        max_idle_s: raise :class:`TimeoutError` when no frame arrived for this long (est. 5 s).
        global_time: enable librealsense global time (True for every recording).
        rs_module: inject a pyrealsense2-like module (tests); default imports pyrealsense2.
    """

    REQUIRED_METADATA = RS_REQUIRED_METADATA
    EXPECTED_DOMAIN = "global_time"

    def __init__(
        self,
        camera: str,
        *,
        serial: str | None = None,
        streams: Sequence[StreamSpec] = (
            StreamSpec("color", 848, 480, 30),
            StreamSpec("depth", 848, 480, 30),
        ),
        clock: Clock | None = None,
        queue_capacity: int = 64,
        wait_timeout_ms: int = 1000,
        max_idle_s: float = 5.0,
        global_time: bool = True,
        rs_module: Any | None = None,
    ) -> None:
        self.camera = camera
        self.serial = serial
        self.streams = tuple(streams)
        self.clock = clock if clock is not None else SystemClock()
        self.queue_capacity = int(queue_capacity)
        self.wait_timeout_ms = int(wait_timeout_ms)
        self.max_idle_s = float(max_idle_s)
        self.global_time = bool(global_time)
        self._rs_module = rs_module
        self._rs: Any = None
        self._dev: Any = None
        self._pipeline: Any = None
        self._queue: Any = None
        self._depth_scale_m: float | None = None
        self._usb: str | None = None
        self._info_obj: DeviceInfo | None = None
        self._tally = MetadataTally(self.REQUIRED_METADATA)
        self._stop = threading.Event()
        self._last_counter: dict[str, int] = {}

    # -- Device protocol -------------------------------------------------------------------
    def start(self) -> None:
        rs = self._rs = self._rs_module if self._rs_module is not None else require_realsense()
        ctx = rs.context()
        dev = self._dev = self._select(list(ctx.query_devices()), rs)
        serial = _info(dev, rs, "serial_number")
        self._usb = _info(dev, rs, "usb_type_descriptor")

        # README section 5: global time maps the device clock to the host system clock.
        global_time: dict[str, float | None] = {}
        for i, sensor in enumerate(dev.query_sensors()):
            sname = _info(sensor, rs, "name") or f"sensor{i}"
            if sensor.supports(rs.option.global_time_enabled):
                sensor.set_option(rs.option.global_time_enabled, 1.0 if self.global_time else 0.0)
                global_time[sname] = float(sensor.get_option(rs.option.global_time_enabled))
            else:
                global_time[sname] = None

        # ADR-031: depth units read from the device every session, never assumed.
        depth_sensor = dev.first_depth_sensor()
        self._depth_scale_m = float(depth_sensor.get_depth_scale())
        depth_units_option = (
            float(depth_sensor.get_option(rs.option.depth_units))
            if depth_sensor.supports(rs.option.depth_units)
            else None
        )

        cfg = rs.config()
        if serial:
            cfg.enable_device(serial)
        kinds = {
            "color": (rs.stream.color, rs.format.rgb8),
            "depth": (rs.stream.depth, rs.format.z16),
            "infrared": (rs.stream.infrared, rs.format.y8),
        }
        for spec in self.streams:
            st, fmt = kinds[spec.kind]
            cfg.enable_stream(st, spec.width, spec.height, fmt, spec.fps)
        self._queue = rs.frame_queue(self.queue_capacity, keep_frames=True)
        self._pipeline = rs.pipeline(ctx)
        self._stop.clear()
        self._pipeline.start(cfg, self._queue)
        self._info_obj = DeviceInfo(
            camera=self.camera,
            backend="realsense",
            name=_info(dev, rs, "name") or "",
            serial=serial or "",
            firmware=_info(dev, rs, "firmware_version") or "",
            usb_descriptor=self._usb,
            sdk_version=str(getattr(rs, "__version__", "")) or None,
            depth_scale_m=self._depth_scale_m,
            expected_domain=self.EXPECTED_DOMAIN,
            stamp_reference="readout_start",
            required_metadata=self.REQUIRED_METADATA,
            streams=self.streams,
            extra={
                "product_id": _info(dev, rs, "product_id"),
                "product_line": _info(dev, rs, "product_line"),
                "global_time_enabled": global_time,
                "depth_units_option": depth_units_option,
                "queue_capacity": self.queue_capacity,
            },
        )

    def stop(self) -> None:
        self._stop.set()
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except RuntimeError:  # already stopped
                pass

    def usb_descriptor(self) -> str | None:
        return self._usb

    def metadata_support(self) -> MetadataSupport:
        return self._tally.report()

    def info(self) -> DeviceInfo:
        if self._info_obj is None:
            raise RuntimeError("start() the device first")
        return self._info_obj

    def sdk_device(self) -> Any:
        """The underlying ``rs.device`` (for option changes in the day-5 procedure)."""
        if self._dev is None:
            raise RuntimeError("start() the device first")
        return self._dev

    def frames(self) -> Iterator[Frame]:
        if self._queue is None:
            raise RuntimeError("start() the device first")
        rs = self._rs
        last = self.clock.now().mono_ns
        while not self._stop.is_set():
            try:
                ok, item = self._queue.try_wait_for_frame(self.wait_timeout_ms)
            except RuntimeError:
                if self._stop.is_set():
                    return
                raise
            arrival = self.clock.now()
            if not ok:
                if arrival.mono_ns - last > self.max_idle_s * 1e9 and not self._stop.is_set():
                    raise TimeoutError(f"{self.camera}: no RealSense frame for {self.max_idle_s} s")
                continue
            last = arrival.mono_ns
            subs = list(item.as_frameset()) if item.is_frameset() else [item]
            for sub in subs:
                frame = convert_rs_frame(
                    sub,
                    camera=self.camera,
                    arrival=arrival,
                    rs=rs,
                    session_depth_scale_m=self._depth_scale_m,
                    expected_domain=self.EXPECTED_DOMAIN,
                )
                if frame is None:
                    continue
                c = frame.frame_counter
                if c is not None and self._last_counter.get(frame.stream) == c:
                    continue  # the same frame re-delivered in a later frameset
                if c is not None:
                    self._last_counter[frame.stream] = c
                self._tally.update(frame)
                yield frame

    # -- internals -------------------------------------------------------------------------
    def _select(self, devices: list[Any], rs: Any) -> Any:
        serials = [_info(d, rs, "serial_number") for d in devices]
        if not devices:
            raise RuntimeError("no RealSense device connected")
        if self.serial is None:
            if len(devices) == 1:
                return devices[0]
            raise RuntimeError(
                f"{len(devices)} RealSense devices connected ({serials}); pass serial= to choose"
            )
        for d, s in zip(devices, serials, strict=True):
            if s == self.serial:
                return d
        raise RuntimeError(f"RealSense {self.serial} not found; connected: {serials}")
