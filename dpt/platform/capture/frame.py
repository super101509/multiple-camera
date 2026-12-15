"""Frame record, device description and the ``Device`` protocol (README sections 4, 5, 12).

A :class:`Frame` is one image of one stream of one camera with every timestamp the README asks
for (section 5, "Time synchronization", and section 4, "Notation and frames"):

* ``t_ns`` / ``t_mono_ns``: the frame time on the common timeline (host ``CLOCK_REALTIME`` and
  ``CLOCK_MONOTONIC``, int64 ns), at mid-exposure. It is the device-derived timestamp converted
  to mid-exposure when one exists (``t_source == "device_mid_exposure"``); otherwise the host
  arrival time, and the frame is flagged and kept out of timing-critical use;
* ``t_device_mid_ns`` (the device-derived timestamp converted to mid-exposure), ``t_sdk_ns``
  (the SDK value before the conversion) and ``timestamp_domain``;
* the per-frame metadata: ``frame_counter``, ``frame_timestamp_us`` and ``sensor_timestamp_us``
  (device clock), ``actual_exposure_us``; any missing required key is listed in
  ``metadata_missing``;
* ``t_arrival_ns`` / ``t_arrival_mono_ns``: host arrival, logged but never used when a device
  timestamp exists;
* ``depth_scale_m`` for depth frames: metres per raw unit, read from the device every session,
  never assumed (README section 5, "Calibration"; ADR-031);
* ``data``: RGB ``uint8`` ``(H, W, 3)`` or raw depth ``uint16`` ``(H, W)`` in device units.

Optical frames follow OpenCV and units are SI (README section 4); this module only handles time.
"""

from __future__ import annotations

import re
import threading
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any, Protocol, runtime_checkable

import numpy as np

from dpt.platform.capture.clock import ClockSample
from dpt.platform.capture.timing import STAMP_REFERENCES, mono_for_realtime, to_mid_exposure_ns

__all__ = [
    "CAMERAS",
    "STREAMS",
    "DOMAINS",
    "HOST_COMPARABLE_DOMAINS",
    "TIME_SOURCES",
    "METADATA_KEYS",
    "EndOfStream",
    "BackendUnavailable",
    "depth_to_m",
    "Frame",
    "make_frame",
    "StreamSpec",
    "parse_stream_spec",
    "DeviceInfo",
    "MetadataSupport",
    "MetadataTally",
    "Device",
]

#: Camera roles (README section 4: G is the fixed global camera, W the wrist camera).
CAMERAS: tuple[str, ...] = ("global", "wrist")
STREAMS: tuple[str, ...] = ("color", "depth", "infrared")
#: Timestamp domains, named after ``rs2_timestamp_domain`` (``rs_frame.h``): ``global_time`` is
#: a device clock "converted to OS system clock by constantly measure the difference";
#: ``hardware_clock`` the camera clock; ``system_time`` the OS clock (host stamping).
DOMAINS: tuple[str, ...] = ("global_time", "hardware_clock", "system_time", "unknown")
#: Domains whose values lie on the host REALTIME clock and come from the device clock.
HOST_COMPARABLE_DOMAINS: tuple[str, ...] = ("global_time",)
#: Where ``Frame.t_ns`` comes from.
TIME_SOURCES: tuple[str, ...] = ("device_mid_exposure", "device_uncorrected", "host_arrival")
#: Normalised names of the per-frame metadata the checks know about.
METADATA_KEYS: tuple[str, ...] = (
    "frame_counter",
    "frame_timestamp",
    "sensor_timestamp",
    "actual_exposure",
)


class EndOfStream(Exception):
    """A finite source (a fake device or joint reader) has no more samples."""


class BackendUnavailable(RuntimeError):
    """The SDK of a camera backend (pyrealsense2, pyorbbecsdk2) is not installed."""


def depth_to_m(raw: np.ndarray, depth_scale_m: float) -> np.ndarray:
    """Metres (``float32``) from raw ``uint16`` device units; raw 0 (no depth) is NaN (ADR-031)."""
    if not depth_scale_m > 0:
        raise ValueError("depth_scale_m must be positive (read from the device, ADR-031)")
    r = np.asarray(raw)
    if r.dtype != np.uint16:
        raise ValueError(f"raw depth must be uint16, got {r.dtype}")
    out = r.astype(np.float32) * np.float32(depth_scale_m)
    out[r == 0] = np.nan
    return out


@dataclass(frozen=True, slots=True)
class Frame:
    """One frame of one stream (see the module docstring for the fields' meaning)."""

    camera: str
    stream: str
    t_ns: int
    t_mono_ns: int
    t_source: str
    t_device_mid_ns: int | None
    mid_exposure_method: str
    t_sdk_ns: int | None
    timestamp_domain: str
    frame_counter: int | None
    frame_timestamp_us: int | None
    sensor_timestamp_us: int | None
    actual_exposure_us: int | None
    t_arrival_ns: int
    t_arrival_mono_ns: int
    depth_scale_m: float | None
    width: int
    height: int
    metadata_missing: tuple[str, ...] = ()
    extra_metadata: Mapping[str, int] = field(default_factory=dict)
    data: np.ndarray | None = field(default=None, repr=False, compare=False)

    @property
    def has_device_time(self) -> bool:
        """True if ``t_ns`` is device-derived (converted to mid-exposure or not)."""
        return self.t_source != "host_arrival"

    def depth_m(self) -> np.ndarray:
        """Depth in metres (float32), raw 0 (no depth) as NaN; depth frames only (ADR-031)."""
        if self.stream != "depth" or self.data is None or self.depth_scale_m is None:
            raise ValueError("depth_m() needs a depth frame with data and depth_scale_m")
        return depth_to_m(self.data, self.depth_scale_m)


def make_frame(
    *,
    camera: str,
    stream: str,
    arrival: ClockSample,
    t_sdk_ns: int | None,
    timestamp_domain: str,
    expected_domain: str = "global_time",
    stamp_reference: str = "readout_start",
    frame_counter: int | None = None,
    frame_timestamp_us: int | None = None,
    sensor_timestamp_us: int | None = None,
    actual_exposure_us: int | None = None,
    depth_scale_m: float | None = None,
    required_metadata: Sequence[str] = (),
    extra_metadata: Mapping[str, int] | None = None,
    data: np.ndarray | None = None,
    width: int | None = None,
    height: int | None = None,
) -> Frame:
    """Build a :class:`Frame`, choosing ``t_ns`` as README section 5 prescribes.

    * a device-derived timestamp on the host clock (domain ``global_time``) that can be
      converted to mid-exposure: ``t_ns`` is the converted value (``"device_mid_exposure"``);
    * the same without the metadata the conversion needs: ``t_ns`` is the SDK value
      (``"device_uncorrected"``, flagged by the checks);
    * otherwise (no device timestamp, or one in a domain that is not on the host clock): host
      arrival (``"host_arrival"``, flagged unless the camera is host-stamped by design).

    ``t_mono_ns`` is ``t_ns`` moved to ``CLOCK_MONOTONIC`` with the ``REALTIME - MONOTONIC``
    offset read at arrival. A depth frame without a positive ``depth_scale_m`` is an error:
    depth units are read from the device, never assumed (ADR-031).
    """
    if camera not in CAMERAS:
        raise ValueError(f"camera must be one of {CAMERAS}, got {camera!r}")
    if stream not in STREAMS:
        raise ValueError(f"stream must be one of {STREAMS}, got {stream!r}")
    if timestamp_domain not in DOMAINS:
        raise ValueError(f"timestamp domain must be one of {DOMAINS}, got {timestamp_domain!r}")
    if stamp_reference not in STAMP_REFERENCES:
        raise ValueError(f"unknown stamp reference {stamp_reference!r}")
    if stream == "depth":
        if depth_scale_m is None or not depth_scale_m > 0.0:
            raise ValueError("depth frames need depth_scale_m > 0 read from the device (ADR-031)")
        depth_scale_m = float(depth_scale_m)
    else:
        depth_scale_m = None
    values = {
        "frame_counter": frame_counter,
        "frame_timestamp": frame_timestamp_us,
        "sensor_timestamp": sensor_timestamp_us,
        "actual_exposure": actual_exposure_us,
    }
    unknown = [k for k in required_metadata if k not in values]
    if unknown:
        raise ValueError(f"unknown metadata keys {unknown}; known: {METADATA_KEYS}")
    missing = tuple(k for k in required_metadata if values[k] is None)

    t_mid: int | None = None
    method = "none"
    if t_sdk_ns is not None and timestamp_domain in HOST_COMPARABLE_DOMAINS:
        t_mid, method = to_mid_exposure_ns(
            t_sdk_ns,
            stamp_reference,
            frame_timestamp_us=frame_timestamp_us,
            sensor_timestamp_us=sensor_timestamp_us,
            actual_exposure_us=actual_exposure_us,
        )
    if t_mid is not None:
        t_ns, source = t_mid, "device_mid_exposure"
    elif t_sdk_ns is not None and timestamp_domain in HOST_COMPARABLE_DOMAINS:
        t_ns, source = int(t_sdk_ns), "device_uncorrected"
    else:
        t_ns, source = arrival.realtime_ns, "host_arrival"

    if data is not None:
        h, w = int(data.shape[0]), int(data.shape[1])
        if (width is not None and width != w) or (height is not None and height != h):
            raise ValueError(f"data shape {data.shape} does not match {width}x{height}")
        width, height = w, h
    return Frame(
        camera=camera,
        stream=stream,
        t_ns=int(t_ns),
        t_mono_ns=mono_for_realtime(t_ns, arrival),
        t_source=source,
        t_device_mid_ns=None if t_mid is None else int(t_mid),
        mid_exposure_method=method,
        t_sdk_ns=None if t_sdk_ns is None else int(t_sdk_ns),
        timestamp_domain=timestamp_domain,
        frame_counter=None if frame_counter is None else int(frame_counter),
        frame_timestamp_us=None if frame_timestamp_us is None else int(frame_timestamp_us),
        sensor_timestamp_us=None if sensor_timestamp_us is None else int(sensor_timestamp_us),
        actual_exposure_us=None if actual_exposure_us is None else int(actual_exposure_us),
        t_arrival_ns=arrival.realtime_ns,
        t_arrival_mono_ns=arrival.mono_ns,
        depth_scale_m=depth_scale_m,
        width=int(width or 0),
        height=int(height or 0),
        metadata_missing=missing,
        extra_metadata=dict(extra_metadata or {}),
        data=data,
    )


@dataclass(frozen=True, slots=True)
class StreamSpec:
    """A requested stream: kind, resolution and rate (README section 5, "Planned mode")."""

    kind: str
    width: int
    height: int
    fps: int

    def __post_init__(self) -> None:
        if self.kind not in STREAMS:
            raise ValueError(f"stream kind must be one of {STREAMS}, got {self.kind!r}")
        if self.width <= 0 or self.height <= 0 or self.fps <= 0:
            raise ValueError(f"invalid stream spec {self}")

    def to_dict(self) -> dict[str, Any]:
        return {"kind": self.kind, "width": self.width, "height": self.height, "fps": self.fps}

    def __str__(self) -> str:
        return f"{self.kind}:{self.width}x{self.height}@{self.fps}"


_SPEC_RE = re.compile(r"^\s*(\d+)\s*x\s*(\d+)\s*@\s*(\d+)\s*$")


def parse_stream_spec(kind: str, text: str) -> StreamSpec:
    """Parse ``"848x480@30"`` into a :class:`StreamSpec` of the given kind."""
    m = _SPEC_RE.match(text)
    if m is None:
        raise ValueError(f"stream spec must look like 848x480@30, got {text!r}")
    return StreamSpec(kind, int(m.group(1)), int(m.group(2)), int(m.group(3)))


@dataclass
class DeviceInfo:
    """What the manifest records about a camera (README section 5, "Recording format").

    ``usb_descriptor`` is the USB type the device enumerated as (``"3.2"``, ``"2.1"``; None if
    the backend cannot tell); ``depth_scale_m`` is read from the device every session
    (ADR-031); ``expected_domain`` and ``stamp_reference`` say how ``t_ns`` is derived.
    """

    camera: str
    backend: str
    name: str = ""
    serial: str = ""
    firmware: str = ""
    usb_descriptor: str | None = None
    sdk_version: str | None = None
    depth_scale_m: float | None = None
    expected_domain: str = "global_time"
    stamp_reference: str = "readout_start"
    required_metadata: tuple[str, ...] = ()
    streams: tuple[StreamSpec, ...] = ()
    extra: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "camera": self.camera,
            "backend": self.backend,
            "name": self.name,
            "serial": self.serial,
            "firmware": self.firmware,
            "usb_descriptor": self.usb_descriptor,
            "sdk_version": self.sdk_version,
            "depth_scale_m": self.depth_scale_m,
            "expected_domain": self.expected_domain,
            "stamp_reference": self.stamp_reference,
            "required_metadata": list(self.required_metadata),
            "streams": [s.to_dict() for s in self.streams],
            "extra": dict(self.extra),
        }

    @classmethod
    def from_dict(cls, d: Mapping[str, Any]) -> DeviceInfo:
        return cls(
            camera=str(d["camera"]),
            backend=str(d["backend"]),
            name=str(d.get("name", "")),
            serial=str(d.get("serial", "")),
            firmware=str(d.get("firmware", "")),
            usb_descriptor=d.get("usb_descriptor"),
            sdk_version=d.get("sdk_version"),
            depth_scale_m=None if d.get("depth_scale_m") is None else float(d["depth_scale_m"]),
            expected_domain=str(d.get("expected_domain", "global_time")),
            stamp_reference=str(d.get("stamp_reference", "readout_start")),
            required_metadata=tuple(d.get("required_metadata", ())),
            streams=tuple(StreamSpec(**s) for s in d.get("streams", ())),
            extra=dict(d.get("extra", {})),
        )


@dataclass(frozen=True)
class MetadataSupport:
    """Per-stream count of frames that carried each metadata key (the support report)."""

    keys: tuple[str, ...]
    frames: dict[str, int]
    present: dict[str, dict[str, int]]

    def fraction(self, stream: str, key: str) -> float:
        n = self.frames.get(stream, 0)
        return float("nan") if n == 0 else self.present.get(stream, {}).get(key, 0) / n

    def missing(self) -> dict[str, list[str]]:
        """Stream -> keys absent from at least one frame of that stream."""
        out: dict[str, list[str]] = {}
        for s, n in self.frames.items():
            lacking = [k for k in self.keys if self.present.get(s, {}).get(k, 0) < n]
            if lacking:
                out[s] = lacking
        return out

    def complete(self) -> bool:
        """True if at least one frame was seen and every key was on every frame."""
        return bool(self.frames) and not self.missing()

    def to_dict(self) -> dict[str, Any]:
        return {
            "keys": list(self.keys),
            "frames": dict(self.frames),
            "present": {s: dict(v) for s, v in self.present.items()},
            "complete": self.complete(),
        }

    @classmethod
    def from_dict(cls, d: Mapping[str, Any]) -> MetadataSupport:
        return cls(
            keys=tuple(d.get("keys", ())),
            frames={str(k): int(v) for k, v in d.get("frames", {}).items()},
            present={
                str(s): {str(k): int(n) for k, n in v.items()}
                for s, v in d.get("present", {}).items()
            },
        )


class MetadataTally:
    """Thread-safe running :class:`MetadataSupport` over the frames a device delivered."""

    def __init__(self, keys: Sequence[str] = METADATA_KEYS) -> None:
        self.keys = tuple(keys)
        self._frames: dict[str, int] = {}
        self._present: dict[str, dict[str, int]] = {}
        self._lock = threading.Lock()

    def update(self, frame: Frame) -> None:
        values = {
            "frame_counter": frame.frame_counter,
            "frame_timestamp": frame.frame_timestamp_us,
            "sensor_timestamp": frame.sensor_timestamp_us,
            "actual_exposure": frame.actual_exposure_us,
        }
        with self._lock:
            self._frames[frame.stream] = self._frames.get(frame.stream, 0) + 1
            p = self._present.setdefault(frame.stream, {k: 0 for k in self.keys})
            for k in self.keys:
                if values.get(k) is not None:
                    p[k] += 1

    def report(self) -> MetadataSupport:
        with self._lock:
            return MetadataSupport(
                keys=self.keys,
                frames=dict(self._frames),
                present={s: dict(v) for s, v in self._present.items()},
            )


@runtime_checkable
class Device(Protocol):
    """A camera backend (README section 12: own capture layer on pyrealsense2 / pyorbbecsdk2).

    ``frames()`` yields frames in arrival order until :meth:`stop` is called (or a finite fake
    runs out); it may block while waiting for the next frame. :meth:`metadata_support` reports
    which metadata keys the delivered frames carried; :meth:`usb_descriptor` is the USB type
    the device enumerated as.
    """

    camera: str

    def start(self) -> None: ...

    def stop(self) -> None: ...

    def frames(self) -> Iterator[Frame]: ...

    def metadata_support(self) -> MetadataSupport: ...

    def usb_descriptor(self) -> str | None: ...

    def info(self) -> DeviceInfo: ...
