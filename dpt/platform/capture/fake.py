"""A fake camera with injectable faults, for tests and ``python -m dpt.cli.record --fake``.

:class:`FakeDevice` imitates the librealsense timing semantics that
:mod:`dpt.platform.capture.timing` relies on (all values est., not measured on this robot):

* exposure of tick ``k`` starts at ``t0 + k / fps`` on the monotonic timeline and lasts
  ``exposure_us``; ``FRAME_TIMESTAMP`` (device clock, us, wrapping at 2^32) marks the end of
  exposure, where readout starts; ``SENSOR_TIMESTAMP = FRAME_TIMESTAMP - exposure / 2`` as
  librealsense computes it for RS4xx;
* the global timestamp is the host REALTIME image of ``FRAME_TIMESTAMP`` (exact unless
  ``mapping_noise_ns`` is set), so the mid-exposure conversion recovers the true mid-exposure
  REALTIME instant;
* frames arrive ``transfer_latency_ns`` (+ jitter) after readout starts.

Faults (:class:`FakeFaults`), each of which the checks in :mod:`dpt.platform.capture.checks`
must flag: dropped frames (counter gaps), frames without metadata (librealsense then falls
back to host time, domain ``system_time``), frames in the wrong timestamp domain
(``hardware_clock``, as before global time is ready), backward timestamp jumps, and USB 2
enumeration. REALTIME clock steps are injected through the :class:`FakeClock`.
"""

from __future__ import annotations

import threading
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field

import numpy as np

from dpt.platform.capture.clock import FakeClock
from dpt.platform.capture.frame import (
    METADATA_KEYS,
    DeviceInfo,
    Frame,
    MetadataSupport,
    MetadataTally,
    StreamSpec,
    make_frame,
)
from dpt.platform.capture.timing import DEVICE_CLOCK_WRAP_US

__all__ = ["FakeFaults", "FakeDevice", "fake_color_image", "fake_depth_image"]

#: Default per-stream arrival offset (ns) after the colour frame of the same tick (est.).
_STREAM_ARRIVAL_OFFSET_NS = {"color": 0, "depth": 1_000_000, "infrared": 2_000_000}


@dataclass(frozen=True)
class FakeFaults:
    """Faults to inject, by tick index ``k`` (the device frame counter of that tick).

    Attributes:
        drop_frames: ticks never delivered (all streams): frame-counter gaps.
        missing_metadata: ticks delivered without metadata; the timestamp then falls back to
            host time (domain ``system_time``), as librealsense's backup timestamp reader does.
        wrong_domain: ticks stamped in ``hardware_clock`` (device ms, not on the host clock).
        timestamp_backsteps: tick -> ns subtracted from the SDK timestamp (non-monotonic).
        usb_descriptor: USB type reported by the device; ``"2.1"`` simulates USB 2.
        streams: if not empty, the per-tick faults hit only these streams.
    """

    drop_frames: frozenset[int] = frozenset()
    missing_metadata: frozenset[int] = frozenset()
    wrong_domain: frozenset[int] = frozenset()
    timestamp_backsteps: Mapping[int, int] = field(default_factory=dict)
    usb_descriptor: str | None = "3.2"
    streams: frozenset[str] = frozenset()

    def hits(self, stream: str) -> bool:
        return not self.streams or stream in self.streams


def fake_color_image(k: int, width: int, height: int) -> np.ndarray:
    """Synthetic RGB ``uint8`` image: gradients plus a square moving with the tick ``k``."""
    y, x = np.mgrid[0:height, 0:width]
    img = np.empty((height, width, 3), dtype=np.uint8)
    img[..., 0] = (255 * x // max(width - 1, 1)).astype(np.uint8)
    img[..., 1] = (255 * y // max(height - 1, 1)).astype(np.uint8)
    img[..., 2] = np.uint8((37 * k) % 256)
    s = max(min(width, height) // 6, 1)
    x0 = (3 * k) % max(width - s, 1)
    y0 = height // 2 - s // 2
    img[y0 : y0 + s, x0 : x0 + s] = (230, 40, 40)
    return img


def fake_depth_image(
    k: int, width: int, height: int, depth_scale_m: float, z0_m: float = 0.5
) -> np.ndarray:
    """Synthetic raw depth (``uint16`` device units): a tilted plane at about ``z0_m`` with a
    spherical bump (a "fruit") and a few invalid (0) pixels."""
    y, x = np.mgrid[0:height, 0:width].astype(np.float64)
    z = z0_m + 0.05 * (y / max(height - 1, 1) - 0.5)
    r2 = ((x - width / 2) ** 2 + (y - height / 2) ** 2) / max(min(width, height) / 4, 1) ** 2
    z = z - 0.03 * np.sqrt(np.clip(1.0 - r2, 0.0, None))
    raw = np.clip(np.round(z / depth_scale_m), 1, 65535).astype(np.uint16)
    raw[(k + np.arange(0, height, 7)) % height, (5 * k + np.arange(0, height, 7)) % width] = 0
    return raw


class FakeDevice:
    """A fake RGB-D camera (see the module docstring); implements :class:`Device`.

    Args:
        camera: ``"global"`` or ``"wrist"``.
        streams: requested streams; all must share one frame rate.
        clock: timeline and REALTIME mapping (steps); simulated by default. With
            ``FakeClock(live=True)`` frames are paced in real time.
        n_frames: ticks to produce (None: until :meth:`stop`).
        exposure_us: exposure per tick in us (cycled if a sequence; est.).
        transfer_latency_ns, jitter_ns: arrival after readout start (est. 8 ms, 0.2 ms).
        depth_scale_m: metres per raw depth unit (D405-like 1e-4, D435i-like 1e-3; est.).
        mapping_noise_ns: std of the global-time mapping error (0: exact).
        faults: injected faults.
        with_data: if False, frames carry no image (timing-only tests).
        seed: seed of the jitter and noise.
    """

    REQUIRED_METADATA = METADATA_KEYS

    def __init__(
        self,
        camera: str,
        *,
        streams: Sequence[StreamSpec] = (
            StreamSpec("color", 64, 48, 30),
            StreamSpec("depth", 64, 48, 30),
        ),
        clock: FakeClock | None = None,
        n_frames: int | None = None,
        exposure_us: int | Sequence[int] = 4000,
        transfer_latency_ns: int = 8_000_000,
        jitter_ns: int = 200_000,
        depth_scale_m: float = 1e-3,
        mapping_noise_ns: int = 0,
        faults: FakeFaults | None = None,
        with_data: bool = True,
        seed: int = 0,
        name: str = "FakeDevice",
        serial: str = "FAKE-0000",
        device_clock_offset_us: int = 4_294_000_000,
    ) -> None:
        if not streams:
            raise ValueError("at least one stream is needed")
        fps = {s.fps for s in streams}
        if len(fps) != 1:
            raise ValueError(f"FakeDevice streams must share one frame rate, got {sorted(fps)}")
        self.camera = camera
        self.streams = tuple(streams)
        self.fps = fps.pop()
        self.period_ns = round(1e9 / self.fps)
        self.clock = clock if clock is not None else FakeClock()
        self.n_frames = n_frames
        self.exposure_us = (
            (int(exposure_us),) if isinstance(exposure_us, int) else tuple(map(int, exposure_us))
        )
        if not self.exposure_us or min(self.exposure_us) <= 0:
            raise ValueError("exposure_us must be positive")
        self.transfer_latency_ns = int(transfer_latency_ns)
        self.jitter_ns = int(jitter_ns)
        self.depth_scale_m = float(depth_scale_m)
        self.mapping_noise_ns = int(mapping_noise_ns)
        self.faults = faults if faults is not None else FakeFaults()
        self.with_data = bool(with_data)
        self.seed = int(seed)
        self.name = name
        self.serial = serial
        self.device_clock_offset_us = int(device_clock_offset_us)
        self._tally = MetadataTally(self.REQUIRED_METADATA)
        self._stop = threading.Event()
        self._t0_mono: int | None = None

    # -- Device protocol -------------------------------------------------------------------
    def start(self) -> None:
        self._stop.clear()
        self._t0_mono = self.clock.now().mono_ns

    def stop(self) -> None:
        self._stop.set()

    def usb_descriptor(self) -> str | None:
        return self.faults.usb_descriptor

    def metadata_support(self) -> MetadataSupport:
        return self._tally.report()

    def info(self) -> DeviceInfo:
        return DeviceInfo(
            camera=self.camera,
            backend="fake",
            name=self.name,
            serial=self.serial,
            firmware="fake",
            usb_descriptor=self.usb_descriptor(),
            sdk_version=None,
            depth_scale_m=self.depth_scale_m,
            expected_domain="global_time",
            stamp_reference="readout_start",
            required_metadata=self.REQUIRED_METADATA,
            streams=self.streams,
            extra={
                "synthetic": True,
                "exposure_us": list(self.exposure_us),
                "transfer_latency_ns": self.transfer_latency_ns,
                "note": "timing semantics imitate librealsense; all values est.",
            },
        )

    def frames(self) -> Iterator[Frame]:
        if self._t0_mono is None:
            self.start()
        assert self._t0_mono is not None
        rng = np.random.default_rng(self.seed)
        k = 0
        while self.n_frames is None or k < self.n_frames:
            if self._stop.is_set():
                return
            jitter = int(rng.normal(0.0, self.jitter_ns)) if self.jitter_ns else 0
            noise = int(rng.normal(0.0, self.mapping_noise_ns)) if self.mapping_noise_ns else 0
            if k not in self.faults.drop_frames:
                for spec in self.streams:
                    frame = self._make(k, spec, jitter, noise)
                    self.clock.sleep_until(frame.t_arrival_mono_ns)
                    if self._stop.is_set():
                        return
                    self._tally.update(frame)
                    yield frame
            k += 1

    # -- internals -------------------------------------------------------------------------
    def _make(self, k: int, spec: StreamSpec, jitter_ns: int, noise_ns: int) -> Frame:
        assert self._t0_mono is not None
        exp_us = self.exposure_us[k % len(self.exposure_us)]
        t_start = self._t0_mono + k * self.period_ns
        t_readout = t_start + exp_us * 1000  # FRAME_TIMESTAMP: readout starts at exposure end
        arrival_mono = (
            t_readout
            + self.transfer_latency_ns
            + _STREAM_ARRIVAL_OFFSET_NS.get(spec.kind, 0)
            + max(jitter_ns, -self.transfer_latency_ns // 2)
        )
        arrival = self.clock.sample_at(arrival_mono)
        frame_ts_us = (
            self.device_clock_offset_us + (t_readout - self.clock.mono0_ns) // 1000
        ) % DEVICE_CLOCK_WRAP_US
        # librealsense md_rs400_sensor_timestamp: FRAME_TS - exposure/2, on the same 32-bit clock
        sensor_ts_us = (frame_ts_us - exp_us // 2) % DEVICE_CLOCK_WRAP_US
        hit = self.faults.hits(spec.kind)
        domain = "global_time"
        t_sdk: int | None = self.clock.realtime_at(t_readout) + noise_ns
        counter: int | None = k
        exposure: int | None = exp_us
        frame_ts: int | None = frame_ts_us
        sensor_ts: int | None = sensor_ts_us
        if hit and k in self.faults.missing_metadata:
            domain = "system_time"
            t_sdk = arrival.realtime_ns
            counter = exposure = frame_ts = sensor_ts = None
        elif hit and k in self.faults.wrong_domain:
            domain = "hardware_clock"
            t_sdk = frame_ts_us * 1000
        if hit and t_sdk is not None and k in self.faults.timestamp_backsteps:
            t_sdk -= int(self.faults.timestamp_backsteps[k])
        data = None
        if self.with_data:
            if spec.kind == "depth":
                data = fake_depth_image(k, spec.width, spec.height, self.depth_scale_m)
            elif spec.kind == "color":
                data = fake_color_image(k, spec.width, spec.height)
            else:
                data = fake_color_image(k, spec.width, spec.height)[..., 0].copy()
        return make_frame(
            camera=self.camera,
            stream=spec.kind,
            arrival=arrival,
            t_sdk_ns=t_sdk,
            timestamp_domain=domain,
            expected_domain="global_time",
            stamp_reference="readout_start",
            frame_counter=counter,
            frame_timestamp_us=frame_ts,
            sensor_timestamp_us=sensor_ts,
            actual_exposure_us=exposure,
            depth_scale_m=self.depth_scale_m if spec.kind == "depth" else None,
            required_metadata=self.REQUIRED_METADATA,
            extra_metadata={"fake_tick": k},
            data=data,
            width=spec.width,
            height=spec.height,
        )

    def true_mid_exposure_mono_ns(self, k: int) -> int:
        """Ground truth for tests: monotonic mid-exposure instant of tick ``k``."""
        assert self._t0_mono is not None, "start() first"
        exp_us = self.exposure_us[k % len(self.exposure_us)]
        return self._t0_mono + k * self.period_ns + exp_us * 500
