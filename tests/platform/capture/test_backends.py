"""RealSense and Orbbec backends against stub SDK modules (no hardware needed).

The stubs only imitate the calls the backends make; they say nothing about how the real SDKs
behave (that is what the G0 day-5 checks in :mod:`dpt.platform.capture.day5` are for). The
hardware smoke test at the end runs only with ``-m hardware`` and a connected camera.
"""

from __future__ import annotations

from itertools import islice
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from dpt.platform.capture.checks import run_episode_checks
from dpt.platform.capture.clock import FakeClock
from dpt.platform.capture.frame import Device, StreamSpec
from dpt.platform.capture.orbbec import OrbbecDevice, convert_ob_frame
from dpt.platform.capture.realsense import (
    RS_EXTRA_METADATA,
    RS_REQUIRED_METADATA,
    RealSenseDevice,
    convert_rs_frame,
    list_realsense_devices,
)
from dpt.platform.capture.timing import ms_to_ns
from tests.platform.capture.helpers import columns


class Tok:
    """An enum value of the stub SDK."""

    def __init__(self, name: str) -> None:
        self.name = name

    def __repr__(self) -> str:
        return f"Tok({self.name})"


def enum(*names: str) -> SimpleNamespace:
    return SimpleNamespace(**{n: Tok(n) for n in names})


# -- RealSense stub ---------------------------------------------------------------------------
class RsFrame:
    def __init__(
        self,
        rs: Any,
        stream: str,
        ts_ms: float,
        md: dict[str, int],
        *,
        domain: str = "global_time",
        units: float = 0.0,
        shape: tuple[int, ...] = (4, 6, 3),
    ) -> None:
        self._stream = getattr(rs.stream, stream)
        self._domain = Tok(domain)
        self._ts_ms, self._md, self._units = ts_ms, md, units
        dtype = np.uint16 if stream == "depth" else np.uint8
        self._data = np.full(shape if stream != "depth" else shape[:2], 7, dtype)

    def is_frameset(self) -> bool:
        return False

    def get_profile(self) -> Any:
        return SimpleNamespace(stream_type=lambda: self._stream)

    def supports_frame_metadata(self, key: Tok) -> bool:
        return key.name in self._md

    def get_frame_metadata(self, key: Tok) -> int:
        return self._md[key.name]

    def get_frame_timestamp_domain(self) -> Tok:
        return self._domain

    def get_timestamp(self) -> float:
        return self._ts_ms

    def as_depth_frame(self) -> Any:
        return SimpleNamespace(get_units=lambda: self._units)

    def get_data(self) -> np.ndarray:
        return self._data


class RsFrameset:
    def __init__(self, frames: list[RsFrame]) -> None:
        self._frames = frames

    def is_frameset(self) -> bool:
        return True

    def as_frameset(self) -> list[RsFrame]:
        return self._frames


class RsOptions:
    def __init__(self, info: dict[Tok, str], options: dict[Tok, float], scale: float) -> None:
        self.info, self.options, self.scale = info, options, scale

    def supports(self, key: Tok) -> bool:
        return key in self.info or key in self.options

    def get_info(self, key: Tok) -> str:
        return self.info[key]

    def set_option(self, key: Tok, value: float) -> None:
        self.options[key] = value

    def get_option(self, key: Tok) -> float:
        return self.options[key]

    def get_depth_scale(self) -> float:
        return self.scale


def make_rs(*, serials: tuple[str, ...] = ("111",)) -> Any:
    """A stub ``pyrealsense2`` with one device per serial; ``rs.items`` fill the frame queue
    when the pipeline starts."""
    rs = SimpleNamespace(__version__="stub", items=[])
    rs.camera_info = enum(
        "name", "serial_number", "firmware_version", "usb_type_descriptor", "product_id",
        "product_line",
    )  # fmt: skip
    rs.option = enum("global_time_enabled", "depth_units")
    rs.stream = enum("depth", "color", "infrared")
    rs.format = enum("rgb8", "z16", "y8")
    rs.frame_metadata_value = enum(*RS_REQUIRED_METADATA, *RS_EXTRA_METADATA)
    rs.calls = []
    ci, op = rs.camera_info, rs.option

    def device(serial: str) -> Any:
        info = {
            ci.name: "Intel RealSense D405 (stub)",
            ci.serial_number: serial,
            ci.firmware_version: "5.0",
            ci.usb_type_descriptor: "3.2",
            ci.product_id: "0B5B",
        }
        depth = RsOptions(
            {ci.name: "Stereo Module"}, {op.global_time_enabled: 0.0, op.depth_units: 1e-4}, 1e-4
        )
        rgb = RsOptions({ci.name: "RGB Camera"}, {op.global_time_enabled: 0.0}, 0.0)
        dev = RsOptions(info, {}, 0.0)
        dev.query_sensors = lambda: [depth, rgb]  # type: ignore[attr-defined]
        dev.first_depth_sensor = lambda: depth  # type: ignore[attr-defined]
        dev.sensors = (depth, rgb)  # type: ignore[attr-defined]
        return dev

    devices = [device(s) for s in serials]
    rs.devices = devices
    rs.context = lambda: SimpleNamespace(query_devices=lambda: devices)

    class Config:
        def enable_device(self, serial: str) -> None:
            rs.calls.append(("enable_device", serial))

        def enable_stream(self, *args: Any) -> None:
            rs.calls.append(("enable_stream", *args))

    class Queue:
        def __init__(self, capacity: int, keep_frames: bool = False) -> None:
            rs.calls.append(("frame_queue", capacity, keep_frames))
            self.items: list[Any] = []

        def try_wait_for_frame(self, timeout_ms: int) -> tuple[bool, Any]:
            return (True, self.items.pop(0)) if self.items else (False, None)

    class Pipeline:
        def __init__(self, ctx: Any) -> None:
            pass

        def start(self, cfg: Any, queue: Queue) -> None:
            rs.calls.append(("start",))
            queue.items.extend(rs.items)

        def stop(self) -> None:
            rs.calls.append(("stop",))

    rs.config, rs.frame_queue, rs.pipeline = Config, Queue, Pipeline
    return rs


T0_MS = 1_765_756_800_000.0  # global time of the first readout (ms, as get_timestamp())


def md(k: int, exposure_us: int = 4000) -> dict[str, int]:
    frame_ts = 1_000_000 + k * 33_333
    return {
        "frame_counter": k,
        "frame_timestamp": frame_ts,
        "sensor_timestamp": frame_ts - exposure_us // 2,
        "actual_exposure": exposure_us,
        "time_of_arrival": 0,
    }


def test_realsense_start_configures_global_time_depth_scale_and_usb() -> None:
    rs = make_rs()
    dev = RealSenseDevice("wrist", serial="111", rs_module=rs, clock=FakeClock())
    assert isinstance(dev, Device)
    dev.start()
    info = dev.info()
    assert info.backend == "realsense" and info.usb_descriptor == "3.2"
    assert info.depth_scale_m == 1e-4  # read from the device, not assumed
    assert info.extra["depth_units_option"] == 1e-4
    assert info.extra["global_time_enabled"] == {"Stereo Module": 1.0, "RGB Camera": 1.0}
    assert ("enable_device", "111") in rs.calls
    assert ("enable_stream", rs.stream.color, 848, 480, rs.format.rgb8, 30) in rs.calls
    assert ("enable_stream", rs.stream.depth, 848, 480, rs.format.z16, 30) in rs.calls
    assert ("frame_queue", 64, True) in rs.calls
    dev.stop()
    assert ("stop",) in rs.calls


def test_realsense_frames_convert_to_mid_exposure_and_skip_repeats() -> None:
    def fs(k: int, color_k: int | None = None) -> RsFrameset:
        ck = k if color_k is None else color_k
        return RsFrameset(
            [
                RsFrame(rs, "color", T0_MS + ck * 33.333, md(ck)),
                RsFrame(rs, "depth", T0_MS + k * 33.333, md(k, 3000), units=1e-4),
            ]
        )

    rs = make_rs()
    rs.items += [fs(0), fs(1), fs(2, color_k=1)]  # the colour frame of tick 1 comes twice
    dev = RealSenseDevice("wrist", rs_module=rs, clock=FakeClock(), max_idle_s=0.0)
    dev.start()
    frames = list(islice(dev.frames(), 5))
    dev.stop()
    assert [(f.stream, f.frame_counter) for f in frames] == [
        ("color", 0),
        ("depth", 0),
        ("color", 1),
        ("depth", 1),
        ("depth", 2),
    ]
    for f in frames:
        m = md(f.frame_counter, 4000 if f.stream == "color" else 3000)
        expected = ms_to_ns(T0_MS + f.frame_counter * 33.333)
        expected -= (m["frame_timestamp"] - m["sensor_timestamp"]) * 1000
        assert f.t_source == "device_mid_exposure" and f.t_ns == expected
        assert f.extra_metadata == {"time_of_arrival": 0}
    assert all(f.depth_scale_m == 1e-4 for f in frames if f.stream == "depth")
    assert dev.metadata_support().complete()


def test_realsense_conversion_flags_missing_metadata_and_other_domains() -> None:
    rs = make_rs()
    arrival = FakeClock().sample_at(FakeClock.SIM_MONO0_NS + 5_000_000_000)
    bare = RsFrame(rs, "color", T0_MS, {})
    f = convert_rs_frame(bare, camera="wrist", arrival=arrival, rs=rs, session_depth_scale_m=1e-4)
    assert f is not None and f.t_source == "device_uncorrected"
    assert set(f.metadata_missing) == set(RS_REQUIRED_METADATA)
    sys_t = RsFrame(rs, "depth", T0_MS, md(3), domain="system_time", units=0.0)
    f = convert_rs_frame(sys_t, camera="wrist", arrival=arrival, rs=rs, session_depth_scale_m=1e-4)
    assert f is not None and f.t_source == "host_arrival" and f.t_ns == arrival.realtime_ns
    assert f.depth_scale_m == 1e-4  # no per-frame units: the session value read at start
    other = RsFrame(rs, "color", T0_MS, md(0))
    other._stream = Tok("pose")
    kw = {"camera": "wrist", "arrival": arrival, "rs": rs, "session_depth_scale_m": None}
    assert convert_rs_frame(other, **kw) is None


def test_realsense_device_selection() -> None:
    rs = make_rs(serials=("111", "222"))
    with pytest.raises(RuntimeError, match="pass serial"):
        RealSenseDevice("wrist", rs_module=rs).start()
    with pytest.raises(RuntimeError, match="not found"):
        RealSenseDevice("wrist", serial="333", rs_module=rs).start()
    dev = RealSenseDevice("global", serial="222", rs_module=rs)
    dev.start()
    assert dev.info().serial == "222"
    with pytest.raises(RuntimeError, match="no RealSense device"):
        RealSenseDevice("wrist", rs_module=make_rs(serials=())).start()
    listed = list_realsense_devices(rs)
    assert [d["serial"] for d in listed] == ["111", "222"]
    assert listed[0]["usb_type_descriptor"] == "3.2"


def test_realsense_idle_timeout() -> None:
    rs = make_rs()
    dev = RealSenseDevice("wrist", rs_module=rs, clock=FakeClock(live=True), max_idle_s=0.05)
    dev.start()
    with pytest.raises(TimeoutError):
        next(dev.frames())


# -- Orbbec stub ------------------------------------------------------------------------------
class ObFrame:
    def __init__(self, ob: Any, *, global_us: int, depth: bool, fmt: str = "RGB") -> None:
        self.ob, self.global_us, self.depth, self.fmt = ob, global_us, depth, fmt
        self.w, self.h = 6, 4
        n = self.w * self.h * (2 if depth else 3)
        self.raw = np.arange(n, dtype=np.uint8)

    def get_global_timestamp_us(self) -> int:
        return self.global_us

    def get_timestamp_us(self) -> int:
        return 123_456

    def get_system_timestamp_us(self) -> int:
        return 999

    def has_metadata(self, key: Tok) -> bool:
        return key.name == "EXPOSURE"

    def get_metadata_value(self, key: Tok) -> int:
        return 5000

    def get_width(self) -> int:
        return self.w

    def get_height(self) -> int:
        return self.h

    def get_data(self) -> np.ndarray:
        return self.raw

    def get_format(self) -> Tok:
        return getattr(self.ob.OBFormat, self.fmt)

    def get_index(self) -> int:
        return 42

    def as_depth_frame(self) -> Any:
        return SimpleNamespace(get_depth_scale=lambda: 1.0)


def test_orbbec_conversion_uses_global_timestamp_and_depth_scale_in_metres() -> None:
    ob = SimpleNamespace(
        OBFrameMetadataType=enum("EXPOSURE", "SENSOR_TIMESTAMP"), OBFormat=enum("RGB", "MJPG")
    )
    arrival = FakeClock().sample_at(FakeClock.SIM_MONO0_NS)
    g = 1_765_756_800_000_000
    kw = {"camera": "global", "arrival": arrival, "ob": ob}
    c = convert_ob_frame(
        ObFrame(ob, global_us=g, depth=False),
        stream="color",
        exposure_reference="middle_of_exposure",
        **kw,
    )
    assert c.timestamp_domain == "global_time" and c.t_ns == g * 1000
    assert c.t_source == "device_mid_exposure" and c.mid_exposure_method == "as_stamped"
    assert c.frame_counter == 42 and c.actual_exposure_us == 5000 and c.data.shape == (4, 6, 3)
    d = convert_ob_frame(
        ObFrame(ob, global_us=g, depth=True),
        stream="depth",
        exposure_reference="end_of_exposure",
        **kw,
    )
    assert d.depth_scale_m == pytest.approx(1e-3) and d.data.dtype == np.uint16
    assert d.t_ns == g * 1000 - 2_500_000  # end of exposure minus half of 5 ms
    no_global = convert_ob_frame(
        ObFrame(ob, global_us=0, depth=False),
        stream="color",
        exposure_reference="middle_of_exposure",
        **kw,
    )
    assert no_global.timestamp_domain == "hardware_clock" and no_global.t_source == "host_arrival"
    with pytest.raises(RuntimeError, match="format"):
        convert_ob_frame(
            ObFrame(ob, global_us=g, depth=False, fmt="MJPG"),
            stream="color",
            exposure_reference="middle_of_exposure",
            **kw,
        )


def test_orbbec_device_rejects_unknown_reference() -> None:
    with pytest.raises(ValueError):
        OrbbecDevice(exposure_reference="shutter", ob_module=SimpleNamespace())


def test_orbbec_device_refuses_a_host_clock_other_than_realtime() -> None:
    def ctx(kind: str) -> SimpleNamespace:
        return SimpleNamespace(
            get_timestamp_clock_type=lambda: f"OBClockType.{kind}",
            query_devices=lambda: SimpleNamespace(get_count=lambda: 0),
        )

    with pytest.raises(RuntimeError, match="CLOCK_REALTIME"):
        OrbbecDevice(ob_module=SimpleNamespace(Context=lambda: ctx("MONOTONIC"))).start()
    with pytest.raises(RuntimeError, match="no Orbbec device"):  # REALTIME passes the guard
        OrbbecDevice(ob_module=SimpleNamespace(Context=lambda: ctx("REALTIME"))).start()


# -- hardware ---------------------------------------------------------------------------------
@pytest.mark.hardware
def test_realsense_hardware_smoke() -> None:
    """With a camera connected: 2 s of frames pass the README section 5 frame checks."""
    if not list_realsense_devices():
        pytest.skip("no RealSense camera connected")
    dev = RealSenseDevice(
        "wrist", streams=(StreamSpec("color", 848, 480, 30), StreamSpec("depth", 848, 480, 30))
    )
    dev.start()
    try:
        frames = list(islice(dev.frames(), 120))
    finally:
        dev.stop()
    res = run_episode_checks({"wrist": columns(frames)}, {"wrist": dev.info()})
    assert res.report.passed, res.report.summary_lines()
