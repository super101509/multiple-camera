"""G0 day-5 checks of the UNVERIFIED vendor assumptions, exercised on synthetic data.

Passing here only shows that the checks accept data with the assumed semantics and reject data
without them; whether the cameras behave as assumed is decided on G0 day 5 on the hardware.
"""

from __future__ import annotations

import re

import numpy as np
import pytest

from dpt.platform.capture import checks, day5
from dpt.platform.capture.day5 import (
    ExposureSegment,
    analyse_day5,
    check_arrival_latency,
    check_depth_scale_reference,
    check_depth_units_option,
    check_domain_warmup,
    check_exposure_units,
    check_frame_period,
    check_global_time_base,
    check_global_time_enabled,
    check_sensor_offset_vs_exposure,
)
from dpt.platform.capture.fake import FakeDevice, fake_depth_image
from tests.platform.capture.helpers import collect

BLOCKS = (2000, 8000, 2000)  # manual exposure per block of 20 frames (us)


def _segments() -> tuple[list[ExposureSegment], FakeDevice]:
    exposures = tuple(e for e in BLOCKS for _ in range(20))
    dev = FakeDevice("wrist", n_frames=len(exposures), exposure_us=exposures)
    frames = collect(dev)
    segs = [ExposureSegment(e) for e in BLOCKS]
    for f in frames:
        segs[f.extra_metadata["fake_tick"] // 20].frames.append(f)
    return segs, dev


def test_every_assumption_names_its_check() -> None:
    ids = [a.id for a in day5.ASSUMPTIONS]
    assert len(ids) == len(set(ids))
    for a in day5.ASSUMPTIONS:
        assert a.check and a.source and a.statement
        for name in re.findall(r"check_\w+", a.check):
            assert hasattr(day5, name) or hasattr(checks, name), (a.id, name)


def test_day5_analysis_accepts_data_with_the_assumed_semantics() -> None:
    segs, dev = _segments()
    rep = analyse_day5(segs, dev.info(), reference_distance_m=0.473)
    assert rep.passed, rep.summary_lines()
    (base,) = rep.get("global_time_base", "wrist/color")
    assert base.passed is True and "2 pairs" in base.detail
    assert {r.scope for r in rep.get("exposure_units")} >= {"wrist/color@2000", "wrist/color@8000"}
    assert rep.get("depth_scale_reference")[0].passed is True


def test_global_time_base_rejects_a_mid_exposure_global_timestamp() -> None:
    exposure = np.repeat([2000, 8000, 2000, 8000], 10)
    frame_ts = 1_000 + np.arange(40) * 33_333 + exposure  # readout = start + exposure
    sensor_ts = frame_ts - exposure // 2
    readout_based = frame_ts * 1000 + 7_000_000_000
    mid_based = sensor_ts * 1000 + 7_000_000_000
    assert check_global_time_base(readout_based, frame_ts, sensor_ts).passed is True
    assert check_global_time_base(mid_based, frame_ts, sensor_ts).passed is False
    flat = np.full(40, 4000)
    same = check_global_time_base(readout_based, frame_ts, frame_ts - flat // 2)
    assert same.passed is None and "inconclusive" in same.detail


def test_sensor_offset_and_exposure_unit_checks() -> None:
    exposure = np.repeat([2000, 8000], 10)
    frame_ts = 5_000 + np.arange(20) * 33_333
    assert check_sensor_offset_vs_exposure(frame_ts, frame_ts - exposure // 2, exposure).passed
    in_100us = exposure // 100  # an exposure reported in 100 us units
    r = check_sensor_offset_vs_exposure(frame_ts, frame_ts - exposure // 2, in_100us)
    assert r.passed is False and r.value > 50
    assert check_exposure_units(8000, [8000, 8001, 7999]).passed
    assert check_exposure_units(8000, [80, 80, 80]).passed is False
    assert check_exposure_units(8000, [None, None]).passed is None


def test_frame_period_domain_latency_and_option_checks() -> None:
    period = 1e6 / 30
    fts = np.round(np.arange(30) * period).astype(np.int64) % (1 << 32)
    assert check_frame_period(fts, 30).passed
    assert check_frame_period(fts, 15).passed is False
    wrapped = (np.arange(30) * 33_333 + (1 << 32) - 300_000) % (1 << 32)
    assert check_frame_period(wrapped, 30).passed
    warm = ["system_time"] * 3 + ["global_time"] * 10
    r = check_domain_warmup(warm)
    assert r.passed and r.value == 3
    assert check_domain_warmup(warm + ["system_time"]).passed is False
    assert check_domain_warmup(["system_time"] * 5).passed is False
    t = np.arange(10) * 33_000_000
    assert check_arrival_latency(t + 10_000_000, t).passed
    assert check_arrival_latency(t - 1, t).passed is False
    assert check_depth_units_option(1e-4, 1e-4).passed
    assert check_depth_units_option(1e-3, 1e-4).passed is False
    assert check_global_time_enabled({"Stereo Module": 1.0, "RGB Camera": 1.0}).passed
    assert check_global_time_enabled({"Stereo Module": 1.0, "RGB Camera": 0.0}).passed is False
    assert check_global_time_enabled({"Stereo Module": None}).passed is False


def test_depth_scale_reference_check() -> None:
    raw = fake_depth_image(0, 64, 48, 1e-4)
    assert check_depth_scale_reference(raw, 1e-4, 0.473).passed
    assert check_depth_scale_reference(raw, 1e-3, 0.473).passed is False  # units assumed wrongly
    assert check_depth_scale_reference(np.zeros((48, 64), np.uint16), 1e-4, 0.5).passed is None


def test_exposure_option_unit_and_value() -> None:
    # A colour-only sensor (D435i RGB) has the 100 us UVC unit; the stereo module is in us.
    assert day5.exposure_option_unit_us({"color"}) == day5.RS_COLOR_EXPOSURE_OPTION_UNIT_US
    assert day5.exposure_option_unit_us({"depth", "infrared", "color"}) == 1.0
    assert day5.exposure_option_unit_us(frozenset({"depth", "infrared"})) == 1.0
    assert day5.exposure_option_value(2000, 100.0, 1.0, 10000.0) == 20.0  # not 0.2 s
    assert day5.exposure_option_value(8000, 1.0, 1.0, 165000.0) == 8000.0
    assert day5.exposure_option_value(40, 100.0, 1.0, 10000.0) == 1.0  # clamped to the range
    assert day5.exposure_option_value(10**9, 1.0, 1.0, 165000.0) == 165000.0


def test_exposure_units_check_uses_the_option_value_read_back() -> None:
    segs, dev = _segments()
    for s in segs:  # the fake reports ACTUAL_EXPOSURE in us, like the option it was set with
        s.option_values = {"color": float(s.set_exposure_us), "depth": float(s.set_exposure_us)}
    assert analyse_day5(segs, dev.info()).passed
    segs[1].option_values["color"] = segs[1].set_exposure_us / 100.0  # option in 100 us units
    rep = analyse_day5(segs, dev.info())
    (bad,) = [r for r in rep.get("exposure_units") if r.scope == "wrist/color@8000"]
    assert bad.passed is False and bad.value == 100.0


def test_collect_schedule_keeps_the_option_values_applied() -> None:
    dev = FakeDevice("wrist", n_frames=5)
    calls: list[int | None] = []

    def apply(setting: int | None) -> dict[str, float]:
        calls.append(setting)
        return {} if setting is None else {"color": setting / 100.0}

    dev.start()
    try:
        segs = day5._collect_schedule(dev, [(None, 0.0), (2000, 0.0)], apply, settle_s=0.0)
    finally:
        dev.stop()
    assert calls == [None, 2000]
    assert segs[0].option_values == {} and segs[1].option_values == {"color": 20.0}


class _Profile:
    def __init__(self, stream: str) -> None:
        self._stream = stream

    def stream_type(self) -> str:
        return self._stream


class _Range:
    def __init__(self, lo: float, hi: float, default: float) -> None:
        self.min, self.max, self.step, self.default = lo, hi, 1.0, default


class _StubSensor:
    """Stub of a pyrealsense2 sensor with the exposure options; its ranges and defaults are
    illustrative (UNVERIFIED for any real device)."""

    def __init__(self, name: str, streams: tuple[str, ...], hi: float, default: float) -> None:
        self.name, self.streams, self.hi, self.default = name, streams, hi, default
        self.values: dict[str, float] = {}
        self.log: list[tuple[str, float]] = []

    def supports(self, what: str) -> bool:
        return True

    def get_info(self, what: str) -> str:
        return self.name

    def get_stream_profiles(self) -> list[_Profile]:
        return [_Profile(s) for s in self.streams]

    def get_option_range(self, option: str) -> _Range:
        return _Range(1.0, self.hi, self.default)

    def set_option(self, option: str, value: float) -> None:
        self.values[option] = value
        self.log.append((option, value))

    def get_option(self, option: str) -> float:
        return self.values[option]


def test_realsense_day5_converts_exposure_times_per_sensor(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The D435i colour sensor gets 2000 us as option value 20, not 2000 (0.2 s)."""
    from types import SimpleNamespace

    from dpt.platform.capture import realsense

    rs = SimpleNamespace(
        option=SimpleNamespace(exposure="exposure", enable_auto_exposure="auto"),
        stream=SimpleNamespace(color="color", depth="depth", infrared="infrared"),
        camera_info=SimpleNamespace(name="name"),
    )
    stereo = _StubSensor("Stereo Module", ("depth", "infrared"), 165000.0, 8500.0)
    rgb = _StubSensor("RGB Camera", ("color",), 10000.0, 156.0)

    class _Dev(FakeDevice):
        def __init__(self, camera: str, serial: str | None = None, streams: object = ()) -> None:
            super().__init__(camera, n_frames=60)

        def sdk_device(self) -> SimpleNamespace:
            return SimpleNamespace(query_sensors=lambda: [stereo, rgb])

    ticks = iter(range(10**6))
    monkeypatch.setattr(realsense, "require_realsense", lambda: rs)
    monkeypatch.setattr(realsense, "RealSenseDevice", _Dev)
    monkeypatch.setattr(day5, "time", SimpleNamespace(monotonic=lambda: next(ticks) * 0.25))
    _, info, segs = day5.run_realsense_day5(
        "global", seconds_auto=0.5, manual_exposures_us=(2000, 8000), seconds_per_exposure=0.5
    )
    assert [s.option_values for s in segs] == [
        {},
        {"depth": 2000.0, "infrared": 2000.0, "color": 20.0},
        {"depth": 8000.0, "infrared": 8000.0, "color": 80.0},
    ]
    assert ("exposure", 20.0) in rgb.log and ("exposure", 2000.0) not in rgb.log
    assert rgb.values["auto"] == 1.0 and stereo.values["auto"] == 1.0  # auto restored
    opt = info.extra["exposure_option"]
    assert opt["RGB Camera"]["unit_us_assumed"] == 100.0 and opt["RGB Camera"]["default"] == 156.0
    assert opt["Stereo Module"]["unit_us_assumed"] == 1.0
