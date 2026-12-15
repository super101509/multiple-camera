"""Host clocks, mid-exposure conversion and Frame construction (README section 5)."""

from __future__ import annotations

import time

import numpy as np
import pytest

from dpt.platform.capture.clock import ClockSample, FakeClock, SystemClock
from dpt.platform.capture.frame import (
    DeviceInfo,
    MetadataTally,
    StreamSpec,
    depth_to_m,
    make_frame,
    parse_stream_spec,
)
from dpt.platform.capture.timing import (
    DEVICE_CLOCK_WRAP_US,
    mono_for_realtime,
    to_mid_exposure_ns,
    wrap_diff_us,
)

ARRIVAL = ClockSample(realtime_ns=1_765_756_800_050_000_000, mono_ns=1_000_050_000_000)


def test_system_clock_reads_both_clocks() -> None:
    c = SystemClock()
    a = c.now()
    b = c.now()
    assert b.mono_ns >= a.mono_ns
    assert abs(a.realtime_ns - time.time_ns()) < 1_000_000_000
    assert abs(a.mono_ns - time.clock_gettime_ns(time.CLOCK_MONOTONIC)) < 1_000_000_000
    assert a.bracket_ns >= 0


def test_fake_clock_steps_and_simulated_sleep() -> None:
    c = FakeClock([(1_000_000_000, 5_000_000)])
    t0 = c.now()
    assert (t0.realtime_ns, t0.mono_ns) == (FakeClock.SIM_REALTIME0_NS, FakeClock.SIM_MONO0_NS)
    c.sleep_until(t0.mono_ns + 2_000_000_000)
    t1 = c.now()
    assert t1.mono_ns - t0.mono_ns == 2_000_000_000
    assert t1.offset_ns - t0.offset_ns == 5_000_000  # the REALTIME step
    c.sleep_until(t0.mono_ns)  # a simulated clock never runs backwards
    assert c.now() == t1
    f = c.fork()
    assert f.now().mono_ns == t0.mono_ns and f.steps == c.steps


def test_wrap_diff_folds_the_32_bit_device_clock() -> None:
    assert wrap_diff_us(1000, 400) == 600
    assert wrap_diff_us(5, DEVICE_CLOCK_WRAP_US - 10) == 15
    assert wrap_diff_us(DEVICE_CLOCK_WRAP_US - 10, 5) == -15


def test_mid_exposure_readout_start_uses_sensor_timestamp() -> None:
    t, m = to_mid_exposure_ns(
        10_000_000,
        "readout_start",
        frame_timestamp_us=5000,
        sensor_timestamp_us=3000,
        actual_exposure_us=4000,
    )
    assert (t, m) == (8_000_000, "sensor_timestamp")
    t, _ = to_mid_exposure_ns(
        10_000_000,
        "readout_start",
        frame_timestamp_us=500,
        sensor_timestamp_us=DEVICE_CLOCK_WRAP_US - 1500,  # SENSOR_TS before the wrap
    )
    assert t == 8_000_000


@pytest.mark.parametrize(
    ("reference", "kwargs", "expected"),
    [
        ("readout_start", {"actual_exposure_us": 4000}, (8_000_000, "half_exposure")),
        ("readout_start", {}, (None, "none")),
        ("end_of_exposure", {"actual_exposure_us": 4000}, (8_000_000, "half_exposure")),
        ("end_of_exposure", {}, (None, "none")),
        ("middle_of_exposure", {}, (10_000_000, "as_stamped")),
        ("start_of_exposure", {"actual_exposure_us": 4000}, (12_000_000, "plus_half_exposure")),
    ],
)
def test_mid_exposure_other_references(reference: str, kwargs: dict, expected: tuple) -> None:
    assert to_mid_exposure_ns(10_000_000, reference, **kwargs) == expected


def test_mid_exposure_rejects_unknown_reference() -> None:
    with pytest.raises(ValueError):
        to_mid_exposure_ns(0, "shutter")


def _frame(**kw):  # type: ignore[no-untyped-def]
    args = dict(
        camera="wrist",
        stream="color",
        arrival=ARRIVAL,
        t_sdk_ns=ARRIVAL.realtime_ns - 10_000_000,
        timestamp_domain="global_time",
        frame_counter=7,
        frame_timestamp_us=123_456,
        sensor_timestamp_us=121_456,
        actual_exposure_us=4000,
        required_metadata=(
            "frame_counter",
            "frame_timestamp",
            "sensor_timestamp",
            "actual_exposure",
        ),
    )
    args.update(kw)
    return make_frame(**args)


def test_make_frame_device_time_at_mid_exposure() -> None:
    f = _frame()
    assert f.t_source == "device_mid_exposure"
    assert f.mid_exposure_method == "sensor_timestamp"
    assert f.t_ns == ARRIVAL.realtime_ns - 12_000_000
    assert f.t_mono_ns == f.t_ns - ARRIVAL.offset_ns == mono_for_realtime(f.t_ns, ARRIVAL)
    assert f.metadata_missing == () and f.has_device_time


def test_make_frame_without_metadata_keeps_sdk_time_uncorrected() -> None:
    f = _frame(frame_timestamp_us=None, sensor_timestamp_us=None, actual_exposure_us=None)
    assert f.t_source == "device_uncorrected" and f.t_ns == f.t_sdk_ns
    assert set(f.metadata_missing) == {"frame_timestamp", "sensor_timestamp", "actual_exposure"}


@pytest.mark.parametrize("domain", ["system_time", "hardware_clock", "unknown"])
def test_make_frame_other_domains_fall_back_to_host_arrival(domain: str) -> None:
    f = _frame(timestamp_domain=domain)
    assert f.t_source == "host_arrival"
    assert (f.t_ns, f.t_mono_ns) == (ARRIVAL.realtime_ns, ARRIVAL.mono_ns)
    assert f.t_device_mid_ns is None


def test_make_frame_depth_needs_device_depth_scale() -> None:
    with pytest.raises(ValueError, match="ADR-031"):
        _frame(stream="depth")
    raw = np.full((4, 6), 500, np.uint16)
    f = _frame(stream="depth", depth_scale_m=1e-4, data=raw)
    assert (f.width, f.height) == (6, 4)
    np.testing.assert_allclose(f.depth_m(), 0.05, rtol=1e-6)
    with pytest.raises(ValueError):
        _frame(data=np.zeros((4, 6, 3), np.uint8), width=640, height=480)
    with pytest.raises(ValueError):
        _frame(camera="head")


def test_depth_to_m_marks_zero_as_missing() -> None:
    raw = np.array([[0, 1000], [65535, 1]], np.uint16)
    m = depth_to_m(raw, 1e-3)
    assert m.dtype == np.float32 and np.isnan(m[0, 0])
    np.testing.assert_allclose(m[0, 1], 1.0)
    np.testing.assert_allclose(m[1, 0], 65.535, rtol=1e-6)
    with pytest.raises(ValueError):
        depth_to_m(raw, 0.0)
    with pytest.raises(ValueError):
        depth_to_m(raw.astype(np.int32), 1e-3)


def test_stream_spec_and_device_info_round_trip() -> None:
    assert parse_stream_spec("depth", "848x480@30") == StreamSpec("depth", 848, 480, 30)
    with pytest.raises(ValueError):
        parse_stream_spec("color", "848x480")
    info = DeviceInfo(
        camera="wrist",
        backend="realsense",
        usb_descriptor="3.2",
        depth_scale_m=1e-4,
        required_metadata=("frame_counter",),
        streams=(StreamSpec("depth", 848, 480, 30),),
        extra={"global_time_enabled": {"Stereo Module": 1.0}},
    )
    assert DeviceInfo.from_dict(info.to_dict()) == info


def test_metadata_tally_reports_missing_keys() -> None:
    tally = MetadataTally()
    tally.update(_frame())
    tally.update(_frame(sensor_timestamp_us=None))
    rep = tally.report()
    assert rep.frames == {"color": 2}
    assert rep.fraction("color", "sensor_timestamp") == 0.5
    assert rep.missing() == {"color": ["sensor_timestamp"]}
    assert not rep.complete()
    assert type(rep).from_dict(rep.to_dict()) == rep
