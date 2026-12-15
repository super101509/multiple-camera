"""The fake device imitates librealsense timing semantics and injects faults on request."""

from __future__ import annotations

import numpy as np

from dpt.platform.capture.clock import FakeClock
from dpt.platform.capture.fake import FakeDevice, FakeFaults
from dpt.platform.capture.frame import Device, StreamSpec
from tests.platform.capture.helpers import collect


def _ticks(frames, stream):  # type: ignore[no-untyped-def]
    return [f.extra_metadata["fake_tick"] for f in frames if f.stream == stream]


def test_fake_device_satisfies_the_protocol() -> None:
    assert isinstance(FakeDevice("wrist"), Device)


def test_fake_frames_are_stamped_at_true_mid_exposure_across_the_clock_wrap() -> None:
    clock = FakeClock()
    dev = FakeDevice("wrist", clock=clock, n_frames=45, exposure_us=(2000, 9000, 4000))
    frames = collect(dev)
    assert len(frames) == 90
    for f in frames:
        assert f.t_source == "device_mid_exposure" and f.mid_exposure_method == "sensor_timestamp"
        k = f.extra_metadata["fake_tick"]
        assert f.t_mono_ns == dev.true_mid_exposure_mono_ns(k)
        assert f.t_ns == clock.realtime_at(f.t_mono_ns)
        assert 0 < f.t_arrival_ns - f.t_ns < 50_000_000
    fts = np.array([f.frame_timestamp_us for f in frames if f.stream == "color"])
    assert np.any(np.diff(fts) < 0), "the 32-bit device clock should wrap in this window"
    depth = [f for f in frames if f.stream == "depth"]
    assert all(f.depth_scale_m == 1e-3 and f.data is not None for f in depth)
    assert depth[0].data.dtype == np.uint16
    assert dev.metadata_support().complete()


def test_fake_faults_change_exactly_the_requested_frames() -> None:
    faults = FakeFaults(
        drop_frames=frozenset({3}),
        missing_metadata=frozenset({5}),
        wrong_domain=frozenset({7}),
        timestamp_backsteps={9: 40_000_000},
        usb_descriptor="2.1",
        streams=frozenset({"color"}),
    )
    dev = FakeDevice("global", n_frames=12, faults=faults, with_data=False)
    frames = collect(dev)
    assert 3 not in _ticks(frames, "color") and 3 not in _ticks(frames, "depth")
    color = {f.extra_metadata["fake_tick"]: f for f in frames if f.stream == "color"}
    depth = {f.extra_metadata["fake_tick"]: f for f in frames if f.stream == "depth"}
    assert color[5].frame_counter is None and color[5].timestamp_domain == "system_time"
    assert color[5].t_source == "host_arrival" and color[5].metadata_missing
    assert depth[5].frame_counter == 5 and depth[5].t_source == "device_mid_exposure"
    assert color[7].timestamp_domain == "hardware_clock" and color[7].t_source == "host_arrival"
    assert color[9].t_ns < color[8].t_ns  # 40 ms back: earlier than the previous frame
    assert dev.usb_descriptor() == "2.1" and dev.info().usb_descriptor == "2.1"
    assert not dev.metadata_support().complete()
    assert dev.metadata_support().missing() == {"color": list(dev.REQUIRED_METADATA)}


def test_fake_device_streams_and_stop() -> None:
    dev = FakeDevice(
        "wrist",
        streams=(StreamSpec("depth", 32, 24, 15),),
        depth_scale_m=1e-4,
        n_frames=None,
    )
    dev.start()
    it = dev.frames()
    first = [next(it) for _ in range(3)]
    dev.stop()
    assert list(it) == []
    assert [f.stream for f in first] == ["depth"] * 3
    assert first[1].t_mono_ns - first[0].t_mono_ns == round(1e9 / 15)
    assert first[0].data.shape == (24, 32) and first[0].depth_scale_m == 1e-4


def test_live_fake_clock_paces_in_real_time() -> None:
    clock = FakeClock(live=True)
    dev = FakeDevice("wrist", clock=clock, n_frames=3, with_data=False)
    frames = collect(dev)
    now = clock.now().mono_ns
    assert len(frames) == 6
    assert frames[-1].t_arrival_mono_ns <= now
    assert now - frames[-1].t_arrival_mono_ns < 1_000_000_000
