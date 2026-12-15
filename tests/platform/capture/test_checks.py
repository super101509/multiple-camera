"""README section 5 checks: every injected fault is caught and its samples are flagged."""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest

from dpt.platform.capture.checks import (
    CLOCK_STEP_THRESHOLD_NS,
    FLAG_AFTER_GAP,
    FLAG_CLOCK_STEP,
    FLAG_HOST_TIMESTAMP,
    FLAG_NO_METADATA,
    FLAG_NON_MONOTONIC,
    FLAG_SLOW_ROUND_TRIP,
    FLAG_UNEXPECTED_DOMAIN,
    TIMING_CRITICAL_MASK,
    check_clock_steps,
    check_counter_gaps,
    check_depth_scale,
    check_joint_round_trip,
    check_metadata,
    check_monotonic,
    check_timestamp_domain,
    check_usb3,
    clock_step_mask,
    counter_gaps,
    describe_flags,
    find_clock_steps,
    parse_usb_major,
    run_episode_checks,
)
from dpt.platform.capture.clock import FakeClock
from dpt.platform.capture.fake import FakeDevice, FakeFaults
from dpt.platform.recorder.joints import FakeJointReader
from tests.platform.capture.helpers import collect, columns, joint_times, read_all

N_FRAMES = 60  # 2 s at 30 fps


# -- unit checks ------------------------------------------------------------------------------
def test_usb3_rule() -> None:
    assert parse_usb_major("3.2") == 3 and parse_usb_major("USB3.0") == 3
    assert parse_usb_major("2.1") == 2 and parse_usb_major(None) is None
    assert check_usb3("3.2").passed is True
    assert check_usb3("2.1").passed is False
    assert check_usb3(None).passed is False  # unknown cannot be verified


def test_monotonic_rule_rejects_repeats_and_steps_back() -> None:
    assert check_monotonic([1, 2, 3]).passed
    r = check_monotonic([1, 2, 2, 5, 4])
    assert not r.passed and r.value == 2
    assert r.flagged is not None and list(np.flatnonzero(r.flagged)) == [2, 4]


def test_counter_gap_rule_threshold_is_0_1_percent() -> None:
    n_missing, n_expected, after_gap, anomaly = counter_gaps([0, 1, 2, 4, 5])
    assert (n_missing, n_expected) == (1, 6)
    assert list(np.flatnonzero(after_gap)) == [3] and not anomaly.any()
    ok = np.delete(np.arange(2001), [500])  # 1 of 2001 missing: 0.05 %
    assert check_counter_gaps(ok).passed
    bad = np.delete(np.arange(2001), [500, 900, 1300])  # 0.15 %
    assert not check_counter_gaps(bad).passed
    assert not check_counter_gaps([0, 1, 1, 2]).passed  # repeated counter
    valid = np.array([True, False, True])
    assert counter_gaps([0, -1, 2], valid)[:2] == (1, 3)


def test_timestamp_domain_and_metadata_rules() -> None:
    r = check_timestamp_domain(["global_time", "system_time", "global_time"], "global_time")
    assert not r.passed and r.value == 1 and r.flagged is not None and r.flagged[1]
    assert check_timestamp_domain(["global_time"] * 3, "global_time").passed
    assert check_metadata([False, False]).passed
    r = check_metadata([False, True])
    assert not r.passed and r.flagged is not None and r.flagged[1]


def test_clock_step_rule_flags_steps_over_1_ms_in_either_direction() -> None:
    mono = np.arange(0, 10) * 100_000_000
    offset = np.zeros(10, np.int64)
    offset[6:] = 1_500_000
    steps = find_clock_steps(mono + offset, mono)
    assert len(steps) == 1 and steps[0].step_ns == 1_500_000
    assert (steps[0].mono_before_ns, steps[0].mono_after_ns) == (500_000_000, 600_000_000)
    assert find_clock_steps(mono - offset, mono)[0].step_ns == -1_500_000
    small = np.where(np.arange(10) >= 6, CLOCK_STEP_THRESHOLD_NS, 0)  # exactly 1 ms: allowed
    assert find_clock_steps(mono + small, mono) == []
    res, _ = check_clock_steps(mono + offset, mono)
    assert not res.passed and res.flagged is not None
    assert list(np.flatnonzero(res.flagged)) == [5, 6, 7, 8, 9]  # window until the end
    settled = clock_step_mask(mono, steps, settle_ns=150_000_000)
    assert list(np.flatnonzero(settled)) == [5, 6, 7]


def test_joint_round_trip_rule_is_p99_below_5_ms() -> None:
    req = np.arange(1000, dtype=np.int64) * 10_000_000
    rtt = np.full(1000, 1_500_000, np.int64)
    rtt[::200] = 8_000_000  # 0.5 % slow: P99 still fast
    assert check_joint_round_trip(req, req + rtt).passed
    rtt[::50] = 8_000_000  # 2 % slow: P99 is slow
    r = check_joint_round_trip(req, req + rtt)
    assert not r.passed and r.flagged is not None and r.flagged.sum() == 20


def test_depth_scale_rule() -> None:
    assert check_depth_scale([1e-4, 1e-4], 1e-4).passed
    assert not check_depth_scale([1e-4, 1e-3], 1e-4).passed
    assert not check_depth_scale([1e-4], None).passed


def test_describe_flags() -> None:
    assert describe_flags(FLAG_NO_METADATA | FLAG_CLOCK_STEP) == ["no_metadata", "clock_step"]
    assert describe_flags(0) == []


# -- fault injection through run_episode_checks -------------------------------------------
def _episode(
    *,
    faults: FakeFaults | None = None,
    steps: tuple[tuple[int, int], ...] = (),
    slow_reads: dict[int, int] | None = None,
) -> tuple[Any, dict[str, np.ndarray], Any]:
    clock = FakeClock(steps)
    frames, infos = {}, {}
    for cam, f in (("global", None), ("wrist", faults)):
        dev = FakeDevice(cam, clock=clock.fork(), n_frames=N_FRAMES, faults=f, with_data=False)
        frames[cam] = columns(collect(dev))
        infos[cam] = dev.info()
    samples = read_all(FakeJointReader(clock=clock.fork(), slow_reads=slow_reads), 200)
    res = run_episode_checks(frames, infos, joint_times(samples))
    return res, frames, samples


def _results(res: Any, name: str, scope_prefix: str = "") -> list[Any]:
    return [r for r in res.report.get(name) if r.scope.startswith(scope_prefix)]


def test_clean_fake_episode_passes_every_gating_check() -> None:
    res, frames, _ = _episode()
    assert res.report.passed, res.report.summary_lines()
    for cam in frames:
        assert res.timing_ok(cam).all()
    assert res.joint_flags is not None and not res.joint_flags.any()


FAULT_CASES = {
    "frame drops": (
        FakeFaults(drop_frames=frozenset({10, 11, 40})),
        "counter_gaps",
        FLAG_AFTER_GAP,
        False,
    ),
    "missing metadata": (
        FakeFaults(missing_metadata=frozenset({12})),
        "metadata",
        FLAG_NO_METADATA | FLAG_HOST_TIMESTAMP,
        True,
    ),
    "wrong timestamp domain": (
        FakeFaults(wrong_domain=frozenset({20})),
        "timestamp_domain",
        FLAG_UNEXPECTED_DOMAIN | FLAG_HOST_TIMESTAMP,
        True,
    ),
    "timestamp going back": (
        FakeFaults(timestamp_backsteps={30: 50_000_000}),
        "monotonic",
        FLAG_NON_MONOTONIC,
        True,
    ),
}


@pytest.mark.parametrize("case", list(FAULT_CASES))
def test_injected_frame_fault_is_caught_and_flagged(case: str) -> None:
    faults, check, flag, timing_critical = FAULT_CASES[case]
    res, frames, _ = _episode(faults=faults)
    assert not res.report.passed
    failed = {(r.name, r.scope.split("/")[0]) for r in res.report.failed()}
    assert (check, "wrist") in failed
    assert not any(cam == "global" for _, cam in failed), "the clean camera must still pass"
    flagged = (res.frame_flags["wrist"] & flag) == flag
    assert flagged.any()
    if timing_critical:
        assert not res.timing_ok("wrist")[flagged].any()
    assert res.timing_ok("global").all()


def test_usb2_enumeration_is_caught() -> None:
    res, _, _ = _episode(faults=FakeFaults(usb_descriptor="2.1"))
    (usb,) = _results(res, "usb3", "wrist")
    assert usb.passed is False and "USB 3" in usb.detail
    assert [r.name for r in res.report.failed()] == ["usb3"]


def test_realtime_step_flags_the_window_until_the_end() -> None:
    res, frames, samples = _episode(steps=((1_000_000_000, 5_000_000),))
    (step,) = _results(res, "clock_steps")
    assert step.passed is False and len(res.clock_steps) == 1
    assert res.clock_steps[0].step_ns == 5_000_000
    for cam, cols in frames.items():
        flagged = (res.frame_flags[cam] & FLAG_CLOCK_STEP) != 0
        after = cols.t_arrival_mono_ns >= res.clock_steps[0].mono_after_ns
        before = cols.t_arrival_mono_ns < res.clock_steps[0].mono_before_ns
        assert after.any() and before.any()
        assert flagged[after].all() and not flagged[before].any()
        assert not res.timing_ok(cam)[after].any()
        assert res.timing_ok(cam)[~flagged].all()
    assert res.joint_flags is not None
    t_req = np.array([s.t_request_mono_ns for s in samples])
    assert (
        (res.joint_flags[t_req > res.clock_steps[0].mono_after_ns] & FLAG_CLOCK_STEP) != 0
    ).all()


def test_slow_joint_round_trips_are_caught() -> None:
    slow = {i: 6_000_000 for i in range(0, 200, 40)}  # 5 of 200 = 2.5 %
    res, _, _ = _episode(slow_reads=slow)
    (rtt,) = _results(res, "joint_round_trip_p99")
    assert rtt.passed is False
    assert res.joint_flags is not None
    assert sorted(np.flatnonzero(res.joint_flags & FLAG_SLOW_ROUND_TRIP)) == sorted(slow)


def test_frames_without_metadata_are_kept_out_of_timing_critical_use() -> None:
    res, frames, _ = _episode(faults=FakeFaults(missing_metadata=frozenset({5, 6})))
    cols = frames["wrist"]
    no_md = cols.metadata_missing
    assert no_md.sum() == 4  # colour and depth of two ticks
    assert ((res.frame_flags["wrist"][no_md] & TIMING_CRITICAL_MASK) != 0).all()
    assert not res.timing_ok("wrist")[no_md].any()
    assert res.timing_ok("wrist")[~no_md].all()  # the frames around them stay usable
