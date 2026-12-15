"""Integrity checks of captured frames and joint samples (README section 5).

The rules, all provisional until G0 (README section 5: "Every threshold is provisional"):

* the D405 (and, for G0-lite, the G camera) enumerates as USB 3.x;
* timestamps are monotonic (strictly increasing per stream);
* frame-counter gaps < 0.1 % ("counter gaps < 0.1 %", timing thresholds of M0.4);
* every frame is in the expected timestamp domain ("reject frames from unexpected timestamp
  domains");
* any ``REALTIME - MONOTONIC`` step over 1 ms flags the window (ADR-027);
* joint round trip P99 <= 5 ms;
* frames without metadata are flagged and kept out of timing-critical use.

Episode-level integrity (README "Recording format") adds sha256 for every file and the
LeRobot depth round trip; the first lives in :mod:`dpt.platform.recorder.integrity`, the
second is not applicable until the LeRobot copy exists (WP1).

Per-frame results are a bit mask (``FLAG_*``); a frame is fit for timing-critical use iff
``flags & TIMING_CRITICAL_MASK == 0`` (column ``timing_ok`` in the sidecars).
"""

from __future__ import annotations

import re
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dpt.platform.capture.frame import DeviceInfo, Frame

__all__ = [
    "CLOCK_STEP_THRESHOLD_NS",
    "COUNTER_GAP_MAX_FRACTION",
    "JOINT_RTT_P99_MAX_NS",
    "FLAG_NO_METADATA",
    "FLAG_UNEXPECTED_DOMAIN",
    "FLAG_NON_MONOTONIC",
    "FLAG_CLOCK_STEP",
    "FLAG_HOST_TIMESTAMP",
    "FLAG_NO_MID_EXPOSURE",
    "FLAG_AFTER_GAP",
    "FLAG_COUNTER_ANOMALY",
    "FLAG_SLOW_ROUND_TRIP",
    "TIMING_CRITICAL_MASK",
    "FLAG_NAMES",
    "describe_flags",
    "CheckResult",
    "CheckReport",
    "ClockStep",
    "FrameColumns",
    "JointTimes",
    "EpisodeChecks",
    "parse_usb_major",
    "check_usb3",
    "check_monotonic",
    "counter_gaps",
    "check_counter_gaps",
    "check_timestamp_domain",
    "find_clock_steps",
    "clock_step_mask",
    "check_clock_steps",
    "check_joint_round_trip",
    "check_metadata",
    "check_depth_scale",
    "frame_flags",
    "run_episode_checks",
]

I64 = NDArray[np.int64]
Bool = NDArray[np.bool_]

#: README section 5: "any REALTIME - MONOTONIC step over 1 ms flags the window".
CLOCK_STEP_THRESHOLD_NS = 1_000_000
#: README section 5: "counter gaps < 0.1 %".
COUNTER_GAP_MAX_FRACTION = 0.001
#: README section 5: "joint round trip P99 <= 5 ms".
JOINT_RTT_P99_MAX_NS = 5_000_000

FLAG_NO_METADATA = 1 << 0  # a required metadata key is missing
FLAG_UNEXPECTED_DOMAIN = 1 << 1  # timestamp domain differs from the expected one
FLAG_NON_MONOTONIC = 1 << 2  # t_ns not after the previous frame of the stream
FLAG_CLOCK_STEP = 1 << 3  # stamped inside a REALTIME - MONOTONIC step window
FLAG_HOST_TIMESTAMP = 1 << 4  # t_ns is host arrival although a device time was expected
FLAG_NO_MID_EXPOSURE = 1 << 5  # device time could not be converted to mid-exposure
FLAG_AFTER_GAP = 1 << 6  # frame counter skipped before this frame (informational)
FLAG_COUNTER_ANOMALY = 1 << 7  # frame counter repeated or went backwards (informational)
FLAG_SLOW_ROUND_TRIP = 1 << 8  # joint sample with round trip above the P99 limit (informational)

#: Flags that keep a sample out of timing-critical use (README section 5).
TIMING_CRITICAL_MASK = (
    FLAG_NO_METADATA
    | FLAG_UNEXPECTED_DOMAIN
    | FLAG_NON_MONOTONIC
    | FLAG_CLOCK_STEP
    | FLAG_HOST_TIMESTAMP
    | FLAG_NO_MID_EXPOSURE
)

FLAG_NAMES: dict[int, str] = {
    FLAG_NO_METADATA: "no_metadata",
    FLAG_UNEXPECTED_DOMAIN: "unexpected_domain",
    FLAG_NON_MONOTONIC: "non_monotonic",
    FLAG_CLOCK_STEP: "clock_step",
    FLAG_HOST_TIMESTAMP: "host_timestamp",
    FLAG_NO_MID_EXPOSURE: "no_mid_exposure",
    FLAG_AFTER_GAP: "after_gap",
    FLAG_COUNTER_ANOMALY: "counter_anomaly",
    FLAG_SLOW_ROUND_TRIP: "slow_round_trip",
}


def describe_flags(flags: int) -> list[str]:
    """Names of the bits set in ``flags``."""
    return [name for bit, name in FLAG_NAMES.items() if flags & bit]


@dataclass(frozen=True)
class CheckResult:
    """Outcome of one check.

    ``passed`` is None when the check does not apply (for example the joint round trip of a
    camera-only recording) or is inconclusive. Only ``gating`` checks decide
    :attr:`CheckReport.passed`. ``flagged`` marks the input rows the check flagged.
    """

    name: str
    passed: bool | None
    scope: str = ""
    value: float | int | str | None = None
    threshold: float | int | str | None = None
    detail: str = ""
    gating: bool = True
    readme: str = "section 5"
    flagged: Bool | None = field(default=None, repr=False, compare=False)

    @property
    def n_flagged(self) -> int:
        return 0 if self.flagged is None else int(np.count_nonzero(self.flagged))

    def to_dict(self) -> dict[str, Any]:
        value = self.value
        if isinstance(value, float | np.floating):
            value = None if not np.isfinite(value) else float(value)
        elif isinstance(value, np.integer):
            value = int(value)
        return {
            "name": self.name,
            "scope": self.scope,
            "passed": self.passed,
            "gating": self.gating,
            "value": value,
            "threshold": self.threshold,
            "n_flagged": self.n_flagged,
            "detail": self.detail,
            "readme": self.readme,
        }


@dataclass
class CheckReport:
    """A list of :class:`CheckResult`; passes iff no gating check failed."""

    results: list[CheckResult] = field(default_factory=list)

    @property
    def passed(self) -> bool:
        return not self.failed()

    def failed(self) -> list[CheckResult]:
        return [r for r in self.results if r.gating and r.passed is False]

    def get(self, name: str, scope: str | None = None) -> list[CheckResult]:
        return [r for r in self.results if r.name == name and (scope is None or r.scope == scope)]

    def extend(self, results: Iterable[CheckResult]) -> None:
        self.results.extend(results)

    def to_dict(self) -> dict[str, Any]:
        return {"passed": self.passed, "results": [r.to_dict() for r in self.results]}

    def summary_lines(self) -> list[str]:
        """One human-readable line per check."""
        out = []
        for r in self.results:
            status = {True: "PASS", False: "FAIL", None: "n/a "}[r.passed]
            tag = "" if r.gating else " (info)"
            val = "" if r.value is None else f" value={r.to_dict()['value']}"
            thr = "" if r.threshold is None else f" limit={r.threshold}"
            flg = f" flagged={r.n_flagged}" if r.n_flagged else ""
            out.append(f"{status} {r.name}[{r.scope}]{tag}{val}{thr}{flg} {r.detail}".rstrip())
        return out


# -- USB -------------------------------------------------------------------------------------
_USB_RE = re.compile(r"(\d+)(?:\.(\d+))?")


def parse_usb_major(descriptor: str | None) -> int | None:
    """Major USB version from a descriptor such as ``"3.2"`` (librealsense
    ``usb_type_descriptor``) or ``"USB3.0"`` (Orbbec connection type; format UNVERIFIED)."""
    if descriptor is None:
        return None
    m = _USB_RE.search(str(descriptor))
    return None if m is None else int(m.group(1))


def check_usb3(descriptor: str | None, scope: str = "") -> CheckResult:
    """The camera must enumerate as USB 3.x (README section 5, integrity checks; G0-lite)."""
    major = parse_usb_major(descriptor)
    if major is None:
        return CheckResult(
            "usb3", False, scope, descriptor, ">= 3", "USB type unknown: cannot verify USB 3"
        )
    ok = major >= 3
    return CheckResult(
        "usb3",
        ok,
        scope,
        descriptor,
        ">= 3",
        "" if ok else "enumerated below USB 3: fix the USB topology (own controller, no hub)",
    )


# -- monotonic timestamps ----------------------------------------------------------------------
def check_monotonic(
    t_ns: Sequence[int] | I64, scope: str = "", name: str = "monotonic"
) -> CheckResult:
    """Timestamps must be strictly increasing; flags each sample not after its predecessor.

    librealsense holds the previous global timestamp after small backward steps of its clock fit
    (``enforce_monotonicity`` in ``global_timestamp_reader.cpp``, master 2026-12-15), so equal
    consecutive stamps are possible and are flagged too.
    """
    t = np.asarray(t_ns, dtype=np.int64)
    flagged = np.zeros(t.shape, dtype=bool)
    if t.size > 1:
        flagged[1:] = np.diff(t) <= 0
    n = int(flagged.sum())
    return CheckResult(
        name,
        n == 0,
        scope,
        n,
        0,
        f"{n} of {t.size} timestamps not strictly after their predecessor" if n else "",
        flagged=flagged,
    )


# -- frame counters ----------------------------------------------------------------------------
def counter_gaps(
    counter: Sequence[int] | I64, valid: Sequence[bool] | Bool | None = None
) -> tuple[int, int, Bool, Bool]:
    """Missing frames from a per-stream frame counter.

    Returns ``(n_missing, n_expected, after_gap, anomaly)``: ``n_expected = n_received +
    n_missing`` over the valid counters; ``after_gap`` marks frames that follow a gap;
    ``anomaly`` marks frames whose counter repeats or goes backwards (a stream restart or a
    duplicate). Frames with ``valid == False`` (no counter) are ignored.
    """
    c = np.asarray(counter, dtype=np.int64)
    v = np.ones(c.shape, dtype=bool) if valid is None else np.asarray(valid, dtype=bool)
    after_gap = np.zeros(c.shape, dtype=bool)
    anomaly = np.zeros(c.shape, dtype=bool)
    idx = np.flatnonzero(v)
    if idx.size == 0:
        return 0, 0, after_gap, anomaly
    d = np.diff(c[idx])
    gap = d > 1
    after_gap[idx[1:][gap]] = True
    anomaly[idx[1:][d <= 0]] = True
    n_missing = int(np.sum(d[gap] - 1))
    return n_missing, int(idx.size) + n_missing, after_gap, anomaly


def check_counter_gaps(
    counter: Sequence[int] | I64,
    valid: Sequence[bool] | Bool | None = None,
    scope: str = "",
    max_fraction: float = COUNTER_GAP_MAX_FRACTION,
) -> CheckResult:
    """Counter gaps must stay below ``max_fraction`` (0.1 %) and counters must increase."""
    n_missing, n_expected, after_gap, anomaly = counter_gaps(counter, valid)
    n_anom = int(anomaly.sum())
    if n_expected == 0:
        return CheckResult(
            "counter_gaps", False, scope, None, f"< {max_fraction}", "no frame counters"
        )
    frac = n_missing / n_expected
    ok = frac < max_fraction and n_anom == 0
    detail = f"{n_missing} missing of {n_expected} expected"
    n_unknown = 0 if valid is None else int(np.size(valid) - np.count_nonzero(valid))
    if n_unknown:
        detail += f" ({n_unknown} frames without a counter count as missing)"
    if n_anom:
        detail += f"; {n_anom} counters repeated or went backwards"
    return CheckResult(
        "counter_gaps",
        ok,
        scope,
        frac,
        f"< {max_fraction}",
        detail,
        flagged=after_gap | anomaly,
    )


# -- timestamp domain --------------------------------------------------------------------------
def check_timestamp_domain(
    domains: Sequence[str] | NDArray[Any], expected: str, scope: str = ""
) -> CheckResult:
    """Every frame must carry the expected timestamp domain (``global_time`` for the SDK
    cameras); others are flagged and rejected from timing-critical use (README section 5)."""
    d = np.asarray(domains, dtype=object)
    flagged = d != expected
    n = int(flagged.sum())
    found = sorted({str(x) for x in d[flagged]})
    return CheckResult(
        "timestamp_domain",
        n == 0,
        scope,
        n,
        expected,
        f"{n} of {d.size} frames in {found}" if n else "",
        flagged=flagged,
    )


# -- REALTIME - MONOTONIC steps --------------------------------------------------------------
@dataclass(frozen=True)
class ClockStep:
    """A jump of ``REALTIME - MONOTONIC`` between two consecutive clock samples."""

    mono_before_ns: int
    mono_after_ns: int
    step_ns: int

    def to_dict(self) -> dict[str, int]:
        return {
            "mono_before_ns": self.mono_before_ns,
            "mono_after_ns": self.mono_after_ns,
            "step_ns": self.step_ns,
        }


def find_clock_steps(
    realtime_ns: Sequence[int] | I64,
    mono_ns: Sequence[int] | I64,
    threshold_ns: int = CLOCK_STEP_THRESHOLD_NS,
) -> list[ClockStep]:
    """Steps of ``REALTIME - MONOTONIC`` larger than ``threshold_ns`` (strictly).

    The pairs (for example the host-arrival stamps of every frame and the request and response
    stamps of every joint sample) are sorted by MONOTONIC time first. Under slew-only chrony the
    offset is constant, so any jump is a step (README section 5; ADR-027).
    """
    rt = np.asarray(realtime_ns, dtype=np.int64)
    mo = np.asarray(mono_ns, dtype=np.int64)
    if rt.shape != mo.shape:
        raise ValueError("realtime_ns and mono_ns must have the same shape")
    if rt.size < 2:
        return []
    order = np.argsort(mo, kind="stable")
    rt, mo = rt[order], mo[order]
    d = np.diff(rt - mo)
    jumps = np.flatnonzero(np.abs(d) > threshold_ns)
    return [ClockStep(int(mo[i]), int(mo[i + 1]), int(d[i])) for i in jumps]


def clock_step_mask(
    mono_ns: Sequence[int] | I64,
    steps: Sequence[ClockStep],
    settle_ns: int | None = None,
) -> Bool:
    """Samples inside a flagged window: from the last sample before a step until
    ``settle_ns`` after the first sample after it (None: until the end of the recording).

    Samples after a step stay flagged because the SDK's device-to-host clock fit (librealsense
    global time) is built from past samples and re-converges only gradually; how long it takes
    is UNVERIFIED, so the default keeps every later sample out of timing-critical use.
    """
    m = np.asarray(mono_ns, dtype=np.int64)
    out = np.zeros(m.shape, dtype=bool)
    for s in steps:
        hi = np.iinfo(np.int64).max if settle_ns is None else s.mono_after_ns + int(settle_ns)
        out |= (m >= s.mono_before_ns) & (m <= hi)
    return out


def check_clock_steps(
    realtime_ns: Sequence[int] | I64,
    mono_ns: Sequence[int] | I64,
    scope: str = "episode",
    threshold_ns: int = CLOCK_STEP_THRESHOLD_NS,
) -> tuple[CheckResult, list[ClockStep]]:
    """No ``REALTIME - MONOTONIC`` step over 1 ms (README section 5); returns the steps too."""
    steps = find_clock_steps(realtime_ns, mono_ns, threshold_ns)
    rt = np.asarray(realtime_ns, dtype=np.int64)
    mo = np.asarray(mono_ns, dtype=np.int64)
    drift = int(np.ptp(rt - mo)) if rt.size else 0
    detail = (
        f"{len(steps)} step(s): " + ", ".join(f"{s.step_ns / 1e6:+.3f} ms" for s in steps)
        if steps
        else f"offset range {drift / 1e3:.1f} us"
    )
    res = CheckResult(
        "clock_steps",
        not steps,
        scope,
        max((abs(s.step_ns) for s in steps), default=0),
        f"<= {threshold_ns} ns",
        detail,
        flagged=clock_step_mask(mo, steps),
    )
    return res, steps


# -- joints ---------------------------------------------------------------------------------
def check_joint_round_trip(
    t_request_mono_ns: Sequence[int] | I64,
    t_response_mono_ns: Sequence[int] | I64,
    scope: str = "joints",
    p99_max_ns: int = JOINT_RTT_P99_MAX_NS,
) -> CheckResult:
    """Joint read round trip (response - request, on MONOTONIC) must have P99 <= 5 ms."""
    rtt = np.asarray(t_response_mono_ns, dtype=np.int64) - np.asarray(
        t_request_mono_ns, dtype=np.int64
    )
    if rtt.size == 0:
        return CheckResult(
            "joint_round_trip_p99", None, scope, None, p99_max_ns, "no joint samples"
        )
    if np.any(rtt < 0):
        return CheckResult(
            "joint_round_trip_p99",
            False,
            scope,
            None,
            p99_max_ns,
            "response stamped before request",
            flagged=rtt < 0,
        )
    p99 = float(np.percentile(rtt, 99.0))
    return CheckResult(
        "joint_round_trip_p99",
        p99 <= p99_max_ns,
        scope,
        p99,
        p99_max_ns,
        f"median {np.median(rtt) / 1e6:.3f} ms, P99 {p99 / 1e6:.3f} ms, n={rtt.size}",
        flagged=rtt > p99_max_ns,
    )


# -- metadata and depth scale -----------------------------------------------------------------
def check_metadata(missing: Sequence[bool] | Bool, scope: str = "") -> CheckResult:
    """Frames lacking required metadata are flagged and kept out of timing-critical use; the
    check fails if any frame lacks them (README section 5: kernel patch or RSUSB build)."""
    m = np.asarray(missing, dtype=bool)
    n = int(m.sum())
    return CheckResult(
        "metadata",
        n == 0 and m.size > 0,
        scope,
        n,
        0,
        (f"{n} of {m.size} frames without required metadata" if n else "")
        if m.size
        else "no frames",
        flagged=m,
    )


def check_depth_scale(
    depth_scale_m: Sequence[float] | NDArray[np.float64],
    session_value: float | None,
    scope: str = "",
) -> CheckResult:
    """Every depth frame carries the depth scale read from the device this session (ADR-031)."""
    s = np.asarray(depth_scale_m, dtype=np.float64)
    if session_value is None or not session_value > 0:
        return CheckResult(
            "depth_scale", False, scope, session_value, "> 0", "no depth scale read from device"
        )
    finite = np.isfinite(s)
    bad = ~finite | (s <= 0)
    bad[finite] |= ~np.isclose(s[finite], session_value, rtol=1e-6, atol=0.0)
    n = int(bad.sum())
    return CheckResult(
        "depth_scale",
        n == 0 and s.size > 0,
        scope,
        float(session_value),
        "per-frame == session value",
        f"{n} depth frames disagree with the session value" if n else "",
        flagged=bad,
    )


# -- per-frame columns and flags --------------------------------------------------------------
@dataclass
class FrameColumns:
    """Per-frame timing columns of one camera (all streams), in arrival order."""

    stream: NDArray[Any]
    t_ns: I64
    t_mono_ns: I64
    t_source: NDArray[Any]
    timestamp_domain: NDArray[Any]
    frame_counter: I64
    frame_counter_valid: Bool
    t_arrival_ns: I64
    t_arrival_mono_ns: I64
    depth_scale_m: NDArray[np.float64]
    metadata_missing: Bool

    def __len__(self) -> int:
        return int(self.t_ns.size)

    @classmethod
    def empty(cls) -> FrameColumns:
        e = np.zeros(0, dtype=np.int64)
        o = np.zeros(0, dtype=object)
        return cls(o, e, e, o, o, e, np.zeros(0, bool), e, e, np.zeros(0), np.zeros(0, bool))

    @classmethod
    def from_frames(cls, frames: Sequence[Frame]) -> FrameColumns:
        if not frames:
            return cls.empty()
        return cls(
            stream=np.array([f.stream for f in frames], dtype=object),
            t_ns=np.array([f.t_ns for f in frames], dtype=np.int64),
            t_mono_ns=np.array([f.t_mono_ns for f in frames], dtype=np.int64),
            t_source=np.array([f.t_source for f in frames], dtype=object),
            timestamp_domain=np.array([f.timestamp_domain for f in frames], dtype=object),
            frame_counter=np.array(
                [-1 if f.frame_counter is None else f.frame_counter for f in frames],
                dtype=np.int64,
            ),
            frame_counter_valid=np.array([f.frame_counter is not None for f in frames], bool),
            t_arrival_ns=np.array([f.t_arrival_ns for f in frames], dtype=np.int64),
            t_arrival_mono_ns=np.array([f.t_arrival_mono_ns for f in frames], dtype=np.int64),
            depth_scale_m=np.array(
                [np.nan if f.depth_scale_m is None else f.depth_scale_m for f in frames]
            ),
            metadata_missing=np.array([bool(f.metadata_missing) for f in frames], dtype=bool),
        )

    @classmethod
    def from_mapping(cls, cols: Mapping[str, Any]) -> FrameColumns:
        """From arrays keyed like the sidecar columns (``frame_counter`` may use -1 or NaN
        for missing; ``metadata_missing`` may be a list of strings per row)."""
        n = len(cols["t_ns"])
        fc = np.asarray(cols["frame_counter"])
        if fc.dtype.kind == "f":
            valid = np.isfinite(fc)
            fc = np.where(valid, fc, -1).astype(np.int64)
        else:
            fc = fc.astype(np.int64)
            valid = np.asarray(cols.get("frame_counter_valid", fc >= 0), dtype=bool)
        mm = cols["metadata_missing"]
        mm_arr = np.array([bool(x) for x in mm], dtype=bool) if n else np.zeros(0, bool)
        ds = np.asarray(cols["depth_scale_m"], dtype=np.float64)
        return cls(
            stream=np.asarray(cols["stream"], dtype=object),
            t_ns=np.asarray(cols["t_ns"], dtype=np.int64),
            t_mono_ns=np.asarray(cols["t_mono_ns"], dtype=np.int64),
            t_source=np.asarray(cols["t_source"], dtype=object),
            timestamp_domain=np.asarray(cols["timestamp_domain"], dtype=object),
            frame_counter=fc,
            frame_counter_valid=valid,
            t_arrival_ns=np.asarray(cols["t_arrival_ns"], dtype=np.int64),
            t_arrival_mono_ns=np.asarray(cols["t_arrival_mono_ns"], dtype=np.int64),
            depth_scale_m=ds,
            metadata_missing=mm_arr,
        )


@dataclass
class JointTimes:
    """Request and response stamps of the joint samples (README section 5)."""

    t_request_ns: I64
    t_response_ns: I64
    t_request_mono_ns: I64
    t_response_mono_ns: I64

    def __len__(self) -> int:
        return int(self.t_request_ns.size)

    @property
    def t_ns(self) -> I64:
        """Sample time: the midpoint of request and response (REALTIME)."""
        return self.t_request_ns + (self.t_response_ns - self.t_request_ns) // 2

    @property
    def t_mono_ns(self) -> I64:
        return self.t_request_mono_ns + (self.t_response_mono_ns - self.t_request_mono_ns) // 2


def frame_flags(
    cols: FrameColumns,
    *,
    expected_domain: str = "global_time",
    host_stamped: bool = False,
    clock_mask: Bool | None = None,
) -> NDArray[np.int32]:
    """Per-frame ``FLAG_*`` bit mask of one camera (all streams)."""
    n = len(cols)
    flags = np.zeros(n, dtype=np.int32)
    if n == 0:
        return flags
    flags[cols.metadata_missing] |= FLAG_NO_METADATA
    flags[cols.timestamp_domain != expected_domain] |= FLAG_UNEXPECTED_DOMAIN
    if not host_stamped:
        flags[cols.t_source == "host_arrival"] |= FLAG_HOST_TIMESTAMP
    flags[cols.t_source == "device_uncorrected"] |= FLAG_NO_MID_EXPOSURE
    for s in np.unique(cols.stream):
        idx = np.flatnonzero(cols.stream == s)
        # monotonicity among frames of the same time source class (host-arrival frames are
        # flagged already and would otherwise make their device-timed neighbours look wrong)
        dev = cols.t_source[idx] != "host_arrival"
        for sel in (idx[dev], idx[~dev]):
            if sel.size > 1:
                bad = np.diff(cols.t_ns[sel]) <= 0
                flags[sel[1:][bad]] |= FLAG_NON_MONOTONIC
        _, _, after_gap, anomaly = counter_gaps(
            cols.frame_counter[idx], cols.frame_counter_valid[idx]
        )
        flags[idx[after_gap]] |= FLAG_AFTER_GAP
        flags[idx[anomaly]] |= FLAG_COUNTER_ANOMALY
    if clock_mask is not None:
        flags[np.asarray(clock_mask, dtype=bool)] |= FLAG_CLOCK_STEP
    return flags


@dataclass
class EpisodeChecks:
    """Output of :func:`run_episode_checks`."""

    report: CheckReport
    frame_flags: dict[str, NDArray[np.int32]]
    joint_flags: NDArray[np.int32] | None
    clock_steps: list[ClockStep]

    def timing_ok(self, camera: str) -> Bool:
        return (self.frame_flags[camera] & TIMING_CRITICAL_MASK) == 0


def run_episode_checks(
    frames: Mapping[str, FrameColumns],
    devices: Mapping[str, DeviceInfo],
    joints: JointTimes | None = None,
    *,
    clock_step_threshold_ns: int = CLOCK_STEP_THRESHOLD_NS,
    counter_gap_max_fraction: float = COUNTER_GAP_MAX_FRACTION,
    joint_rtt_p99_max_ns: int = JOINT_RTT_P99_MAX_NS,
    clock_settle_ns: int | None = None,
) -> EpisodeChecks:
    """All README section 5 checks over one episode; also returns per-sample flags.

    ``frames`` maps camera -> columns, ``devices`` camera -> :class:`DeviceInfo` (expected
    domain, USB type, required metadata, depth scale, requested streams).
    """
    report = CheckReport()

    # clock steps over every (REALTIME, MONOTONIC) pair of the episode
    rt_parts: list[I64] = []
    mo_parts: list[I64] = []
    for cols in frames.values():
        rt_parts.append(cols.t_arrival_ns)
        mo_parts.append(cols.t_arrival_mono_ns)
    if joints is not None and len(joints):
        rt_parts += [joints.t_request_ns, joints.t_response_ns]
        mo_parts += [joints.t_request_mono_ns, joints.t_response_mono_ns]
    rt_all = np.concatenate(rt_parts) if rt_parts else np.zeros(0, np.int64)
    mo_all = np.concatenate(mo_parts) if mo_parts else np.zeros(0, np.int64)
    clock_res, steps = check_clock_steps(rt_all, mo_all, "episode", clock_step_threshold_ns)
    report.results.append(clock_res)

    flags_by_cam: dict[str, NDArray[np.int32]] = {}
    for cam, cols in frames.items():
        info = devices.get(cam)
        expected = info.expected_domain if info is not None else "global_time"
        host_stamped = expected == "system_time"
        report.results.append(check_usb3(info.usb_descriptor if info else None, cam))
        cmask = clock_step_mask(cols.t_arrival_mono_ns, steps, clock_settle_ns)
        flags = frame_flags(
            cols, expected_domain=expected, host_stamped=host_stamped, clock_mask=cmask
        )
        flags_by_cam[cam] = flags
        wanted = [s.kind for s in info.streams] if info is not None and info.streams else []
        present = sorted({str(s) for s in cols.stream})
        for s in sorted(set(wanted) | set(present)):
            scope = f"{cam}/{s}"
            idx = np.flatnonzero(cols.stream == s)
            if idx.size == 0:
                report.results.append(
                    CheckResult("frames_present", False, scope, 0, "> 0", "no frames recorded")
                )
                continue
            report.results.append(CheckResult("frames_present", True, scope, int(idx.size), "> 0"))
            report.results.append(check_metadata(cols.metadata_missing[idx], scope))
            report.results.append(
                check_timestamp_domain(cols.timestamp_domain[idx], expected, scope)
            )
            mono_bad = (flags[idx] & FLAG_NON_MONOTONIC) != 0
            n_bad = int(mono_bad.sum())
            report.results.append(
                CheckResult(
                    "monotonic",
                    n_bad == 0,
                    scope,
                    n_bad,
                    0,
                    f"{n_bad} of {idx.size} timestamps not strictly increasing" if n_bad else "",
                    flagged=mono_bad,
                )
            )
            report.results.append(
                check_counter_gaps(
                    cols.frame_counter[idx],
                    cols.frame_counter_valid[idx],
                    scope,
                    counter_gap_max_fraction,
                )
            )
            if s == "depth":
                report.results.append(
                    check_depth_scale(
                        cols.depth_scale_m[idx], info.depth_scale_m if info else None, scope
                    )
                )
            n_mid = int(np.sum(cols.t_source[idx] == "device_mid_exposure"))
            report.results.append(
                CheckResult(
                    "mid_exposure_fraction",
                    None,
                    scope,
                    n_mid / idx.size,
                    None,
                    "share of frames stamped at device-derived mid-exposure",
                    gating=False,
                )
            )
            dev = cols.t_source[idx] != "host_arrival"
            if np.any(dev):
                lat = cols.t_arrival_ns[idx][dev] - cols.t_ns[idx][dev]
                neg = np.zeros(idx.size, dtype=bool)
                neg[np.flatnonzero(dev)[lat <= 0]] = True
                report.results.append(
                    CheckResult(
                        "arrival_after_exposure",
                        None if not np.any(neg) else False,
                        scope,
                        float(np.median(lat)),
                        "> 0",
                        f"arrival - t_ns median {np.median(lat) / 1e6:.2f} ms, "
                        f"max {lat.max() / 1e6:.2f} ms, {int(neg.sum())} non-positive",
                        gating=False,
                        flagged=neg,
                    )
                )

    joint_flags: NDArray[np.int32] | None = None
    if joints is not None:
        rtt_res = check_joint_round_trip(
            joints.t_request_mono_ns, joints.t_response_mono_ns, "joints", joint_rtt_p99_max_ns
        )
        report.results.append(rtt_res)
        mono_res = check_monotonic(joints.t_ns, "joints", name="joint_monotonic")
        report.results.append(mono_res)
        joint_flags = np.zeros(len(joints), dtype=np.int32)
        if rtt_res.flagged is not None:
            joint_flags[rtt_res.flagged] |= FLAG_SLOW_ROUND_TRIP
        if mono_res.flagged is not None:
            joint_flags[mono_res.flagged] |= FLAG_NON_MONOTONIC
        cm_req = clock_step_mask(joints.t_request_mono_ns, steps, clock_settle_ns)
        cm_resp = clock_step_mask(joints.t_response_mono_ns, steps, clock_settle_ns)
        joint_flags[cm_req | cm_resp] |= FLAG_CLOCK_STEP
    else:
        report.results.append(
            CheckResult(
                "joint_round_trip_p99",
                None,
                "joints",
                None,
                joint_rtt_p99_max_ns,
                "no joint reader in this recording",
            )
        )
    report.results.append(
        CheckResult(
            "lerobot_depth_round_trip",
            None,
            "episode",
            None,
            "one quantization step",
            "not applicable: sidecar-only recorder; the LeRobot copy is built in WP1 (ADR-030)",
            readme="section 5, Recording format",
        )
    )
    return EpisodeChecks(report, flags_by_cam, joint_flags, steps)
