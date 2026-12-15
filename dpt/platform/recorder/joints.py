"""Joint samples with request and response times, the ``JointReader`` protocol and a fake.

README section 5: "Joint samples carry request and response times; the sample time is their
midpoint", and the joint round trip must have P99 <= 5 ms; README section 4: ``arm_io`` reads
joints at >= 100 Hz. Joint angles are the five SO-101 arm joints in URDF radians, ordered as
:data:`dpt.platform.so101.ARM_JOINTS`; the gripper is kept in the reader's native unit.

Out of scope here: the LeRobot SO-101 reader (arm I/O goes through LeRobot, README section 12).
It is not implemented; a future implementation stamps request and response around its bus
read with :func:`timed_read` and maps LeRobot's joint values to URDF radians.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable

import numpy as np

from dpt.platform.capture.clock import Clock, ClockSample, FakeClock
from dpt.platform.capture.frame import EndOfStream
from dpt.platform.so101 import ARM_JOINTS

__all__ = ["JointSample", "JointReader", "timed_read", "FakeJointReader"]


@dataclass(frozen=True, slots=True)
class JointSample:
    """One joint read: angles and the host times of the request and the response (int64 ns)."""

    q: np.ndarray
    gripper: float | None
    t_request_ns: int
    t_response_ns: int
    t_request_mono_ns: int
    t_response_mono_ns: int

    @property
    def t_ns(self) -> int:
        """Sample time on ``CLOCK_REALTIME``: midpoint of request and response (README 5)."""
        return self.t_request_ns + (self.t_response_ns - self.t_request_ns) // 2

    @property
    def t_mono_ns(self) -> int:
        """Sample time on ``CLOCK_MONOTONIC``."""
        return self.t_request_mono_ns + (self.t_response_mono_ns - self.t_request_mono_ns) // 2

    @property
    def round_trip_ns(self) -> int:
        """Response minus request on ``CLOCK_MONOTONIC`` (immune to REALTIME steps)."""
        return self.t_response_mono_ns - self.t_request_mono_ns


@runtime_checkable
class JointReader(Protocol):
    """Source of :class:`JointSample`.

    ``read()`` blocks until the next sample is due (the implementation owns the read rate) and
    raises :class:`~dpt.platform.capture.frame.EndOfStream` when a finite source is exhausted.
    """

    joint_names: tuple[str, ...]
    gripper_unit: str

    def connect(self) -> None: ...

    def disconnect(self) -> None: ...

    def read(self) -> JointSample: ...

    def describe(self) -> dict[str, Any]: ...


def timed_read[T](clock: Clock, read: Callable[[], T]) -> tuple[T, ClockSample, ClockSample]:
    """Call ``read()`` between two clock readings: ``(value, request, response)``."""
    req = clock.now()
    value = read()
    resp = clock.now()
    return value, req, resp


class FakeJointReader:
    """Smooth synthetic joint motion with a simulated bus round trip (all values est.).

    Args:
        rate_hz: sample rate (README: >= 100 Hz).
        clock: timeline (simulated by default; ``FakeClock(live=True)`` paces in real time).
        n_samples: samples before :class:`EndOfStream` (None: unlimited).
        rtt_ns, rtt_jitter_ns: round trip mean and std (est. 1.5 ms and 0.3 ms).
        slow_reads: sample index -> extra round trip in ns (fault injection).
        amplitude_rad, freq_hz: sinusoidal motion about ``q = 0`` (mid-range of every joint).
        seed: jitter seed.
    """

    gripper_unit = "fraction_open (fake)"

    def __init__(
        self,
        *,
        rate_hz: float = 100.0,
        clock: FakeClock | None = None,
        n_samples: int | None = None,
        rtt_ns: int = 1_500_000,
        rtt_jitter_ns: int = 300_000,
        slow_reads: Mapping[int, int] | None = None,
        amplitude_rad: float = 0.2,
        freq_hz: float = 0.5,
        seed: int = 0,
    ) -> None:
        if rate_hz <= 0:
            raise ValueError("rate_hz must be positive")
        self.joint_names: tuple[str, ...] = ARM_JOINTS
        self.rate_hz = float(rate_hz)
        self.period_ns = round(1e9 / self.rate_hz)
        self.clock = clock if clock is not None else FakeClock()
        self.n_samples = n_samples
        self.rtt_ns = int(rtt_ns)
        self.rtt_jitter_ns = int(rtt_jitter_ns)
        self.slow_reads = dict(slow_reads or {})
        self.amplitude_rad = float(amplitude_rad)
        self.freq_hz = float(freq_hz)
        self.seed = int(seed)
        self._phase = np.linspace(0.0, np.pi, len(self.joint_names))
        self._t0: int | None = None
        self._i = 0
        self._rng = np.random.default_rng(self.seed)

    def connect(self) -> None:
        self._t0 = self.clock.now().mono_ns
        self._i = 0
        self._rng = np.random.default_rng(self.seed)

    def disconnect(self) -> None:
        self._t0 = None

    def describe(self) -> dict[str, Any]:
        return {
            "reader": "fake",
            "synthetic": True,
            "rate_hz": self.rate_hz,
            "joint_names": list(self.joint_names),
            "units": "rad (URDF)",
            "gripper_unit": self.gripper_unit,
            "rtt_ns_est": self.rtt_ns,
        }

    def read(self) -> JointSample:
        if self._t0 is None:
            self.connect()
        t0 = self._t0  # local copy: disconnect() from another thread may clear it mid-read
        assert t0 is not None
        i = self._i
        if self.n_samples is not None and i >= self.n_samples:
            raise EndOfStream("fake joint reader exhausted")
        jitter = int(self._rng.normal(0.0, self.rtt_jitter_ns)) if self.rtt_jitter_ns else 0
        rtt = max(self.rtt_ns + jitter, 50_000) + int(self.slow_reads.get(i, 0))
        t_req = t0 + i * self.period_ns
        t_resp = t_req + rtt
        self.clock.sleep_until(t_resp)
        t_mid_s = ((t_req + t_resp) / 2 - t0) * 1e-9
        q = self.amplitude_rad * np.sin(2.0 * np.pi * self.freq_hz * t_mid_s + self._phase)
        self._i += 1
        req, resp = self.clock.sample_at(t_req), self.clock.sample_at(t_resp)
        return JointSample(
            q=q.astype(np.float64),
            gripper=0.5 + 0.5 * float(np.sin(2.0 * np.pi * 0.25 * t_mid_s)),
            t_request_ns=req.realtime_ns,
            t_response_ns=resp.realtime_ns,
            t_request_mono_ns=req.mono_ns,
            t_response_mono_ns=resp.mono_ns,
        )
