"""Host clocks of the common timeline (README section 5, "Time synchronization"; ADR-027).

Every record carries ``t_ns`` (host ``CLOCK_REALTIME``, int64 ns) and ``t_mono_ns``
(``CLOCK_MONOTONIC``) (README section 4, "Notation and frames"). A :class:`ClockSample` is one
back-to-back reading of both clocks; their difference ``REALTIME - MONOTONIC`` is constant
while chrony only slews, so a jump in it is a clock step (any step over 1 ms flags the window,
:mod:`dpt.platform.capture.checks`).

* :class:`SystemClock` reads the real clocks. It brackets the REALTIME read between two
  MONOTONIC reads and retries when the bracket is wide, so a preemption between the two reads
  cannot masquerade as a clock step.
* :class:`FakeClock` maps a monotonic timeline to a REALTIME reading with injected steps. In
  simulated mode (``live=False``) nothing sleeps and the fakes run as fast as possible with
  deterministic stamps; in live mode it is anchored to the system clocks and sleeps, so the
  fakes behave like devices running in real time (``python -m dpt.cli.record --fake``).
"""

from __future__ import annotations

import threading
import time
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

__all__ = [
    "ClockSample",
    "Clock",
    "SystemClock",
    "FakeClock",
]


@dataclass(frozen=True, slots=True)
class ClockSample:
    """One reading of both host clocks (int64 ns).

    ``bracket_ns`` is the width of the MONOTONIC bracket around the REALTIME read (0 for
    simulated clocks); ``mono_ns`` is the bracket midpoint.
    """

    realtime_ns: int
    mono_ns: int
    bracket_ns: int = 0

    @property
    def offset_ns(self) -> int:
        """``REALTIME - MONOTONIC`` at this sample."""
        return self.realtime_ns - self.mono_ns


@runtime_checkable
class Clock(Protocol):
    """Source of :class:`ClockSample` readings; ``sleep_until`` waits on the MONOTONIC clock."""

    def now(self) -> ClockSample: ...

    def sleep_until(self, mono_ns: int) -> None: ...


class SystemClock:
    """Host ``CLOCK_REALTIME`` and ``CLOCK_MONOTONIC`` (Linux; README section 5).

    Args:
        max_bracket_ns: accept a reading whose MONOTONIC bracket is at most this wide
            (default 50 us, est.); otherwise retry and keep the narrowest of ``max_tries``.
        max_tries: readings attempted per :meth:`now`.
    """

    def __init__(self, max_bracket_ns: int = 50_000, max_tries: int = 3) -> None:
        if max_tries < 1:
            raise ValueError("max_tries must be >= 1")
        self.max_bracket_ns = int(max_bracket_ns)
        self.max_tries = int(max_tries)

    def now(self) -> ClockSample:
        best: tuple[int, int, int] | None = None
        for _ in range(self.max_tries):
            m1 = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            rt = time.clock_gettime_ns(time.CLOCK_REALTIME)
            m2 = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            width = m2 - m1
            if best is None or width < best[2]:
                best = (rt, m1 + width // 2, width)
            if width <= self.max_bracket_ns:
                break
        assert best is not None
        return ClockSample(realtime_ns=best[0], mono_ns=best[1], bracket_ns=best[2])

    def sleep_until(self, mono_ns: int) -> None:
        dt = mono_ns - time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        if dt > 0:
            time.sleep(dt * 1e-9)


class FakeClock:
    """A monotonic timeline with a REALTIME reading that can be stepped (for the fakes).

    ``REALTIME(mono) = realtime0 + (mono - mono0) + sum(step for (t, step) in steps if mono >= t)``.

    Args:
        steps: ``(t_after_start_ns, step_ns)`` pairs: from ``mono0 + t_after_start_ns`` on, the
            REALTIME reading is offset by an extra ``step_ns`` (a simulated ``settimeofday`` or
            chrony step; README section 5).
        live: if True, anchor to the system clocks at construction (unless ``realtime0_ns`` /
            ``mono0_ns`` are given) and really sleep in :meth:`sleep_until`; if False, time is
            simulated: :meth:`sleep_until` only advances :meth:`now`.
        realtime0_ns, mono0_ns: anchor; simulated defaults are 2026-12-15T00:00:00Z and 1000 s.
    """

    SIM_REALTIME0_NS = 1_765_756_800_000_000_000  # 2026-12-15T00:00:00Z
    SIM_MONO0_NS = 1_000_000_000_000

    def __init__(
        self,
        steps: Sequence[tuple[int, int]] = (),
        *,
        live: bool = False,
        realtime0_ns: int | None = None,
        mono0_ns: int | None = None,
    ) -> None:
        self.live = bool(live)
        if live:
            anchor = SystemClock().now()
            rt0 = anchor.realtime_ns if realtime0_ns is None else int(realtime0_ns)
            m0 = anchor.mono_ns if mono0_ns is None else int(mono0_ns)
        else:
            rt0 = self.SIM_REALTIME0_NS if realtime0_ns is None else int(realtime0_ns)
            m0 = self.SIM_MONO0_NS if mono0_ns is None else int(mono0_ns)
        self.realtime0_ns = rt0
        self.mono0_ns = m0
        self.steps: tuple[tuple[int, int], ...] = tuple(
            sorted((m0 + int(t), int(s)) for t, s in steps)
        )
        self._sim_mono = m0
        self._lock = threading.Lock()

    def realtime_at(self, mono_ns: int) -> int:
        """REALTIME reading at the monotonic instant ``mono_ns`` (steps included)."""
        rt = self.realtime0_ns + (int(mono_ns) - self.mono0_ns)
        for t, s in self.steps:
            if mono_ns >= t:
                rt += s
        return rt

    def sample_at(self, mono_ns: int) -> ClockSample:
        """A :class:`ClockSample` at the monotonic instant ``mono_ns``."""
        return ClockSample(realtime_ns=self.realtime_at(mono_ns), mono_ns=int(mono_ns))

    def now(self) -> ClockSample:
        if self.live:
            mono = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        else:
            with self._lock:
                mono = self._sim_mono
        return self.sample_at(mono)

    def sleep_until(self, mono_ns: int) -> None:
        if self.live:
            dt = mono_ns - time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            if dt > 0:
                time.sleep(dt * 1e-9)
        else:
            with self._lock:
                self._sim_mono = max(self._sim_mono, int(mono_ns))

    def fork(self) -> FakeClock:
        """An independent clock with the same anchor and steps (own simulated "now")."""
        c = FakeClock(live=self.live, realtime0_ns=self.realtime0_ns, mono0_ns=self.mono0_ns)
        c.steps = self.steps
        return c
