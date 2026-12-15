"""Identity-based scoring of the G0 simulator (README section 8, approach-only mode).

Implements the README section 8 definitions ("Precise metric definitions") for the G0
simulator, which README section 9 says scores "the same way" as ``v0_pilot``:

* **Acted-on fruit.** In approach-only mode every event acts at the terminal frame
  (``a_e = 1``) and ``g_e = m_e(t_act)``: the GT fruit of the W detection that carries the
  committed ID at the act frame, or at its last attached frame if that is within 0.5 s;
  otherwise the act is a miss, ``g_e = empty`` (README "Wrong twin and ledger", ADR-059).
  The simulator's oracle detections carry their GT fruit slot, which replaces the
  FK-free GT mask match (IoU >= 0.5) of real data; a detection without a GT fruit
  (clutter) gives ``m = empty``.
* **WTR, MR, correct rate** over acted events: ``WTR + MR + correct = 1``; ``W*`` uses
  WTR only (README section 8).
* **HS@k** (README section 8): ``t_1`` is the first frame at or after the GT handoff
  ``t_0`` where the committed ID is attached to a W detection; an event succeeds if
  ``t_1 <= t_0 + k - 1``, ``m(t_1) = f*`` and ``m(t)`` is ``f*`` or empty for every frame
  in ``[t_1, t_0 + k - 1]``. ``N_h`` counts every event with a GT handoff, including
  never-detected targets. Failures are typed wrong, late or missed.
* **Wilson 95 % intervals** for every per-cell proportion (README section 8: "Wilson only
  for unclustered simulation cells") and the grid mean ``WTR_R`` of README section 9.

Per-frame input is ``m(t)``, the GT fruit under the committed ID, with two codes for
"none": :data:`NOT_ATTACHED` (the committed ID has no W detection in that frame) and
:data:`NO_FRUIT` (attached to a detection that matches no GT fruit). Both count as
``m(t) = empty``; only :data:`NOT_ATTACHED` leaves the ID unattached when ``t_1`` and the
last attached frame are looked up.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass
from enum import IntEnum
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.stats import wilson_interval

if TYPE_CHECKING:  # pragma: no cover - typing only
    from sim.g0.episode import EpisodeBatch

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]
B = NDArray[np.bool_]

#: Fruit slots of the simulator (``sim.g0.world``): 0 = target f*, 1 = twin, 2.. = extras.
TARGET, TWIN = 0, 1
#: ``m(t)`` code: the committed ID is not attached to any W detection in frame ``t``.
NOT_ATTACHED = -2
#: ``m(t)`` code: attached to a W detection that matches no GT fruit (``m = empty``).
NO_FRUIT = -1
#: ``g_e`` code for a miss (``g_e = empty``).
MISS = -1
#: README section 8: the last attached frame counts if it is within 0.5 s of the act frame.
ACT_WINDOW_S = 0.5
#: Tolerance on frame-time differences (s), far below one 30 Hz frame period.
_TIME_EPS = 1e-9


class Outcome(IntEnum):
    """Per-event outcome over acted events (README section 8)."""

    CORRECT = 0  # g_e = f*
    WRONG = 1  # g_e not in {f*, empty}: counts in WTR
    MISS = 2  # g_e = empty: counts in MR


class Handoff(IntEnum):
    """Per-event HS@k result and failure type (README section 8: wrong, late, missed)."""

    NO_HANDOFF = -1  # no GT handoff t_0: not in N_h
    SUCCESS = 0
    WRONG = 1  # first attachment in the window is not f*, or a wrong fruit within it
    LATE = 2  # first attachment after t_0 + k - 1
    MISSED = 3  # never attached at or after t_0


def committed_fruit(fruit: ArrayLike, column: ArrayLike) -> I64:
    """``m(t)`` per frame from the detection column that carries the committed ID.

    Args:
        fruit: GT fruit slot of every detection, ``(F, M)`` (-1 = clutter or padding).
        column: detection column carrying the committed ID per frame, ``(F,)`` (-1 = none).

    Returns:
        ``(F,)``: the GT slot, :data:`NO_FRUIT` for a detection without a GT fruit, or
        :data:`NOT_ATTACHED`.
    """
    fruit = np.asarray(fruit, dtype=np.int64)
    col = np.asarray(column, dtype=np.int64)
    picked = np.take_along_axis(fruit, np.maximum(col, 0)[:, None], axis=1)[:, 0]
    picked = np.where(picked >= 0, picked, NO_FRUIT)
    return np.where(col >= 0, picked, NOT_ATTACHED)


@dataclass(frozen=True, eq=False)
class EpisodeScores:
    """Per-event scores of one method on ``E`` episodes (README section 8).

    Attributes:
        g: acted-on GT fruit slot ``g_e``, ``(E,)``; :data:`MISS` for ``g_e = empty``.
        g_frame: frame index whose detection defines ``g_e``, ``(E,)`` (-1 for a miss
            without any attachment in the 0.5 s window).
        outcome: :class:`Outcome` codes, ``(E,)``.
        handoff: :class:`Handoff` codes for HS@``hs_k``, ``(E,)``.
        t1_frame: first attached frame at or after ``t_0``, ``(E,)`` (-1 = none or no t_0).
        hs_k: the ``k`` of HS@k (frames).
    """

    g: I64
    g_frame: I64
    outcome: I64
    handoff: I64
    t1_frame: I64
    hs_k: int

    @property
    def n_episodes(self) -> int:
        return int(self.g.shape[0])

    def take(self, idx: ArrayLike) -> EpisodeScores:
        """Scores of the episodes ``idx`` (index array or boolean mask)."""
        return dataclasses.replace(
            self,
            g=self.g[idx],
            g_frame=self.g_frame[idx],
            outcome=self.outcome[idx],
            handoff=self.handoff[idx],
            t1_frame=self.t1_frame[idx],
        )


def score_episodes(
    frame_start: ArrayLike,
    n_frames: ArrayLike,
    t: ArrayLike,
    t0_frame: ArrayLike,
    act_frame: ArrayLike,
    m: ArrayLike,
    *,
    target: int = TARGET,
    act_window_s: float = ACT_WINDOW_S,
    hs_k: int = 1,
) -> EpisodeScores:
    """Score ``E`` episodes from the per-frame committed fruit ``m(t)`` (README section 8).

    Args:
        frame_start, n_frames: first frame row and frame count per episode, ``(E,)``;
            the frames of an episode are consecutive rows in time order (episodes may
            appear in any order).
        t: frame times, ``(F,)`` s.
        t0_frame: GT handoff frame per episode (README section 8 ``t_0``), -1 = none.
        act_frame: act frame per episode (the terminal frame in approach-only mode).
        m: GT fruit under the committed ID per frame (:func:`committed_fruit`).
        target: the GT target slot ``f*``.
        act_window_s: the README's 0.5 s window for the last attached frame.
        hs_k: ``k`` of HS@k in frames (README: 1, 5, 15).

    Returns:
        :class:`EpisodeScores`.
    """
    start = np.asarray(frame_start, dtype=np.int64)
    nf = np.asarray(n_frames, dtype=np.int64)
    t = np.asarray(t, dtype=np.float64)
    t0 = np.asarray(t0_frame, dtype=np.int64)
    act = np.asarray(act_frame, dtype=np.int64)
    m = np.asarray(m, dtype=np.int64)
    E = start.shape[0]
    if hs_k < 1:
        raise ValueError("hs_k must be >= 1")
    if E == 0:
        empty = np.zeros(0, dtype=np.int64)
        return EpisodeScores(empty, empty, empty, empty, empty, hs_k)
    if (nf < 1).any():
        raise ValueError("every episode needs at least one frame")
    if ((act < 0) | (act >= nf)).any():
        raise ValueError("act_frame must index a frame of its episode")
    F = int((start + nf).max())
    if m.shape[0] < F or t.shape[0] < F:
        raise ValueError("m and t must cover every frame row")
    # compact the episodes' rows (they need not be contiguous or ordered between episodes)
    ep = np.repeat(np.arange(E), nf)
    k = _ranks(nf)
    rows = start[ep] + k
    m_r, t_r = m[rows], t[rows]
    seg = np.cumsum(nf) - nf  # segment starts in the compacted row order
    attached = m_r != NOT_ATTACHED

    # acted-on fruit: last attached frame at or before the act frame, within 0.5 s
    k_last = np.maximum.reduceat(np.where(attached & (k <= act[ep]), k, -1), seg)
    has = k_last >= 0
    row_last = seg + np.maximum(k_last, 0)
    dt = t_r[seg + act] - t_r[row_last]
    ok = has & (dt <= act_window_s + _TIME_EPS)
    g = np.where(ok, m_r[row_last], MISS)
    g = np.where(g >= 0, g, MISS)  # an attached detection without GT fruit is a miss
    outcome = np.where(
        g == MISS, Outcome.MISS, np.where(g == target, Outcome.CORRECT, Outcome.WRONG)
    ).astype(np.int64)
    g_frame = np.where(ok, k_last, -1)

    # HS@k
    has_h = t0 >= 0
    big = np.iinfo(np.int64).max
    cond = attached & has_h[ep] & (k >= t0[ep])
    t1 = np.minimum.reduceat(np.where(cond, k, big), seg)
    t1 = np.where(t1 == big, -1, t1)
    end = t0 + hs_k - 1
    m_t1 = m_r[seg + np.maximum(t1, 0)]
    in_win = (t1[ep] >= 0) & (k >= t1[ep]) & (k <= end[ep])
    wrong_fruit = in_win & (m_r >= 0) & (m_r != target)
    bad = np.maximum.reduceat(wrong_fruit.astype(np.int8), seg) > 0
    success = has_h & (t1 >= 0) & (t1 <= end) & (m_t1 == target) & ~bad
    missed = has_h & (t1 < 0)
    late = has_h & ~missed & (t1 > end)
    handoff = np.full(E, Handoff.NO_HANDOFF, dtype=np.int64)
    handoff[has_h] = Handoff.WRONG
    handoff[success] = Handoff.SUCCESS
    handoff[late] = Handoff.LATE
    handoff[missed] = Handoff.MISSED
    return EpisodeScores(
        g=g.astype(np.int64),
        g_frame=g_frame.astype(np.int64),
        outcome=outcome,
        handoff=handoff,
        t1_frame=np.where(has_h, t1, -1).astype(np.int64),
        hs_k=int(hs_k),
    )


def _ranks(n: I64) -> I64:
    """``0..n_e-1`` for every segment, concatenated."""
    total = int(n.sum())
    return np.arange(total) - np.repeat(np.cumsum(n) - n, n)


def score_batch(
    batch: EpisodeBatch,
    column: ArrayLike,
    *,
    act_window_s: float = ACT_WINDOW_S,
    hs_k: int = 1,
) -> EpisodeScores:
    """Score a method's per-frame committed detection columns on a simulated batch.

    ``column`` is ``(F,)``: the detection column that carries the committed (target) ID in
    each frame, -1 = none (README section 8; the target is fruit slot 0, the ledger entry
    of ``f*``).
    """
    m = committed_fruit(batch.detections.fruit, column)
    return score_episodes(
        batch.frame_start,
        batch.n_frames,
        batch.frames.t,
        batch.events.t0_frame,
        batch.events.act_frame,
        m,
        target=TARGET,
        act_window_s=act_window_s,
        hs_k=hs_k,
    )


# ------------------------------------------------------------------------------ counting


@dataclass(frozen=True)
class Counts:
    """Event counts of one method on one cell (or a subset); additive over chunks.

    ``n`` acted events (every simulated event acts in approach-only mode), split into
    ``correct + wrong + miss``; ``wrong = wrong_twin + wrong_other`` (the twin or an extra
    fruit). ``n_handoff`` is README's ``N_h`` and ``hs_*`` partition it.
    """

    n: int = 0
    correct: int = 0
    wrong: int = 0
    miss: int = 0
    wrong_twin: int = 0
    wrong_other: int = 0
    n_handoff: int = 0
    hs_success: int = 0
    hs_wrong: int = 0
    hs_late: int = 0
    hs_missed: int = 0

    def __add__(self, other: Counts) -> Counts:
        return Counts(
            **{
                f.name: getattr(self, f.name) + getattr(other, f.name)
                for f in dataclasses.fields(self)
            }
        )

    def as_dict(self) -> dict[str, int]:
        return dataclasses.asdict(self)

    def rates(self, conf: float = 0.95) -> dict[str, float]:
        """WTR, MR, correct rate and HS@k with Wilson intervals (README sections 8, 9)."""
        out: dict[str, float] = {}
        for name, k, n in (
            ("WTR", self.wrong, self.n),
            ("MR", self.miss, self.n),
            ("correct", self.correct, self.n),
            ("WTR_twin", self.wrong_twin, self.n),
            ("HS", self.hs_success, self.n_handoff),
        ):
            p, lo, hi = wilson_interval(k, n, conf)
            out[name] = float(p)
            out[f"{name}_lo"] = float(lo)
            out[f"{name}_hi"] = float(hi)
        return out


def count(scores: EpisodeScores, mask: ArrayLike | None = None) -> Counts:
    """:class:`Counts` of the episodes selected by ``mask`` (default: all)."""
    sc = scores if mask is None else scores.take(np.asarray(mask))
    o, h, g = sc.outcome, sc.handoff, sc.g
    wrong = o == Outcome.WRONG
    return Counts(
        n=int(o.size),
        correct=int((o == Outcome.CORRECT).sum()),
        wrong=int(wrong.sum()),
        miss=int((o == Outcome.MISS).sum()),
        wrong_twin=int((wrong & (g == TWIN)).sum()),
        wrong_other=int((wrong & (g != TWIN)).sum()),
        n_handoff=int((h != Handoff.NO_HANDOFF).sum()),
        hs_success=int((h == Handoff.SUCCESS).sum()),
        hs_wrong=int((h == Handoff.WRONG).sum()),
        hs_late=int((h == Handoff.LATE).sum()),
        hs_missed=int((h == Handoff.MISSED).sum()),
    )


def grid_mean(rates: ArrayLike, n: ArrayLike, conf: float = 0.95) -> tuple[float, float, float]:
    """README section 9 grid mean ``WTR_R = (1/|C|) sum_c WTR_c`` with a Monte Carlo CI.

    Args:
        rates: per-cell rates ``WTR_c``.
        n: per-cell event counts.
        conf: confidence level of the normal-approximation interval.

    Returns:
        ``(mean, lo, hi)``; the interval (clipped to [0, 1]) covers Monte Carlo noise only
        (independent binomial cells), not error-model uncertainty (README section 9).
    """
    from scipy import stats

    p = np.asarray(rates, dtype=np.float64)
    nn = np.asarray(n, dtype=np.float64)
    if p.size == 0:
        return float("nan"), float("nan"), float("nan")
    mean = float(p.mean())
    with np.errstate(invalid="ignore", divide="ignore"):
        var = float(np.sum(p * (1.0 - p) / nn)) / p.size**2
    z = float(stats.norm.ppf(0.5 + conf / 2.0))
    half = z * np.sqrt(var)
    return mean, max(0.0, mean - half), min(1.0, mean + half)
