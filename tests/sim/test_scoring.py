"""Identity-based scoring on hand-built toy episodes (README section 8, approach-only mode)."""

from __future__ import annotations

import numpy as np
import pytest

from dpt.core.stats import wilson_interval
from sim.g0.scoring import (
    MISS,
    NO_FRUIT,
    NOT_ATTACHED,
    TARGET,
    TWIN,
    Counts,
    Handoff,
    Outcome,
    committed_fruit,
    count,
    grid_mean,
    score_episodes,
)

FPS = 30.0
A = NOT_ATTACHED
C = NO_FRUIT  # attached to a detection without GT fruit (clutter)


def toy(episodes: list[tuple[list[int], int, int]], *, hs_k: int = 1, order=None):
    """Score toy episodes ``(m per frame, t0 frame, act frame)`` laid out consecutively
    (or in the row order given by ``order``, a permutation of the episodes)."""
    n = np.array([len(m) for m, _, _ in episodes])
    order = np.arange(len(episodes)) if order is None else np.asarray(order)
    start = np.zeros(len(episodes), dtype=np.int64)
    pos = 0
    for e in order:
        start[e] = pos
        pos += n[e]
    m = np.full(pos, A, dtype=np.int64)
    t = np.zeros(pos)
    for e, (me, _, _) in enumerate(episodes):
        m[start[e] : start[e] + n[e]] = me
        t[start[e] : start[e] + n[e]] = 0.25 + np.arange(n[e]) / FPS
    t0 = np.array([x[1] for x in episodes])
    act = np.array([x[2] for x in episodes])
    return score_episodes(start, n, t, t0, act, m, hs_k=hs_k)


def test_committed_fruit_codes():
    fruit = np.array([[0, 1, -1], [1, 0, -1], [2, -1, -1]])
    col = np.array([1, 2, -1])
    np.testing.assert_array_equal(committed_fruit(fruit, col), [1, NO_FRUIT, NOT_ATTACHED])


@pytest.mark.parametrize(
    ("m", "expected_g", "expected_outcome"),
    [
        ([A, 0, 0, 0], TARGET, Outcome.CORRECT),  # attached to f* at the act frame
        ([A, 0, 0, 1], TWIN, Outcome.WRONG),  # the act frame decides, not the history
        ([0, 0, 0, 2], 2, Outcome.WRONG),  # an extra fruit is a wrong pick too
        ([0, 0, 0, C], MISS, Outcome.MISS),  # attached to clutter: g = empty
        ([A, A, A, A], MISS, Outcome.MISS),  # never attached
    ],
)
def test_acted_on_fruit_at_act_frame(m, expected_g, expected_outcome):
    sc = toy([(m, 1, 3)])
    assert sc.g[0] == expected_g
    assert sc.outcome[0] == expected_outcome


def test_last_attached_frame_within_half_a_second():
    # act at frame 20; last attachment 15 frames (0.5 s) before counts, 16 frames does not
    within = [A] * 5 + [1] + [A] * 15
    beyond = [A] * 4 + [1] + [A] * 16
    sc = toy([(within, 0, 20), (beyond, 0, 20)])
    assert sc.g[0] == TWIN and sc.outcome[0] == Outcome.WRONG and sc.g_frame[0] == 5
    assert sc.g[1] == MISS and sc.outcome[1] == Outcome.MISS and sc.g_frame[1] == -1


def test_attachment_after_the_act_frame_is_ignored():
    sc = toy([([A, A, A, 1, 0], 0, 2)])
    assert sc.outcome[0] == Outcome.MISS


def test_wtr_mr_and_correct_sum_to_one():
    eps = [
        ([0, 0, 0], 0, 2),
        ([0, 0, 1], 0, 2),
        ([0, 0, A], 0, 2),  # last attached frame 1/30 s before the act: correct
        ([A, A, A], 0, 2),
        ([0, 0, C], 0, 2),
        ([2, 2, 2], 0, 2),
    ]
    c = count(toy(eps))
    assert (c.n, c.correct, c.wrong, c.miss) == (6, 2, 2, 2)
    assert (c.wrong_twin, c.wrong_other) == (1, 1)
    r = c.rates()
    assert r["WTR"] + r["MR"] + r["correct"] == pytest.approx(1.0)
    assert r["WTR"] == pytest.approx(2 / 6)


@pytest.mark.parametrize(
    ("m", "t0", "k", "expected"),
    [
        ([A, 0, 0, 0], 1, 1, Handoff.SUCCESS),
        ([A, 1, 0, 0], 1, 1, Handoff.WRONG),  # first attachment on the twin
        ([A, A, 0, 0], 1, 1, Handoff.LATE),  # first attachment after t0 + k - 1
        ([A, A, 0, 0], 1, 5, Handoff.SUCCESS),  # within k = 5 frames
        ([A, 0, 1, 0, 0, 0], 1, 5, Handoff.WRONG),  # wrong fruit inside the window
        ([A, 0, C, A, 0, 0], 1, 5, Handoff.SUCCESS),  # empty frames inside the window
        ([A, 0, 0, 0, 0, 1], 1, 4, Handoff.SUCCESS),  # wrong fruit after the window
        ([0, A, A, A], 1, 1, Handoff.MISSED),  # attached only before t0
        ([A, A, A, A], 1, 1, Handoff.MISSED),  # never-detected target still counts
        ([0, 0, 0, 0], -1, 1, Handoff.NO_HANDOFF),  # no GT handoff: not in N_h
    ],
)
def test_handoff_success_at_k(m, t0, k, expected):
    sc = toy([(m, t0, len(m) - 1)], hs_k=k)
    assert sc.handoff[0] == expected


def test_handoff_counts_partition_n_h():
    eps = [
        ([A, 0, 0], 1, 2),
        ([A, 1, 0], 1, 2),
        ([A, A, 0], 1, 2),
        ([A, A, A], 1, 2),
        ([0, 0, 0], -1, 2),
    ]
    c = count(toy(eps))
    assert c.n_handoff == 4
    assert (c.hs_success, c.hs_wrong, c.hs_late, c.hs_missed) == (1, 1, 1, 1)
    assert c.rates()["HS"] == pytest.approx(0.25)


def test_episode_row_order_does_not_matter():
    eps = [([A, 0, 0, 1], 1, 3), ([0, A, 0], 0, 2), ([A, A, 2, 2, 2], 2, 4)]
    a = toy(eps)
    b = toy(eps, order=[2, 0, 1])
    for name in ("g", "outcome", "handoff", "t1_frame", "g_frame"):
        np.testing.assert_array_equal(getattr(a, name), getattr(b, name))


def test_input_validation():
    with pytest.raises(ValueError):
        toy([([0, 0], 0, 2)])  # act frame outside the episode
    with pytest.raises(ValueError):
        toy([([0, 0], 0, 1)], hs_k=0)
    empty = score_episodes([], [], [], [], [], [])
    assert empty.n_episodes == 0


def test_counts_add_and_mask():
    sc = toy([([0, 0], 0, 1), ([0, 1], 0, 1), ([A, A], 0, 1)])
    total = count(sc, np.array([True, False, False])) + count(sc, np.array([False, True, True]))
    assert total == count(sc)
    assert total.as_dict()["n"] == 3
    assert Counts() + Counts() == Counts()


def test_wilson_intervals_match_core_stats():
    c = Counts(n=200, correct=190, wrong=5, miss=5, wrong_twin=5, n_handoff=150, hs_success=140)
    r = c.rates()
    p, lo, hi = wilson_interval(5, 200)
    assert (r["WTR"], r["WTR_lo"], r["WTR_hi"]) == pytest.approx((p, lo, hi))
    p, lo, hi = wilson_interval(140, 150)
    assert (r["HS"], r["HS_lo"], r["HS_hi"]) == pytest.approx((p, lo, hi))


def test_grid_mean_is_unweighted_with_monte_carlo_interval():
    # README section 9: WTR_R is the unweighted mean of the per-cell WTR
    mean, lo, hi = grid_mean([0.01, 0.03], [100, 20000])
    assert mean == pytest.approx(0.02)
    half = 1.959963984540054 * np.sqrt(0.01 * 0.99 / 100 + 0.03 * 0.97 / 20000) / 2
    assert (lo, hi) == pytest.approx((0.02 - half, 0.02 + half))
    # 45 cells of 20,000 at 2.5 %: about +-0.03 points on the grid mean
    m, lo, hi = grid_mean(np.full(45, 0.025), np.full(45, 20000))
    assert hi - m == pytest.approx(1.96 * np.sqrt(0.025 * 0.975 / 20000 / 45), rel=1e-3)
    assert grid_mean([0.0], [10])[1] == 0.0  # clipped at 0
    assert np.isnan(grid_mean([], [])[0])
