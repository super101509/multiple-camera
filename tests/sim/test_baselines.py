"""G0 baselines B3, B5 and B5p (README sections 8 and 9).

Hand-built arrays test the B3 lock and IoU tracking, the B5 tuning rule and the B5p carried
correction; small simulated batches (zero noise, or rho >= 3 with the prior noise; README
section 9 pre-registration discipline) test the shared front end.
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from dpt.platform.so101 import default_so101
from sim.g0.baselines import (
    SIGMA_GRID_PX,
    B3Config,
    B5Config,
    BaselineConfig,
    b3_track,
    b5_tuning_counts,
    box_iou,
    carry_prior,
    isotropic_entries,
    run_b3,
    run_baselines,
    select_sigma,
    target_prediction,
    tune_b5,
    tune_b5_from_counts,
)
from sim.g0.config import Cell, SimConfig
from sim.g0.episode import generate_episodes
from sim.g0.run import load_baseline_config
from sim.g0.scoring import TARGET


@pytest.fixture(scope="module")
def zero_batch():
    return generate_episodes(
        Cell(1.0, 0.025, 0.10), 40, SimConfig.zero_noise(), robot=default_so101()
    )


@pytest.fixture(scope="module")
def noisy_batch():
    return generate_episodes(Cell(3.0, 0.025, 0.10), 40, SimConfig(), robot=default_so101())


# ------------------------------------------------------------------------------- B3


def box(cx: float, cy: float = 0.0, half: float = 5.0) -> list[float]:
    return [cx - half, cy - half, cx + half, cy + half]


def frames(dets: list[list[list[float] | None]], m: int = 3):
    """Arrays ``(F, M, ...)`` from per-frame lists of boxes (None = padding)."""
    F = len(dets)
    u = np.zeros((F, m, 2))
    b = np.zeros((F, m, 4))
    v = np.zeros((F, m), dtype=bool)
    for k, row in enumerate(dets):
        for j, bb in enumerate(row):
            if bb is not None:
                b[k, j] = bb
                u[k, j] = [(bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2]
                v[k, j] = True
    return u, b, v


def track(dets, u_target, cfg=None, start=(0,), n=None):
    u, b, v = frames(dets)
    n = [len(dets)] if n is None else n
    ut = np.broadcast_to(np.asarray(u_target, dtype=float), (len(dets), 2))
    return b3_track(np.array(start), np.array(n), ut, u, b, v, cfg)


def test_box_iou():
    a = np.array(box(0.0))
    assert box_iou(a, a) == pytest.approx(1.0)
    assert box_iou(a, np.array(box(20.0))) == 0.0
    assert box_iou(a, np.array(box(5.0))) == pytest.approx(50 / 150)
    assert box_iou(a, np.array([0.0, 0.0, 0.0, 0.0])) == 0.0


@pytest.mark.parametrize("tracker", ["multi", "single"])
def test_b3_locks_at_first_frame_with_a_detection(tracker):
    # frames 0-1 empty; frame 2: the detection nearest to the projected target is column 1
    dets = [[], [], [box(100.0), box(20.0)], [box(21.0), box(101.0)], [None, box(102.0)]]
    col = track(dets, (18.0, 0.0), B3Config(tracker=tracker))
    np.testing.assert_array_equal(col, [-1, -1, 1, 0, -1])


def test_b3_lock_ignores_the_tracked_history_and_column_order():
    # columns are shuffled per frame; B3 follows the box, not the column index
    dets = [[box(0.0), box(40.0)], [box(41.0), box(1.0)], [box(2.0), box(42.0)]]
    np.testing.assert_array_equal(track(dets, (0.0, 0.0)), [0, 1, 0])
    np.testing.assert_array_equal(track(dets, (40.0, 0.0)), [1, 0, 1])


@pytest.mark.parametrize("tracker", ["multi", "single"])
def test_b3_coasts_then_loses_the_track(tracker):
    cfg = B3Config(tracker=tracker, max_coast=2)
    on, off = [box(0.0)], []
    # two missed frames are bridged; three are not (no re-acquisition by default)
    np.testing.assert_array_equal(track([on, off, off, on], (0, 0), cfg), [0, -1, -1, 0])
    np.testing.assert_array_equal(
        track([on, off, off, off, on, on], (0, 0), cfg), [0, -1, -1, -1, -1, -1]
    )
    re = dataclasses.replace(cfg, reacquire=True)
    np.testing.assert_array_equal(
        track([on, off, off, off, on, on], (0, 0), re), [0, -1, -1, -1, 0, 0]
    )


def test_b3_multi_tracker_keeps_neighbours_on_their_own_tracks():
    # A (target) and B overlap with IoU 1/3 >= 0.3; A disappears in frame 1. The
    # single-target tracker jumps onto B; the multi-object tracker keeps B on B's track.
    dets = [[box(0.0), box(5.0)], [None, box(5.0)], [box(0.0), box(5.0)]]
    single = track(dets, (0.0, 0.0), B3Config(tracker="single"))
    multi = track(dets, (0.0, 0.0), B3Config(tracker="multi"))
    np.testing.assert_array_equal(single, [0, 1, 1])
    np.testing.assert_array_equal(multi, [0, -1, 0])


def test_b3_lock_radius_and_episode_layout():
    cfg = B3Config(lock_radius_px=10.0)
    dets = [[box(50.0)], [box(5.0)], [box(6.0)]]
    np.testing.assert_array_equal(track(dets, (0.0, 0.0), cfg), [-1, 0, 0])
    # two episodes stored back to back are tracked independently
    col = track(dets + dets, (50.0, 0.0), None, start=(0, 3), n=[3, 3])
    np.testing.assert_array_equal(col, [0, -1, -1, 0, -1, -1])


def test_b3_projects_the_g_estimate(zero_batch):
    b = zero_batch
    u = target_prediction(b)
    np.testing.assert_allclose(u, b.frames.vis.centre_projected[:, TARGET], atol=1e-6)


# ------------------------------------------------------------------------------- B5


def test_sigma_grid_and_budget():
    assert len(SIGMA_GRID_PX) == 15
    assert SIGMA_GRID_PX[0] == 2.0 and SIGMA_GRID_PX[-1] == 256.0
    np.testing.assert_allclose(np.diff(np.log2(SIGMA_GRID_PX)), 0.5)
    with pytest.raises(ValueError, match="50"):
        B5Config(sigma_grid_px=tuple(float(x) for x in range(1, 52)))


def test_select_sigma_mr_guard_then_wtr_then_mr_then_sigma():
    s = (1.0, 2.0, 4.0, 8.0)
    # lowest MR is 1 % (index 3); admissible MR <= 2 %: indices 2 and 3; lowest WTR: 2
    assert select_sigma([0, 0, 1, 5], [100, 30, 2, 1], 100, s, 0.01) == 2
    # a gate that never attaches has WTR 0 but is not admissible
    assert select_sigma([0, 3, 3, 3], [100, 1, 1, 1], 100, s, 0.01) == 1
    # equal WTR: lower MR wins; full tie: the smallest sigma
    assert select_sigma([2, 2, 2, 2], [5, 4, 4, 9], 100, s, 0.05) == 1
    assert select_sigma([2, 2, 2, 2], [4, 4, 4, 4], 100, s, 0.0) == 0
    with pytest.raises(ValueError):
        select_sigma([1], [1, 2], 10, s[:2], 0.01)
    with pytest.raises(ValueError):
        select_sigma([1], [1], 0, s[:1], 0.01)


def test_tune_b5_uses_held_out_episodes_only(noisy_batch):
    with pytest.raises(ValueError, match="held-out"):
        tune_b5([dataclasses.replace(noisy_batch, purpose="eval")])
    cfg = B5Config()
    w, m, n = b5_tuning_counts(noisy_batch, cfg)
    res = tune_b5([noisy_batch], cfg)
    assert res == tune_b5_from_counts(w, m, n, cfg)
    assert res.n == noisy_batch.n_episodes
    assert sum(row["chosen"] for row in res.table()) == 1
    assert res.sigma_px == SIGMA_GRID_PX[res.index]
    # a wider gate never attaches less: misses fall (weakly) along the grid at 0 clutter
    assert m[-1] <= m[0]


def test_isotropic_entries_validity(noisy_batch):
    b = noisy_batch
    ent = isotropic_entries(b)
    assert ent.u_hat.shape == (b.n_frames_total, b.n_slots, 2)
    assert ent.valid[:, TARGET].all()
    ep = b.frames.episode
    assert not (ent.valid & ~b.ledger.in_ledger[ep]).any()
    assert isotropic_entries(b, with_depth=False).z_hat_s is None


# ------------------------------------------------------------------------------ B5p


def test_carry_prior_resets_only_the_latency_entry():
    n = 4
    lat = slice(2, 3)
    c = np.arange(1.0, n + 1)
    P = np.full((n, n), 0.5) + np.eye(n)
    Sc = np.diag([10.0, 20.0, 30.0, 40.0])
    c1, P1 = carry_prior(c, P, Sc, lat)
    np.testing.assert_array_equal(c1, [1.0, 2.0, 0.0, 4.0])
    assert P1[2, 2] == 30.0 and (P1[2, [0, 1, 3]] == 0).all() and (P1[[0, 1, 3], 2] == 0).all()
    np.testing.assert_array_equal(P1[np.ix_([0, 1, 3], [0, 1, 3])], P[np.ix_([0, 1, 3], [0, 1, 3])])


# ----------------------------------------------------------------------- front end


@pytest.mark.parametrize("wrist", ["rgbd", "rgb"])
def test_baselines_read_the_same_detections(noisy_batch, wrist):
    b = noisy_batch
    cols = run_baselines(b, b5_sigma_px=32.0, with_depth=wrist == "rgbd")
    assert set(cols) == {"B3", "B5", "B5p"}
    rows = np.arange(b.n_frames_total)
    for col in cols.values():
        assert col.shape == (b.n_frames_total,) and col.dtype == np.int64
        assert ((col >= -1) & (col < b.detections.valid.shape[1])).all()
        attached = col >= 0
        assert b.detections.valid[rows[attached], col[attached]].all()
    # B3 never reads wrist depth
    np.testing.assert_array_equal(cols["B3"], run_b3(b))


def test_baseline_yaml_matches_code_defaults():
    assert load_baseline_config() == BaselineConfig()
    assert load_baseline_config(None) == BaselineConfig()
