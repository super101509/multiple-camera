"""README section 9 sanity tests of the G0 simulator and the runner's guard.

* Zero noise gives WTR = 0: exact for B5 and B5p. B3 commits at its lock frame (the first
  frame with a wrist detection) to the detection nearest to the projected G estimate, which
  at zero noise is the projected 3D centre of the target. When the target is undetected
  there (occluded by its twin), or only partly visible so that its detection (the centre
  of its visible part) has moved off its projected centre, B3 can commit to the twin even
  without noise. The test checks that these lock errors are the only way B3 errs at zero
  noise (a documented property of B3, see sim/g0/SPEC.md B3-1 and known limitations).
* Huge axial noise with the twin behind the target on the G ray drives WTR toward 50 %
  (B3, and B5 with its widest gate; README section 9). The first-order analytic values at
  rho = 1, 0.2 m are about 47 % (B3, threshold at half the spacing) and 46 % (B5,
  difference of two estimates); estimates that fall behind the wrist camera become misses,
  which pushes the rate among non-miss acts slightly up.

Only cells allowed before ``prereg/g0`` are simulated: zero noise, the huge-axial sanity
configuration and rho >= 3 with the prior noise.
"""

from __future__ import annotations

import dataclasses
import json

import numpy as np
import pytest

from dpt.platform.so101 import default_so101
from sim.g0.baselines import run_b3, run_b5, run_b5p, tune_b5
from sim.g0.config import Cell, PreregistrationError, SimConfig
from sim.g0.episode import generate_episodes
from sim.g0.run import check_run_allowed, main, run_plan
from sim.g0.scoring import TARGET, Outcome, count, score_batch
from sim.g0.variants import HANDOFF_BANDS, plan_runs, resolve_variants


@pytest.fixture(scope="module")
def robot():
    return default_so101()


def lock_rows(batch):
    """First frame row with any valid wrist detection per episode (-1: none)."""
    v = batch.detections.valid.any(1)
    out = np.full(batch.n_episodes, -1)
    for e in range(batch.n_episodes):
        sl = batch.frame_slice(e)
        hit = np.flatnonzero(v[sl])
        out[e] = sl.start + hit[0] if hit.size else -1
    return out


@pytest.mark.parametrize("rho", [1.0, 1.5])
def test_zero_noise_gives_zero_wrong_twins(robot, rho):
    cell = Cell(rho, 0.025, 0.10)
    cfg = SimConfig.zero_noise()
    tune = generate_episodes(cell, 100, cfg, robot=robot, purpose="tune")
    batch = generate_episodes(cell, 150, cfg, robot=robot, purpose="test")
    sigma = tune_b5([tune]).sigma_px
    b5 = count(score_batch(batch, run_b5(batch, sigma)))
    b5p = count(score_batch(batch, run_b5p(batch)))
    assert b5.wrong == 0 and b5p.wrong == 0
    assert b5.correct > 0.9 * b5.n
    # B3: wrong only through its lock, with the target undetected or partly hidden there
    col = run_b3(batch)
    sc = score_batch(batch, col)
    lk = lock_rows(batch)
    d = batch.detections
    target_full = (d.valid[lk] & (d.fruit[lk] == TARGET) & (d.nu[lk] >= 1.0 - 1e-9)).any(1)
    c = col[lk]
    locked_target = (c >= 0) & (np.take_along_axis(d.fruit[lk], c[:, None], 1)[:, 0] == TARGET)
    wrong = sc.outcome == Outcome.WRONG
    assert not (wrong & target_full).any()  # a fully visible target always wins the lock
    assert not (wrong & locked_target).any()  # no track switch after a correct lock
    assert wrong.mean() < 0.10


def test_huge_axial_noise_drives_wtr_toward_half(robot):
    cfg = SimConfig.huge_axial(0.2)
    batch = generate_episodes(Cell(1.0, 0.025, 0.10), 400, cfg, robot=robot, purpose="test")
    for col in (run_b3(batch), run_b5(batch, 256.0)):
        c = count(score_batch(batch, col))
        acted = c.wrong + c.correct
        assert acted > 0.6 * c.n
        rate = c.wrong / acted
        assert abs(rate - 0.5) < 0.1  # 4 binomial standard errors at n = 400


# --------------------------------------------------------------- pre-registration guard


def test_guard_refuses_the_realistic_region_without_the_tag():
    plan = plan_runs(resolve_variants(["base"]))  # the 45 cells in R
    with pytest.raises(PreregistrationError, match="no --confirm-prereg"):
        check_run_allowed(plan, False, tag_listed=lambda: True)
    with pytest.raises(PreregistrationError, match="lists no tag"):
        check_run_allowed(plan, True, tag_listed=lambda: False)
    assert check_run_allowed(plan, True, tag_listed=lambda: True) is True
    # outside R but rho < 3 with realistic noise: refused as well
    near = plan_runs(resolve_variants(["base"]), cells=[Cell(2.5, 0.025, 0.1)])
    with pytest.raises(PreregistrationError):
        check_run_allowed(near, False, tag_listed=lambda: True)


@pytest.mark.parametrize(
    ("base", "cells"),
    [
        (SimConfig(), [Cell(3.0, 0.025, 0.1)]),
        (SimConfig.zero_noise(), None),
        (SimConfig.huge_axial(0.2), None),
    ],
)
def test_guard_allows_sanity_and_far_cells(base, cells):
    plan = plan_runs(resolve_variants(["base"]), base, cells=cells)
    assert check_run_allowed(plan, False, tag_listed=lambda: False) is False


def test_cli_refuses_r_before_any_simulation(tmp_path, capsys):
    out = tmp_path / "r"
    assert main(["--n", "10", "--tune-n", "10", "--out", str(out), "--quiet"]) == 2
    assert not out.exists()
    assert "refused" in capsys.readouterr().err


# ------------------------------------------------------------------------- the runner


def small_plan(chunk: int = 10):
    base = SimConfig()
    base = dataclasses.replace(base, seeds=dataclasses.replace(base.seeds, chunk_size=chunk))
    return plan_runs(resolve_variants(["base", "rgb_only"]), base, cells=[Cell(3.0, 0.025, 0.2)])


def test_run_plan_merges_chunks_deterministically():
    plan = small_plan()
    assert len(plan.units) == 1 and plan.units[0].wrists == ("rgb", "rgbd")
    res1, tim = run_plan(plan, n_eval=25, n_tune=15)
    res2, _ = run_plan(plan, n_eval=25, n_tune=15)
    assert set(res1) == set(res2) and len(res1) == 2
    for k, r in res1.items():
        assert r.counts == res2[k].counts and r.trace_sum == res2[k].trace_sum
        assert r.counts["B3"].n == 25 and r.diag["episodes"] == 25  # chunks of 10, 10, 5
        assert r.b5_tuning is not None and r.b5_tuning.n == 15
        assert sum(c.n for c in r.band_counts["B5"]) == 25
        # handoff distance recorded as a factor (README section 9): bins partition n
        dist = r.distance_counts["B5"]
        assert len(dist) == len(HANDOFF_BANDS) + 1 and sum(c.n for c in dist) == 25
        assert dist[-1].n == r.diag["episodes"] - r.diag["with_t0"]
        assert sum(c.wrong for c in r.distance_counts["B3"]) == r.counts["B3"].wrong
        assert 0.1 < r.handoff_distance_mean() < 0.4
        assert r.diag["handoff_distance_min"] <= r.diag["handoff_distance_max"]
    rgb = next(r for r in res1.values() if r.cell.wrist == "rgb")
    rgbd = next(r for r in res1.values() if r.cell.wrist == "rgbd")
    assert rgb.counts["B3"] == rgbd.counts["B3"]  # same episodes, B3 ignores depth
    assert rgb.variants == ("rgb_only",) and rgbd.variants == ("base",)
    assert tim["episodes_generated"] == 40


def test_run_plan_is_independent_of_the_worker_count():
    plan = small_plan()
    one, _ = run_plan(plan, n_eval=20, n_tune=10, workers=1)
    two, _ = run_plan(plan, n_eval=20, n_tune=10, workers=2)
    for k, r in one.items():
        assert r.counts == two[k].counts and r.band_counts == two[k].band_counts
        assert r.b5_tuning == two[k].b5_tuning


def test_cli_smoke_run_writes_the_outputs(tmp_path):
    out = tmp_path / "smoke"
    argv = ["--rho", "3.0", "--sigma-mm", "25", "--speed", "0.2", "--n", "12", "--tune-n", "10"]
    assert main([*argv, "--workers", "1", "--out", str(out), "--quiet"]) == 0
    summary = json.loads((out / "summary.json").read_text())
    assert summary["meta"]["region"] == "outside R"
    assert summary["decision"]["status"].startswith("not computed")
    assert summary["variants"]["base"]["statistic"].startswith("mean over the run's cells")
    for name in ("cells.csv", "bands.csv", "handoff.csv", "b5_tuning.csv", "trace_shares.csv"):
        assert (out / name).stat().st_size > 0
    by_dist = summary["variants"]["base"]["WTR_by_handoff_distance"]
    assert list(by_dist)[-1] == "no_t0" and sum(v["n"] for v in by_dist.values()) == 12
    assert 0.1 < summary["variants"]["base"]["handoff_distance_mean_m"] < 0.4
    rows = (out / "cells.csv").read_text().splitlines()
    assert len(rows) == 1 + 3  # header + B3, B5, B5p


def test_only_an_annotated_tag_unlocks(monkeypatch):
    """README section 8: "Tags are dated, annotated git tags". Simulated git output only
    (no tag is created): a lightweight tag (cat-file prints "commit") does not count."""
    import subprocess

    from sim.g0 import config as g0config
    from sim.g0 import run as g0run

    def fake(kind: str, code: int = 0):
        def run(cmd, **kw):
            out = "prereg/g0\n" if "tag" in cmd and "-l" in cmd else f"{kind}\n"
            return subprocess.CompletedProcess(cmd, code, stdout=out, stderr="")

        return run

    for kind, code, expected in (("tag", 0, True), ("commit", 0, False), ("", 128, False)):
        monkeypatch.setattr(g0config.subprocess, "run", fake(kind, code))
        assert g0config.prereg_tag_exists() is expected
        assert g0run.prereg_tag_listed() is expected
