"""Tests of the G0 runner (README section 9): B5 tuning pooled over rho and the ``B5_cell``
diagnostic (ADR-070 D3), the ``--errors`` flag (ADR-070 D12), the run metadata and the
analysis-code fingerprint (ADR-070 D11).

Pre-registration rule (README section 9): every cell simulated here has rho >= 3 under the
prior noise or the synthetic example error file, or is a ``--bench`` case outside R. Runs of
the realistic region R are only ever refused: git is faked (no tag is created) and
``run_plan`` is replaced by a trap. Tuning counts on the README grids are made up, never
simulated, and no wrong-twin rate of R is computed.
"""

from __future__ import annotations

import csv
import dataclasses
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
import scipy
import yaml

from dpt.platform.so101 import MOUNT_D405_PATH, PIN_README_PATH, URDF_PATH
from sim.g0 import report
from sim.g0 import run as g0run
from sim.g0.baselines import (
    B5_CELL,
    METHODS,
    SIGMA_GRID_PX,
    B5Config,
    pool_tuning_counts,
    run_b5,
    tune_b5_from_counts,
    tune_b5_pooled,
)
from sim.g0.config import REPO_ROOT, VARIANTS, Cell, SimConfig, Variant, chunk_sizes
from sim.g0.decision import ROBUSTNESS_VARIANTS
from sim.g0.episode import generate_chunk
from sim.g0.measured import load_measured, measured_dict, write_measured
from sim.g0.report import B5_CELL_NOTE, CellResult, cell_result_from_dict, run_summary
from sim.g0.run import (
    CODE_DATA_GLOBS,
    CODE_GLOBS,
    CODE_MODULE_GLOBS,
    DEFAULT_BASELINES_CONF,
    B5Tunings,
    b5_tunings,
    base_config,
    bench,
    code_files,
    code_fingerprint,
    main,
    run_base_config,
    run_plan,
    tuning_counts,
)
from sim.g0.scoring import Counts, count, score_batch
from sim.g0.variants import RunPlan, Unit, plan_runs, resolve_variants

EXAMPLE = Path(__file__).parent / "data" / "measured_errors_synthetic.json"
EXAMPLE_REL = "tests/sim/data/measured_errors_synthetic.json"
#: A tiny smoke run outside R (rho 3 and 4, prior noise): one B5 tuning group of two cells.
SMOKE = [
    *("--rho", "3.0", "4.0", "--sigma-mm", "25", "--speed", "0.2"),
    *("--n", "12", "--tune-n", "10", "--workers", "1", "--quiet"),
]
#: A three-value grid for hand-made tuning counts.
GRID = (2.0, 4.0, 8.0)
#: Hand-made tuning counts on GRID: cell A alone picks 2 px, cell B alone 8 px; pooled,
#: (10, 4, 10) wrong in 200 episodes, they pick 4 px, which neither cell picks alone.
COUNTS_A = ([0, 2, 10], [0, 0, 0], 100)
COUNTS_B = ([10, 2, 0], [0, 0, 0], 100)
#: Modules the ADR-070 D11 globs cover although no run imports them: ``dpt/assoc/*.py``
#: includes the stand-alone solver benchmark (``python -m dpt.assoc.bench``).
COVERED_NOT_IMPORTED = {"dpt/assoc/bench.py"}


def _rel(paths: list[Path]) -> set[str]:
    return {p.relative_to(REPO_ROOT).as_posix() for p in paths}


def _csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


# ------------------------------------------------------------- pooling arithmetic (D3)


def test_pool_tuning_counts_is_additive():
    rng = np.random.default_rng(3)
    k = len(SIGMA_GRID_PX)
    chunks = [
        (rng.integers(0, 9, k), rng.integers(0, 9, k), int(rng.integers(1, 20))) for _ in range(6)
    ]
    first = chunks[0][0].copy()
    wrong, miss, n = pool_tuning_counts(chunks)
    np.testing.assert_array_equal(wrong, np.sum([c[0] for c in chunks], axis=0))
    np.testing.assert_array_equal(miss, np.sum([c[1] for c in chunks], axis=0))
    assert n == sum(c[2] for c in chunks) and wrong.dtype == np.int64
    np.testing.assert_array_equal(chunks[0][0], first)  # the inputs are not modified
    # chunks -> cells -> group equals chunks -> group, in any order
    cells = [pool_tuning_counts(chunks[:2]), pool_tuning_counts(chunks[2:])]
    for parts in (cells, chunks[::-1]):
        w2, m2, n2 = pool_tuning_counts(parts)
        np.testing.assert_array_equal(w2, wrong)
        np.testing.assert_array_equal(m2, miss)
        assert n2 == n
    # worker output (lists) pools the same way
    w3, m3, n3 = pool_tuning_counts([([1, 2], [0, 1], 3), ([0, 1], [1, 0], 2)])
    assert (w3.tolist(), m3.tolist(), n3) == ([1, 3], [1, 1], 5)


@pytest.mark.parametrize(
    ("parts", "message"),
    [
        ([], "at least one part"),
        ([([1, 2], [1], 5)], "aligned"),
        ([([[1, 2]], [[1, 2]], 5)], "aligned"),
        ([([1, 2], [0, 0], 5), ([1, 2, 3], [0, 0, 0], 5)], "one count per grid value"),
        ([([1, -2], [0, 0], 5)], "non-negative"),
        ([([1, 2], [0, 0], -1)], "non-negative"),
    ],
)
def test_pool_tuning_counts_rejects_bad_parts(parts, message):
    with pytest.raises(ValueError, match=message):
        pool_tuning_counts(parts)


def test_tuning_counts_sum_the_chunks_of_each_unit():
    tasks = [SimpleNamespace(unit=u) for u in (0, 0, 1)]
    outputs = [
        {"tune": {"rgbd": ([1, 0], [2, 0], 10), "rgb": ([0, 1], [0, 0], 10)}},
        {"tune": {"rgbd": ([0, 3], [1, 1], 5), "rgb": ([1, 1], [1, 0], 5)}},
        {"tune": {"rgbd": ([4, 4], [0, 0], 10)}},
    ]
    got = tuning_counts(tasks, outputs)  # type: ignore[arg-type]
    assert list(got) == [(0, "rgb"), (0, "rgbd"), (1, "rgbd")]
    assert {k: (w.tolist(), m.tolist(), n) for k, (w, m, n) in got.items()} == {
        (0, "rgb"): ([1, 2], [1, 0], 15),
        (0, "rgbd"): ([1, 3], [3, 1], 15),
        (1, "rgbd"): ([4, 4], [0, 0], 10),
    }


def test_pooled_tuning_applies_the_d4_criterion_to_the_pooled_counts():
    cfg = B5Config(sigma_grid_px=GRID, mr_tolerance=0.01)
    # equal pooled WTR: the lowest pooled MR wins, then the smallest sigma
    t = tune_b5_pooled([([1, 1, 1], [2, 0, 1], 100), ([1, 1, 1], [0, 1, 0], 100)], cfg)
    assert (t.wrong, t.miss, t.n, t.sigma_px) == ((2, 2, 2), (2, 1, 1), 200, 4.0)
    # full tie on the pooled counts: the smallest sigma, also on an unsorted grid
    unsorted = B5Config(sigma_grid_px=(8.0, 2.0, 4.0), mr_tolerance=0.0)
    t = tune_b5_pooled([([1, 0, 0], [0, 0, 0], 50), ([0, 1, 1], [0, 0, 0], 50)], unsorted)
    assert t.wrong == (1, 1, 1) and (t.index, t.sigma_px) == (1, 2.0)
    # the MR guard reads pooled rates: 3 misses in 200 episodes (1.5 %, tolerance 1 point)
    # exclude 2 px, which the second cell alone would choose
    parts = [([0, 2, 3], [3, 0, 0], 100), ([0, 2, 3], [0, 0, 0], 100)]
    assert tune_b5_from_counts(*parts[1], cfg).sigma_px == 2.0
    assert tune_b5_pooled(parts, cfg).sigma_px == 4.0
    # pooled rates are ratios of sums (every tuning episode counts once), not means of the
    # per-cell rates, which would pick 4 px here
    two = B5Config(sigma_grid_px=(2.0, 4.0))
    t = tune_b5_pooled([([10, 0], [0, 0], 100), ([0, 20], [0, 0], 1000)], two)
    assert (t.wrong, t.n, t.sigma_px) == ((10, 20), 1100, 2.0)
    # one part: the per-cell tuning
    assert tune_b5_pooled([parts[0]], cfg) == tune_b5_from_counts(*parts[0], cfg)


def test_pooled_and_per_cell_choices_differ():
    """Hand-made counts (nothing simulated) through :func:`sim.g0.run.b5_tunings`."""
    cfg = B5Config(sigma_grid_px=GRID, mr_tolerance=0.01)
    assert tune_b5_from_counts(*COUNTS_A, cfg).sigma_px == 2.0
    assert tune_b5_from_counts(*COUNTS_B, cfg).sigma_px == 8.0
    c3, c4, fast = Cell(3.0, 0.025, 0.1), Cell(4.0, 0.025, 0.1), Cell(3.0, 0.025, 0.2)
    plan = plan_runs(resolve_variants(["base", "rgb_only"]), cells=[c3, c4, fast])
    unit_of = {u.cell.generation_key(): i for i, u in enumerate(plan.units)}
    a, b, f = (unit_of[c.generation_key()] for c in (c3, c4, fast))
    counts: dict[tuple[int, str], Any] = {
        (a, "rgbd"): COUNTS_A,
        (b, "rgbd"): COUNTS_B,
        (f, "rgbd"): ([5, 0, 5], [0, 0, 0], 100),
        # RGB-only: the MR guard decides; cell a alone 4 px, cell b alone 2 px, pooled 4 px
        (a, "rgb"): ([0, 1, 2], [50, 0, 0], 100),
        (b, "rgb"): ([0, 0, 3], [0, 0, 0], 100),
        (f, "rgb"): ([1, 1, 1], [0, 0, 0], 100),
    }
    tun = b5_tunings(plan, counts, cfg)
    assert (tun.cell[a, "rgbd"].sigma_px, tun.cell[b, "rgbd"].sigma_px) == (2.0, 8.0)
    pooled, rhos = tun.pooled["base", a, "rgbd"]
    assert tun.pooled["base", b, "rgbd"] == (pooled, rhos) and rhos == (3.0, 4.0)
    assert (pooled.wrong, pooled.n, pooled.sigma_px) == ((10, 4, 10), 200, 4.0)
    # B5 runs at the pooled value, and at the per-cell value for the B5_cell diagnostic
    assert tun.sigmas(a, "rgbd") == (2.0, 4.0) and tun.sigmas(b, "rgbd") == (4.0, 8.0)
    # a group with one rho level: pooled = per-cell
    assert tun.pooled["base", f, "rgbd"] == (tun.cell[f, "rgbd"], (3.0,))
    assert tun.sigmas(f, "rgbd") == (4.0,)
    # the RGB-only variant pools its own (RGB) counts
    rgb, _ = tun.pooled["rgb_only", a, "rgb"]
    assert (tun.cell[a, "rgb"].sigma_px, tun.cell[b, "rgb"].sigma_px, rgb.sigma_px) == (
        4.0,
        2.0,
        4.0,
    )
    assert {k[0] for k in tun.pooled} == {"base", "rgb_only"}
    assert ("base", a, "rgb") not in tun.pooled
    # the result does not depend on the order of the counts
    assert b5_tunings(plan, dict(reversed(list(counts.items()))), cfg) == tun


def test_a_repeated_cell_counts_once():
    c3, c4 = Cell(3.0, 0.025, 0.1), Cell(4.0, 0.025, 0.1)
    plan = plan_runs(resolve_variants(["base"]), cells=[c3, c4, c3])
    vp = plan.variants[0]
    assert vp.cells == (c3, c4) and len(plan.units) == 2
    hand_made = dataclasses.replace(vp, cells=(c4, c3, c4))
    assert list(hand_made.b5_groups().values()) == [(c3, c4)]


def test_each_variant_pools_over_its_own_rho_levels():
    """Made-up counts on the README grids (planning only, nothing simulated): base pools five
    rho levels, rho 1.0-1.5 three and rho 1.0-2.5 seven; a cell they share needs B5 at each
    pooled value."""
    plan = plan_runs(resolve_variants(["base", "rho_1.0-1.5", "rho_1.0-2.5"]))
    assert len({vp.config_hash for vp in plan.variants}) == 1 and len(plan.units) == 63
    rng = np.random.default_rng(11)
    k = len(SIGMA_GRID_PX)
    counts = {
        (i, "rgbd"): (rng.integers(0, 400, k), rng.integers(0, 400, k), 2000)
        for i in range(len(plan.units))
    }
    tun = b5_tunings(plan, counts)
    unit_of = {u.key: i for i, u in enumerate(plan.units)}
    for vp in plan.variants:
        groups = vp.b5_groups()
        assert len(groups) == 9  # sigma_z^G levels x speeds, one wrist sensor
        for cells in groups.values():
            rhos = tuple(c.rho for c in cells)
            assert rhos == VARIANTS[vp.name].rho_levels
            units = [unit_of[vp.config_hash, c.generation_key()] for c in cells]
            expected = tune_b5_pooled([counts[i, "rgbd"] for i in units])
            assert expected.n == 2000 * len(rhos)
            for i in units:
                assert tun.pooled[vp.name, i, "rgbd"] == (expected, rhos)
    shared = unit_of[plan.variants[0].config_hash, Cell(1.0, 0.025, 0.1).generation_key()]
    values = {tun.pooled[v, shared, "rgbd"][0].sigma_px for v in ("base", "rho_1.0-1.5")}
    values.add(tun.pooled["rho_1.0-2.5", shared, "rgbd"][0].sigma_px)
    assert set(tun.sigmas(shared, "rgbd")) == values | {tun.cell[shared, "rgbd"].sigma_px}


# --------------------------------------------------------------- runs outside R (D3)

N_EVAL = N_TUNE = 20
CHUNK = 10


def _merged_plan(chunk: int = CHUNK) -> RunPlan:
    """Three variants on one configuration, outside R (rho >= 3, prior noise): base and
    RGB-only pool rho 3 and 4, ``rho_far`` pools rho 3 and 5. The rho 3 cell is shared, as
    the README rho variants share cells with the base grid."""
    base = SimConfig()
    base = dataclasses.replace(base, seeds=dataclasses.replace(base.seeds, chunk_size=chunk))
    c3, c4, c5 = (Cell(rho, 0.025, 0.2) for rho in (3.0, 4.0, 5.0))
    a = plan_runs(resolve_variants(["base", "rgb_only"]), base, cells=[c3, c4])
    b = plan_runs([Variant("rho_far", rho_levels=(3.0, 5.0))], base, cells=[c3, c5])
    units = {u.key: u for u in a.units}
    for u in b.units:
        units.setdefault(u.key, u)
    return RunPlan(a.variants + b.variants, tuple(units.values()), base)


def _direct_b5(unit: Unit, wrist: str, sigma_px: float, n_eval: int) -> Counts:
    """B5 counts on a unit's evaluation episodes at ``sigma_px``, outside the runner."""
    total = Counts()
    for k in range(len(chunk_sizes(n_eval, unit.config.seeds.chunk_size))):
        batch = generate_chunk(unit.cell, unit.config, "eval", k, n_eval)
        col = run_b5(batch, sigma_px, with_depth=wrist == "rgbd")
        total = total + count(score_batch(batch, col))
    return total


@pytest.fixture(scope="module")
def runs():
    plan = _merged_plan()
    one, timing = run_plan(plan, n_eval=N_EVAL, n_tune=N_TUNE, workers=1)
    two, _ = run_plan(plan, n_eval=N_EVAL, n_tune=N_TUNE, workers=2)
    return plan, one, two, timing


def test_run_pools_the_b5_tuning_per_variant_over_rho(runs):
    plan, res, _, _ = runs
    assert len({vp.config_hash for vp in plan.variants}) == 1
    assert len(plan.units) == 3 and len(res) == 6  # base 2, rgb_only 2, rho_far 2
    for vp in plan.variants:
        for cells in vp.b5_groups().values():
            rs = [res[vp.name, vp.config_hash, c.generation_key(), c.wrist] for c in cells]
            own = [r.b5_cell_tuning for r in rs]
            assert all(t is not None and t.n == N_TUNE for t in own)
            pooled = tune_b5_pooled([(t.wrong, t.miss, t.n) for t in own if t is not None])
            for r in rs:
                assert r.b5_tuning == pooled and r.b5_pool_rho == tuple(c.rho for c in cells)
                assert r.counts["B5"].n == r.counts[B5_CELL].n == N_EVAL
                if r.b5_cell_tuning is not None and r.b5_cell_tuning.sigma_px == pooled.sigma_px:
                    assert r.counts[B5_CELL] == r.counts["B5"]
    h = plan.variants[0].config_hash
    key3 = Cell(3.0, 0.025, 0.2).generation_key()
    base3, far3 = res["base", h, key3, "rgbd"], res["rho_far", h, key3, "rgbd"]
    assert base3.b5_pool_rho == (3.0, 4.0) and far3.b5_pool_rho == (3.0, 5.0)
    assert base3.b5_tuning is not None and far3.b5_tuning is not None
    assert base3.b5_tuning.n == far3.b5_tuning.n == 2 * N_TUNE
    # the shared cell keeps one set of episodes: B3, B5p, B5_cell and its own tuning agree
    for m in ("B3", "B5p", B5_CELL):
        assert base3.counts[m] == far3.counts[m]
    assert base3.b5_cell_tuning == far3.b5_cell_tuning and base3.b5_cell_tuning is not None
    # B5 ran at the pooled value, B5_cell at the per-cell value
    unit = next(u for u in plan.units if u.cell.generation_key() == key3)
    for r in (base3, far3):
        assert r.counts["B5"] == _direct_b5(unit, "rgbd", r.b5_tuning.sigma_px, N_EVAL)
    cell_sigma = base3.b5_cell_tuning.sigma_px
    assert base3.counts[B5_CELL] == _direct_b5(unit, "rgbd", cell_sigma, N_EVAL)


def test_run_results_do_not_depend_on_the_worker_count(runs):
    _, one, two, _ = runs
    assert set(one) == set(two)
    for k, r in one.items():
        s = two[k]
        assert r.counts == s.counts  # B3, B5, B5p and the B5_cell diagnostic
        assert r.band_counts == s.band_counts and r.distance_counts == s.distance_counts
        assert (r.b5_tuning, r.b5_cell_tuning, r.b5_pool_rho) == (
            s.b5_tuning,
            s.b5_cell_tuning,
            s.b5_pool_rho,
        )


def test_b5_runs_once_per_distinct_sigma(runs):
    _, res, _, timing = runs
    need: dict[tuple[tuple[int, int, int], str], set[float]] = {}
    for r in res.values():
        assert r.b5_tuning is not None and r.b5_cell_tuning is not None
        s = need.setdefault((r.cell.generation_key(), r.cell.wrist), set())
        s.update({r.b5_tuning.sigma_px, r.b5_cell_tuning.sigma_px})
    chunks = len(chunk_sizes(N_EVAL, CHUNK))
    assert timing["b5_evaluations"] == chunks * sum(len(s) for s in need.values())


def test_a_shared_cell_runs_b5_at_the_pooled_value_of_each_variant(monkeypatch):
    """The real tunings, with the pooled values of ``base`` and ``rho_far`` moved to two grid
    values other than the shared cell's own choice, so the runner must evaluate B5 there at
    three values (each group keeps one value for all its cells)."""
    plan = _merged_plan()
    key3 = Cell(3.0, 0.025, 0.2).generation_key()
    u3 = next(i for i, u in enumerate(plan.units) if u.cell.generation_key() == key3)
    real = g0run.b5_tunings

    def forced(plan_: RunPlan, counts: Any, cfg: B5Config | None = None) -> B5Tunings:
        tun = real(plan_, counts, cfg)
        free = sorted(set(range(len(SIGMA_GRID_PX))) - {tun.cell[u3, "rgbd"].index})
        index = {"base": free[0], "rho_far": free[1]}
        pooled = {
            k: ((dataclasses.replace(t, index=index[k[0]]), rhos) if k[0] in index else (t, rhos))
            for k, (t, rhos) in tun.pooled.items()
        }
        return B5Tunings(tun.cell, pooled)

    monkeypatch.setattr(g0run, "b5_tunings", forced)
    res, timing = run_plan(plan, n_eval=10, n_tune=10)
    h = plan.variants[0].config_hash
    base3, far3 = res["base", h, key3, "rgbd"], res["rho_far", h, key3, "rgbd"]
    assert base3.b5_tuning is not None and far3.b5_tuning is not None
    assert base3.b5_cell_tuning is not None
    sigmas = (base3.b5_tuning.sigma_px, far3.b5_tuning.sigma_px, base3.b5_cell_tuning.sigma_px)
    assert len(set(sigmas)) == 3
    unit = plan.units[u3]
    cell = _direct_b5(unit, "rgbd", sigmas[2], 10)
    for r, s in ((base3, sigmas[0]), (far3, sigmas[1])):
        assert r.counts["B5"] == _direct_b5(unit, "rgbd", s, 10)
        assert r.counts[B5_CELL] == cell
    assert base3.counts["B3"] == far3.counts["B3"] and base3.counts["B5p"] == far3.counts["B5p"]
    # every cell of the rho_far group is evaluated with the group's value
    far5 = res["rho_far", h, Cell(5.0, 0.025, 0.2).generation_key(), "rgbd"]
    assert far5.b5_tuning is not None and far5.b5_tuning.sigma_px == sigmas[1]
    assert timing["b5_evaluations"] >= 3


# ------------------------------------------------ B5_cell never enters the decision (D3)


def _fabricate(
    plan: RunPlan, wtr: dict[str, float], *, b5_cell: float | None = None, n: int = 20000
) -> dict:
    """Cell results with the given WTR per method (no simulation, as in
    ``tests/sim/test_decision.py``), optionally with a ``B5_cell`` diagnostic of WTR
    ``b5_cell``."""
    rates = dict(wtr) if b5_cell is None else {**wtr, B5_CELL: b5_cell}
    out = {}
    for vp in plan.variants:
        nb = len(vp.bands)
        for c, key in zip(vp.cells, vp.keys(), strict=True):
            r = CellResult(vp.config_hash, c, (vp.name,), vp.bands)
            counts = {}
            for m, p in rates.items():
                w = round(p * n)
                counts[m] = Counts(n=n, correct=n - w, wrong=w, wrong_twin=w, n_handoff=n)
            bands = {m: [Counts(n=n // nb, wrong=round(p * n) // nb)] * nb for m, p in wtr.items()}
            r.add(counts, bands, {"ledger": 30.0 * n, "fk": 10.0 * n}, n, {"episodes": n})
            out[key] = r
    return out


def test_b5_cell_never_enters_w_star_the_robust_flag_or_the_decision(monkeypatch):
    plan = plan_runs(resolve_variants(["all"]))
    wtr = {"B3": 0.032, "B5": 0.027, "B5p": 0.015}
    plain = run_summary(plan, _fabricate(plan, wtr), meta={"config": "prior"})
    assert plain["decision"]["outcome"] == "GO" and plain["robustness"]["robust"]
    decided: list[Any] = []
    robust_args: list[tuple[float, dict[str, float]]] = []
    decide, is_robust = report.decide, report.is_robust

    def spy_decide(inp: Any) -> Any:
        decided.append(inp)
        return decide(inp)

    def spy_robust(w: float, by_variant: dict[str, float], **kw: Any) -> bool:
        robust_args.append((w, dict(by_variant)))
        return is_robust(w, by_variant, **kw)

    monkeypatch.setattr(report, "decide", spy_decide)
    monkeypatch.setattr(report, "is_robust", spy_robust)
    fields = ("W_star", "W_star_method", "W_star_prop", "W_star_side", "WTR_R", "MR_R", "HS1_R")
    for b5_cell in (0.0, 0.5):  # as W* this would give NO-GO, or flip every variant's side
        s = run_summary(plan, _fabricate(plan, wtr, b5_cell=b5_cell), meta={"config": "prior"})
        assert s["decision"] == plain["decision"] and s["robustness"] == plain["robustness"]
        for name, v in s["variants"].items():
            p = plain["variants"][name]
            for field in (*fields, "W_star_by_band"):
                assert v[field] == p[field], (name, field)
            assert set(v["WTR_R"]) == set(METHODS) and "diagnostic_B5_cell" not in p
            diag = v["diagnostic_B5_cell"]
            assert diag["note"] == B5_CELL_NOTE and diag["n_cells"] == v["n_cells"]
            assert diag["WTR_R"]["mean"] == pytest.approx(b5_cell)
        inp = decided[-1]
        assert inp.w_star == pytest.approx(0.027) and inp.w_star_prop == pytest.approx(0.015)
        assert inp.w_star_by_variant == pytest.approx(dict.fromkeys(ROBUSTNESS_VARIANTS, 0.027))
        w, by_variant = robust_args[-1]
        assert w == pytest.approx(0.027)
        assert by_variant == pytest.approx(dict.fromkeys(ROBUSTNESS_VARIANTS, 0.027))


# --------------------------------------------------------------------- CLI smoke run


@pytest.fixture(scope="module")
def smoke(tmp_path_factory) -> Path:
    out = tmp_path_factory.mktemp("smoke") / "run"
    assert main([*SMOKE, "--out", str(out)]) == 0
    return out


def test_smoke_run_reports_the_pooled_tuning_and_the_diagnostic(smoke):
    summary = json.loads((smoke / "summary.json").read_text())
    assert summary["b5_tuning"] == report.B5_TUNING_NOTE
    v = summary["variants"]["base"]
    (group,) = v["b5_pooled"]
    assert group["group"] == "sz25mm_v0.2_rgbd" and group["rho_levels"] == [3.0, 4.0]
    assert group["n"] == 20 and len(group["cells"]) == 2
    assert [c["sigma_px"] for c in group["counts"]] == list(SIGMA_GRID_PX)
    assert group["sigma_px"] == SIGMA_GRID_PX[group["index"]]
    assert set(v["b5_sigma_px"].values()) == {group["sigma_px"]}
    assert set(v["WTR_R"]) == set(METHODS)
    diag = v["diagnostic_B5_cell"]
    assert diag["note"] == B5_CELL_NOTE and diag["n_cells"] == 2
    # the pooled counts are the sums of the per-cell curves
    per_cell = _csv(smoke / "b5_tuning_cell.csv")
    assert len(per_cell) == 2 * len(SIGMA_GRID_PX)
    assert {r["role"] for r in per_cell} == {"diagnostic (B5_cell)"}
    for i, s in enumerate(SIGMA_GRID_PX):
        rows = [r for r in per_cell if float(r["sigma_px"]) == s]
        assert sum(int(r["wrong"]) for r in rows) == group["counts"][i]["wrong"]
        assert sum(int(r["miss"]) for r in rows) == group["counts"][i]["miss"]
    for label, d in diag["cells"].items():
        (row,) = [r for r in per_cell if r["cell"] == label and r["chosen_cell"] == "1"]
        assert float(row["sigma_px"]) == d["sigma_px"] and d["n"] == 12
    pooled = _csv(smoke / "b5_tuning.csv")
    assert len(pooled) == len(SIGMA_GRID_PX)
    assert {(r["variant"], r["rho_levels"], r["n_cells"], r["n"]) for r in pooled} == {
        ("base", "3;4", "2", "20")
    }
    (chosen,) = [r for r in pooled if r["chosen"] == "1"]
    assert float(chosen["sigma_px"]) == group["sigma_px"]
    # cells.csv: rows B3, B5, B5p per cell; the diagnostic only in the B5 rows' diag columns
    cells = _csv(smoke / "cells.csv")
    assert len(cells) == 2 * 3 and {r["method"] for r in cells} == set(METHODS)
    for r in cells:
        assert (r["diag_B5_cell_sigma_px"] != "") == (r["method"] == "B5")
        if r["method"] == "B5":
            assert r["b5_pool_rho"] == "3;4" and float(r["b5_sigma_px"]) == group["sigma_px"]
            assert float(r["diag_B5_cell_sigma_px"]) == diag["cells"][r["cell"]]["sigma_px"]
            assert int(r["diag_B5_cell_n"]) == 12
    assert f"B5_cell: {B5_CELL_NOTE}" in (smoke / "README.txt").read_text()
    back = [cell_result_from_dict(d) for d in json.loads((smoke / "cell_results.json").read_text())]
    assert {r.b5_pool_rho for r in back} == {(3.0, 4.0)}
    assert all(r.b5_cell_tuning is not None and B5_CELL in r.counts for r in back)
    meta = summary["meta"]
    assert meta["errors"] is None and meta["error_model"] == "prior (est.)"
    assert meta["region"] == "outside R"


# ------------------------------------------------------------------- --errors (D12)


def test_run_base_config():
    prior, none = run_base_config(seed=5)
    assert none is None and prior.generation_hash() == base_config(seed=5).generation_hash()
    cfg, measured = run_base_config(errors=EXAMPLE, seed=5)
    assert measured is not None and measured.status == "synthetic"
    assert cfg.errors.measured is not None and cfg.errors.measured.sha256 == measured.sha256
    assert cfg.seeds.base == 5 and cfg.generation_hash() != prior.generation_hash()
    for kind in ("zero_noise", "huge_axial"):
        with pytest.raises(ValueError, match="sanity configuration"):
            run_base_config(kind, errors=EXAMPLE)


def test_cli_errors_file_is_the_base_configuration(tmp_path, capsys):
    out = tmp_path / "measured"
    assert main([*SMOKE, "--errors", str(EXAMPLE), "--out", str(out)]) == 0
    printed = capsys.readouterr().out
    text = (out / "summary.json").read_text()
    summary = json.loads(text)
    meta = summary["meta"]
    sha = hashlib.sha256(EXAMPLE.read_bytes()).hexdigest()
    assert meta["errors"]["sha256"] == sha and meta["errors"]["status"] == "synthetic"
    assert meta["errors"]["path"] == EXAMPLE_REL
    assert meta["error_model"] == "synthetic error file"
    assert meta["region"] == "outside R; synthetic error file"
    assert f"synthetic error file (sha256 {sha[:12]}...)" in summary["label"]
    assert summary["decision"]["status"] == (
        "not computed: the error file has status 'synthetic', not a measurement"
    )
    assert summary["variants"]["base"]["statistic"].startswith("mean over the run's cells")
    # the file is the base configuration, so its sha256 is in the configuration hash
    cells = [Cell(3.0, 0.025, 0.2), Cell(4.0, 0.025, 0.2)]
    cfg, measured = run_base_config(errors=EXAMPLE)
    assert measured is not None and measured.sha256 == sha
    with_file = plan_runs(resolve_variants(["base"]), cfg, cells=cells).variants[0].config_hash
    prior = plan_runs(resolve_variants(["base"]), cells=cells).variants[0].config_hash
    assert meta["variants"] == {"base": with_file} and with_file != prior
    # run metadata (ADR-070 D11): library versions, the code hash and its scope
    assert (meta["python"], meta["numpy"], meta["scipy"], meta["pyyaml"]) == (
        platform.python_version(),
        np.__version__,
        scipy.__version__,
        yaml.__version__,
    )
    assert "matplotlib" not in meta  # only with --png
    assert re.fullmatch("[0-9a-f]{64}", meta["code_sha256"])
    assert meta["code_sha256_globs"] == list(CODE_GLOBS)
    argv = meta["argv"]
    assert argv[argv.index("--errors") + 1] == EXAMPLE_REL
    assert argv[argv.index("--out") + 1] == "measured"
    assert str(tmp_path) not in text and str(REPO_ROOT) not in text
    readme = (out / "README.txt").read_text()
    assert f"errors: synthetic error file (sha256 {sha[:12]}...)" in readme
    assert "B5_cell (diagnostic only" in printed


@pytest.mark.parametrize(
    "extra", [["--config", "zero_noise"], ["--config", "huge_axial"], ["--bench"]]
)
def test_cli_errors_only_on_the_prior_configuration(tmp_path, extra):
    out = tmp_path / "x"
    with pytest.raises(SystemExit, match="--errors goes on the prior configuration only"):
        main([*SMOKE, "--errors", str(EXAMPLE), *extra, "--out", str(out)])
    assert not out.exists()


def test_cli_rejects_unreadable_error_files(tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text('{"schema": "dpt.g0.measured"}')
    for path in (tmp_path / "missing.json", bad):
        out = tmp_path / "out"
        with pytest.raises(SystemExit, match=f"--errors .*{path.name}"):
            main([*SMOKE, "--errors", str(path), "--out", str(out)])
        assert not out.exists()


def test_cli_error_messages_name_the_right_option(tmp_path):
    """``--errors <path>: <reason>`` names the file once; an invalid sanity setting without
    ``--errors`` is reported against ``--config``, not as ``--errors None``."""
    bad = tmp_path / "bad.json"
    bad.write_text('{"schema": "dpt.g0.measured"}')
    with pytest.raises(SystemExit) as info:
        main([*SMOKE, "--errors", str(bad), "--out", str(tmp_path / "o1")])
    msg = str(info.value)
    assert msg.startswith(f"--errors {bad}: ") and msg.count(str(bad)) == 1
    with pytest.raises(SystemExit) as info:
        main([*SMOKE, "--config", "huge_axial", "--huge-sigma", "0.05", "--out", str(tmp_path)])
    msg = str(info.value)
    assert msg.startswith("--config huge_axial: sigma_axial must be >= 0.1") and "None" not in msg


def _high_floor_file(path: Path) -> Path:
    """The example errors with a G depth floor a = 16 mm (synthetic; above the 15 mm level of
    the sigma_z^G 15-35 mm variant)."""
    m = load_measured(EXAMPLE)
    doc = measured_dict(
        status="synthetic",
        xy_bootstrap=m.xy_bootstrap,
        fk_covariance=m.Sigma_EE,
        offset_sigma_s=m.offset_sigma_s,
        jitter_sigma_s=m.jitter_sigma_s,
        g_depth_a=0.016,
        g_depth_b=0.008,
        source={"kind": "synthetic test file with a high G depth floor"},
        created_utc="2026-12-15T00:00:00Z",
    )
    return write_measured(path, doc)


def test_cells_below_the_g_depth_floor_stop_before_any_task(tmp_path, monkeypatch):
    """A measured G depth floor above a planned sigma_z^G (README section 9 places G where
    sigma_z(D) equals sigma_z^G; ADR-070 D12) refuses the plan before any task runs: the CLI
    exits with ``--errors <path>: ...`` and :func:`run_plan` raises ``ValueError``, instead
    of a worker failing after other chunks ran. ``_execute`` is a trap: nothing simulated."""

    def trap(*args: Any, **kwargs: Any) -> Any:
        raise AssertionError("a task ran for a plan with an unreachable sigma_z^G")

    monkeypatch.setattr(g0run, "_execute", trap)
    path = _high_floor_file(tmp_path / "high_floor.json")
    cells = ["--rho", "3.0", "--sigma-mm", "15", "20", "--speed", "0.2"]
    small = ["--n", "4", "--tune-n", "4", "--workers", "1", "--quiet"]
    out = tmp_path / "out"
    with pytest.raises(SystemExit) as info:
        main([*cells, *small, "--errors", str(path), "--out", str(out)])
    msg = str(info.value)
    assert msg.startswith(f"--errors {path}: the G depth model cannot reach sigma_z^G in 1 of 2")
    assert "rho3.00_sz15mm_v0.20" in msg and "floor 0.016" in msg and "sz20mm" not in msg
    assert not out.exists()
    cfg, _ = run_base_config(errors=path)
    plan = plan_runs(resolve_variants(["base"]), cfg, cells=[Cell(3.0, 0.015, 0.2)])
    assert g0run.unreachable_cells(plan) == [
        "rho3.00_sz15mm_v0.20: sigma_z_G must exceed the depth-model floor 0.016 m"
    ]
    with pytest.raises(ValueError, match="cannot reach sigma_z\\^G in 1 of 1 cells"):
        run_plan(plan, n_eval=4, n_tune=4)
    # the prior model's floor (2.2 mm, est.) is checked the same way, without --errors
    with pytest.raises(SystemExit, match="^the G depth model cannot reach"):
        main(["--rho", "3.0", "--sigma-mm", "2", "--speed", "0.2", *small, "--out", str(out)])
    # the example file (floor 3.1 mm) reaches every level of every README grid, R included
    cfg, _ = run_base_config(errors=EXAMPLE)
    assert g0run.unreachable_cells(plan_runs(resolve_variants(["all"]), cfg)) == []


def test_cli_guard_refuses_r_with_an_errors_file(tmp_path, monkeypatch, capsys):
    """An error file is realistic noise: R stays refused without the annotated tag. git is
    faked (no tag is created) and ``run_plan`` is a trap, so nothing in R is simulated."""

    def trap(*args: Any, **kwargs: Any) -> Any:
        raise AssertionError("the guard let a run in R through")

    def fake_git(listed: str, kind: str):
        def fake_run(cmd: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
            if "tag" in cmd and "-l" in cmd:
                return subprocess.CompletedProcess(cmd, 0, stdout=listed, stderr="")
            if "cat-file" in cmd:
                code = 0 if kind else 128
                return subprocess.CompletedProcess(cmd, code, stdout=f"{kind}\n", stderr="")
            raise AssertionError(f"unexpected command {cmd}")

        return fake_run

    monkeypatch.setattr(g0run, "run_plan", trap)
    argv = ["--errors", str(EXAMPLE), "--n", "10", "--tune-n", "10", "--workers", "1", "--quiet"]
    for extra, listed, kind, reason in (
        ([], "", "", "no --confirm-prereg"),
        (["--confirm-prereg"], "", "", "lists no tag"),
        (["--confirm-prereg"], "prereg/g0\n", "commit", "lists no tag"),  # lightweight tag
    ):
        monkeypatch.setattr(subprocess, "run", fake_git(listed, kind))
        out = tmp_path / "r"
        assert main([*argv, *extra, "--out", str(out)]) == 2
        err = capsys.readouterr().err
        assert "refused" in err and reason in err and "(45 inside the realistic region R)" in err
        assert not out.exists()


def test_metadata_argv_has_no_local_directories(tmp_path):
    argv = ["--errors", str(EXAMPLE), f"--out={tmp_path / 'o'}", "--n", "5"]
    argv += ["--baselines-conf", str(DEFAULT_BASELINES_CONF)]
    assert g0run._argv_for_meta(argv) == [
        *("--errors", EXAMPLE_REL, "--out=o", "--n", "5"),
        *("--baselines-conf", "sim/g0/conf/baselines.yaml"),
    ]


def test_bench_projects_b5_once_per_needed_sigma():
    """``--bench`` simulates rho 3 with the prior noise and rho 1 with zero noise only."""
    res = bench(2, workers=1)
    plan = plan_runs(resolve_variants(["all"]))
    assert (res["units"], res["cells_evaluated"]) == (len(plan.units), plan.n_cells) == (273, 318)
    # upper bound: the pooled value of every variant containing the cell, plus B5_cell
    assert res["b5_evaluations_max"] == sum(len(vp.cells) for vp in plan.variants) + plan.n_cells


# ------------------------------------------------------------------- code hash (D11)


def test_cli_code_hash(capsys):
    assert main(["--code-hash"]) == 0
    printed = capsys.readouterr().out.strip()
    assert re.fullmatch("[0-9a-f]{64}", printed) and printed == code_fingerprint()


def test_code_hash_scope_is_the_adr_070_d11_list():
    assert CODE_MODULE_GLOBS == (
        "sim/__init__.py",
        "sim/g0/*.py",
        "dpt/__init__.py",
        "dpt/core/*.py",
        "dpt/prior/*.py",
        "dpt/assoc/*.py",
        "dpt/platform/__init__.py",
        "dpt/platform/so101.py",
        "dpt/platform/reach.py",
    )
    assert CODE_DATA_GLOBS == (
        "hardware/so101/so101_new_calib.urdf",
        "hardware/so101/mount_d405.yaml",
        "hardware/so101/README.md",
        "sim/g0/conf/*.yaml",
    )
    assert CODE_GLOBS == CODE_MODULE_GLOBS + CODE_DATA_GLOBS
    files = {p.resolve() for p in code_files()}
    for path in (URDF_PATH, MOUNT_D405_PATH, PIN_README_PATH, DEFAULT_BASELINES_CONF):
        assert Path(path).resolve() in files
    rel = _rel(code_files())
    assert "sim/g0/SPEC.md" not in rel  # frozen by its own sha256 in the pre-registration
    outside = ("dpt/platform/calib/", "dpt/platform/capture/", "dpt/platform/recorder/", "dpt/cli/")
    assert not [r for r in rel if r.startswith(outside) or "__pycache__" in r]


#: Runs in a fresh interpreter: imports the runner and the measured-error loader, makes a
#: smoke run with PNG maps, one with the example error file and a tiny ``--bench`` (all
#: outside R), then prints the repository modules loaded and the non-Python repository files
#: opened for reading (``open`` audit events), with the code hash stubbed out so that its own
#: reads do not count.
CLOSURE_SCRIPT = r"""
import contextlib, importlib.util, io, json, os, sys
from pathlib import Path

events = []


def hook(event, args):
    if event == "open" and args and not isinstance(args[0], int):
        try:
            mode = args[1] if len(args) > 1 else None
            flags = args[2] if len(args) > 2 else 0
            events.append((os.fsdecode(os.fspath(args[0])), mode, flags))
        except Exception:
            pass


sys.addaudithook(hook)

import sim.g0.measured  # noqa: E402,F401
import sim.g0.run as run  # noqa: E402

out, example = Path(sys.argv[1]), sys.argv[2]
run.code_fingerprint = lambda *a, **k: "0" * 64
common = ["--rho", "3.0", "--sigma-mm", "25", "--speed", "0.2", "--n", "4", "--tune-n", "4"]
common += ["--workers", "1", "--quiet"]
png = ["--png"] if importlib.util.find_spec("matplotlib") else []
with contextlib.redirect_stdout(io.StringIO()):
    assert run.main([*common, *png, "--out", str(out / "prior")]) == 0
    assert run.main([*common, "--errors", example, "--out", str(out / "errors")]) == 0
    assert run.main(["--bench", "--bench-n", "2", "--workers", "1", "--quiet"]) == 0
repo = Path(run.REPO_ROOT).resolve()


def rel(path):
    p = Path(path).resolve()
    if not p.is_relative_to(repo):
        return None
    r = p.relative_to(repo)
    return None if ".venv" in r.parts or "__pycache__" in r.parts else r.as_posix()


files = [getattr(m, "__file__", None) for m in list(sys.modules.values())]
modules = sorted({r for f in files if isinstance(f, str) and (r := rel(f))})
write = os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_APPEND
read = set()
for path, mode, flags in events:
    r = rel(path)
    if r is None or r.endswith((".py", ".pyc")):
        continue
    if (mode and any(c in mode for c in "wax+")) or (mode is None and flags & write):
        continue
    read.add(r)
print(json.dumps({"modules": modules, "read": sorted(read), "png": bool(png)}))
"""


def test_code_hash_covers_the_import_closure_and_the_data_files(tmp_path):
    """ADR-070 D11: every repository module a run imports (reports and plots included) and
    every repository file it reads is covered by the code hash; the ``--errors`` input is a
    configuration (its sha256 is in the configuration hash), not code."""
    env = {**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}
    res = subprocess.run(
        [sys.executable, "-c", CLOSURE_SCRIPT, str(tmp_path), str(EXAMPLE)],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        timeout=600,
        env=env,
        check=False,
    )
    assert res.returncode == 0, res.stderr[-3000:]
    seen = json.loads(res.stdout.strip().splitlines()[-1])
    loaded, read = set(seen["modules"]), set(seen["read"])
    modules = _rel(code_files(globs=CODE_MODULE_GLOBS))
    lazy = {"sim/g0/episode.py", "sim/g0/world.py", "dpt/platform/so101.py"}
    assert {"sim/g0/run.py", "sim/g0/measured.py", "sim/g0/report.py"} | lazy <= loaded
    assert loaded <= modules, f"imported but not in the code hash: {sorted(loaded - modules)}"
    extra = modules - loaded - COVERED_NOT_IMPORTED
    assert not extra, f"in the code hash but never imported: {sorted(extra)}"
    assert EXAMPLE_REL in read
    data = read - {EXAMPLE_REL}
    assert data <= _rel(code_files()), f"read but not in the code hash: {sorted(data)}"
    assert data == _rel(code_files(globs=CODE_DATA_GLOBS))


def test_code_hash_ignores_bring_up_code(tmp_path):
    """On a temporary copy of the covered files and the bring-up packages (the repository is
    never modified): changes outside the import closure leave the hash unchanged, changes
    inside it change it."""
    root = tmp_path / "repo"
    for p in code_files():
        dst = root / p.relative_to(REPO_ROOT)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(p, dst)
    outside = ("dpt/platform/capture", "dpt/platform/calib", "dpt/platform/recorder", "dpt/cli")
    for d in outside:
        shutil.copytree(REPO_ROOT / d, root / d, ignore=shutil.ignore_patterns("__pycache__"))
    h = code_fingerprint(root)
    assert h == code_fingerprint()
    for d in outside:
        p = sorted((root / d).glob("*.py"))[-1]
        p.write_text(p.read_text() + "\n# bring-up fix\n")
        (root / d / "new_module.py").write_text('"""A new bring-up module."""\n')
    (root / "sim" / "g0" / "SPEC.md").write_text("frozen by its own sha256\n")
    (root / "sim" / "g0" / "__pycache__").mkdir()
    (root / "sim" / "g0" / "__pycache__" / "run.cpython-313.pyc").write_bytes(b"\0")
    assert code_fingerprint(root) == h
    for rel in (
        "sim/g0/run.py",
        "sim/g0/measured.py",
        "dpt/core/se3.py",
        "dpt/platform/so101.py",
        "hardware/so101/README.md",
        "hardware/so101/so101_new_calib.urdf",
        "hardware/so101/mount_d405.yaml",
        "sim/g0/conf/baselines.yaml",
    ):
        p = root / rel
        old = p.read_bytes()
        p.write_bytes(old + b"\n")
        assert code_fingerprint(root) != h, rel
        p.write_bytes(old)
    assert code_fingerprint(root) == h
    (root / "dpt" / "prior" / "new_term.py").write_text("")
    assert code_fingerprint(root) != h
