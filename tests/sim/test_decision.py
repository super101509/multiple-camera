"""The README section 9 decision table, its numbers and the run summary (no simulation)."""

from __future__ import annotations

import csv
import json
import math

import pytest

from sim.g0.config import BASE_GRID, VARIANTS, Cell
from sim.g0.decision import (
    BAND,
    CONSEQUENCE,
    ROBUSTNESS_VARIANTS,
    TAU,
    DecisionInputs,
    HardwareChecks,
    Outcome,
    RealChecks,
    apply_override,
    binomial_tail,
    decide,
    is_robust,
    nis_screen,
    nis_screen_band,
    override_fires,
    prob_zero,
    simulator_outcome,
)
from sim.g0.report import (
    CellResult,
    cell_result_from_dict,
    cell_result_to_dict,
    decision_eligibility,
    run_summary,
    write_reports,
)
from sim.g0.scoring import Counts
from sim.g0.variants import (
    HANDOFF_BANDS,
    angle_bands,
    band_index,
    distance_index,
    distance_labels,
    plan_runs,
    resolve_variants,
)

ALL_SAME_SIDE = dict.fromkeys(ROBUSTNESS_VARIANTS, 0.04)


# ------------------------------------------------------------------- README numbers


def test_readme_numbers():
    assert binomial_tail(3, 16, 0.025) == pytest.approx(0.0069, abs=5e-5)
    assert prob_zero(16, 0.025) == pytest.approx(0.67, abs=5e-3)
    lo, hi = nis_screen_band()
    assert (round(lo, 2), round(hi, 2)) == (1.22, 2.97)
    assert 1.0 - 0.975**10 == pytest.approx(0.22, abs=5e-3)  # README: 22 % of plants
    assert (TAU, BAND) == (0.025, (0.020, 0.030))
    assert nis_screen([2.0] * 20) and not nis_screen([4.0] * 20) and not nis_screen([1.0] * 20)


# -------------------------------------------------------------------- the table


@pytest.mark.parametrize(
    ("w_star", "robust", "expected"),
    [
        (0.0, True, Outcome.NO_GO),
        (0.0199, True, Outcome.NO_GO),
        (0.020, False, Outcome.NO_GO_MARGINAL),
        (0.0249, True, Outcome.NO_GO_MARGINAL),
        (0.025, False, Outcome.GO_MARGINAL),
        (0.025, True, Outcome.GO),
        (0.0299, False, Outcome.GO_MARGINAL),
        (0.0299, True, Outcome.GO),
        (0.030, False, Outcome.GO),
        (0.30, False, Outcome.GO),
    ],
)
def test_simulator_outcome(w_star, robust, expected):
    assert simulator_outcome(w_star, robust) == expected


def test_simulator_outcome_rejects_bad_input():
    with pytest.raises(ValueError):
        simulator_outcome(math.nan, True)
    with pytest.raises(ValueError):
        simulator_outcome(0.02, True, tau=0.04)


def test_robustness_is_same_side_of_tau():
    assert is_robust(0.027, {"a": 0.025, "b": 0.05})
    assert not is_robust(0.027, {"a": 0.024, "b": 0.05})
    assert is_robust(0.015, {"a": 0.0, "b": 0.0249})
    assert not is_robust(0.015, {"a": 0.025})


def test_missing_variants_are_not_robust():
    partial = {k: 0.04 for k in ROBUSTNESS_VARIANTS[:3]}
    d = decide(DecisionInputs(w_star=0.027, w_star_by_variant=partial))
    assert not d.robust and not d.robustness_complete and d.outcome == Outcome.GO_MARGINAL
    assert set(d.missing_variants) == set(ROBUSTNESS_VARIANTS[3:])
    d = decide(DecisionInputs(w_star=0.027, w_star_by_variant=ALL_SAME_SIDE))
    assert d.robust and d.outcome == Outcome.GO


def test_override_uses_the_best_of_b3_and_b5_and_only_upgrades():
    assert override_fires(3, 5) and override_fires(3, 3)
    assert not override_fires(2, 7)  # the best of B3/B5 made only 2
    with pytest.raises(ValueError):
        override_fires(17, 0)
    assert apply_override(Outcome.NO_GO, True) == Outcome.GO_MARGINAL
    assert apply_override(Outcome.NO_GO_MARGINAL, True) == Outcome.GO_MARGINAL
    assert apply_override(Outcome.GO_MARGINAL, True) == Outcome.GO_MARGINAL
    assert apply_override(Outcome.GO, True) == Outcome.GO
    assert apply_override(Outcome.NO_GO, False) == Outcome.NO_GO
    d = decide(DecisionInputs(w_star=0.01, real=RealChecks(wrong_b3=4, wrong_b5=3)))
    assert d.override_fired and d.simulator_outcome == Outcome.NO_GO
    assert d.outcome == Outcome.GO_MARGINAL


def test_zero_real_errors_never_downgrade():
    inp = DecisionInputs(w_star=0.031, real=RealChecks(wrong_b3=0, wrong_b5=0))
    d = decide(inp)
    assert d.outcome == Outcome.GO and not d.override_fired
    assert any("prove little" in n for n in d.notes)


def test_controls_flag_a_pipeline_bug_without_changing_the_outcome():
    real = RealChecks(wrong_b3=1, wrong_b5=1, control_wrong=1)
    d = decide(DecisionInputs(w_star=0.022, real=real))
    assert d.controls_alarm and d.outcome == Outcome.NO_GO_MARGINAL


def test_provisional_flag():
    assert decide(DecisionInputs(w_star=0.03)).provisional
    assert not decide(DecisionInputs(w_star=0.03, errors_measured_by_day8=True)).provisional


@pytest.mark.parametrize(
    ("hw", "fires"),
    [
        (HardwareChecks(eta_fk=0.5, fk_r95_m=0.004, d_min_m=0.01), True),  # (A) at the edge
        (HardwareChecks(eta_fk=0.49, fk_r95_m=0.01, d_min_m=0.01), False),
        (HardwareChecks(eta_fk=0.9, fk_r95_m=0.0039, d_min_m=0.01), False),
        (HardwareChecks(contact_error_median_m=0.0101), True),  # (B)
        (HardwareChecks(contact_error_median_m=0.010), False),  # "> 10 mm" is strict
        (HardwareChecks(), False),
    ],
)
def test_hardware_branch_is_independent(hw, fires):
    d = decide(DecisionInputs(w_star=0.01, hardware=hw))
    assert d.hardware_branch == fires and d.outcome == Outcome.NO_GO


def test_w_prop_cap_is_an_open_question_off_by_default():
    inp = DecisionInputs(w_star=0.031, w_star_by_variant=ALL_SAME_SIDE, w_star_prop=0.019)
    d = decide(inp)
    assert d.outcome == Outcome.GO and d.w_prop_cap_would_apply and not d.w_prop_cap_applied
    capped = decide(
        DecisionInputs(
            w_star=0.031, w_star_by_variant=ALL_SAME_SIDE, w_star_prop=0.019, cap_on_w_prop=True
        )
    )
    assert capped.outcome == Outcome.GO_MARGINAL and capped.w_prop_cap_applied
    assert not decide(DecisionInputs(w_star=0.031, w_star_prop=0.02)).w_prop_cap_would_apply


def test_every_outcome_has_its_consequence():
    for o in Outcome:
        assert CONSEQUENCE[o]
    d = decide(DecisionInputs(w_star=0.0))
    assert d.consequence == CONSEQUENCE[Outcome.NO_GO]
    assert d.as_dict()["outcome"] == "NO-GO"


# ------------------------------------------------------------- angle bands


def test_angle_bands():
    assert angle_bands((40.0, 80.0)) == ((40, 50), (50, 60), (60, 70), (70, 80))
    assert len(angle_bands((0.0, 90.0))) == 9
    idx = band_index(
        [math.radians(a) for a in (40.0, 49.9, 50.0, 80.0, 81.0)], angle_bands((40, 80))
    )
    assert idx.tolist() == [0, 0, 1, 3, -1]


# -------------------------------------------------------- summary on fabricated results


def fabricate(plan, wtr: dict[str, float], n: int = 20000, shift: dict | None = None):
    """Cell results with the given WTR per method (no simulation); ``shift`` adds a
    per-variant offset to every method."""
    out = {}
    for vp in plan.variants:
        d = (shift or {}).get(vp.name, 0.0)
        for c, key in zip(vp.cells, vp.keys(), strict=True):
            if key in out:
                continue
            r = CellResult(vp.config_hash, c, (vp.name,), vp.bands)
            counts = {}
            for m, p in wtr.items():
                w = round((p + d) * n)
                counts[m] = Counts(n=n, correct=n - w, wrong=w, wrong_twin=w, n_handoff=n)
            nb = len(vp.bands)
            bands = {
                m: [Counts(n=n // nb, wrong=round((p + d) * n) // nb)] * nb for m, p in wtr.items()
            }
            r.add(counts, bands, {"ledger": 30.0 * n, "fk": 10.0 * n}, n, {"episodes": n})
            out[key] = r
    return out


def test_decision_only_for_the_prior_45_cell_grid():
    assert decision_eligibility(plan_runs(resolve_variants(["base"])))[0]
    assert not decision_eligibility(plan_runs(resolve_variants(["base"])), "zero_noise")[0]
    custom = plan_runs(resolve_variants(["base"]), cells=[Cell(3.0, 0.025, 0.1)])
    assert not decision_eligibility(custom)[0]
    assert not decision_eligibility(plan_runs(resolve_variants(["rgb_only"])))[0]


def test_run_summary_on_the_full_grid():
    plan = plan_runs(resolve_variants(["all"]))
    assert len(plan.variants) == len(VARIANTS) == 1 + len(ROBUSTNESS_VARIANTS)
    base = next(vp for vp in plan.variants if vp.name == "base")
    assert set(base.cells) == set(BASE_GRID) and len(plan.units) == 273
    res = fabricate(plan, {"B3": 0.032, "B5": 0.027, "B5p": 0.015})
    s = run_summary(plan, res, meta={"config": "prior"})
    v = s["variants"]["base"]
    assert v["n_cells"] == 45 and v["W_star_method"] == "B5"
    assert v["W_star"] == pytest.approx(0.027) and v["W_star_prop"] == pytest.approx(0.015)
    assert v["statistic"].startswith("WTR_R")
    assert v["trace_shares"] == pytest.approx({"fk": 0.25, "ledger": 0.75})
    assert set(v["W_star_by_band"]) == {"40-50deg", "50-60deg", "60-70deg", "70-80deg"}
    assert s["robustness"]["robust"] and s["decision"]["outcome"] == "GO"
    assert s["decision"]["provisional"] and s["decision"]["w_prop_cap_would_apply"]
    # one variant on the other side of tau: not robust, GO-marginal
    res = fabricate(plan, {"B3": 0.032, "B5": 0.027, "B5p": 0.015}, shift={"student_t4": -0.01})
    s = run_summary(plan, res, meta={"config": "prior"})
    assert not s["robustness"]["robust"] and s["decision"]["outcome"] == "GO-marginal"


def test_run_summary_is_not_robust_while_variants_are_missing():
    # SPEC O4: a variant without W* makes the robust flag false (as decision.decide does)
    plan = plan_runs(resolve_variants(["base", "errors_x1.25"]))
    res = fabricate(plan, {"B3": 0.032, "B5": 0.027, "B5p": 0.015})
    s = run_summary(plan, res, meta={"config": "prior"})
    rob = s["robustness"]
    assert not rob["robust"] and not rob["complete"]
    assert set(rob["missing_variants"]) == set(ROBUSTNESS_VARIANTS) - {"errors_x1.25"}
    assert s["decision"]["robust"] is False and s["decision"]["outcome"] == "GO-marginal"


def test_handoff_distance_bins_round_trip():
    plan = plan_runs(resolve_variants(["base"]))
    vp = plan.variants[0]
    r = CellResult(vp.config_hash, vp.cells[0], ("base",), vp.bands)
    nd = len(HANDOFF_BANDS) + 1
    dist = {m: [Counts(n=10, correct=9, wrong=1)] * nd for m in ("B3", "B5", "B5p")}
    bands = {m: [Counts()] * len(vp.bands) for m in ("B3", "B5", "B5p")}
    counts = {m: Counts(n=10 * nd, correct=9 * nd, wrong=nd) for m in ("B3", "B5", "B5p")}
    diag = {"with_t0": 4.0, "handoff_distance_sum": 0.8, "handoff_distance_max": 0.25}
    r.add(counts, bands, {}, 0, diag, distance_counts=dist)
    r.add(counts, bands, {}, 0, {"with_t0": 0.0, "handoff_distance_min": math.inf})
    assert r.handoff_distance_mean() == pytest.approx(0.2)
    back = cell_result_from_dict(json.loads(json.dumps(cell_result_to_dict(r))))
    assert back.distance_counts == r.distance_counts and back.distance_bands == HANDOFF_BANDS
    assert back.diag["handoff_distance_min"] == math.inf
    assert back.diag["handoff_distance_max"] == pytest.approx(0.25)
    labels = distance_labels()
    assert labels[0] == "0-0.15m" and labels[-1] == "no_t0" and len(labels) == nd
    idx = distance_index([0.1, 0.15, 0.2499, 0.31, math.nan, 2.0], HANDOFF_BANDS)
    assert idx.tolist() == [0, 1, 2, 4, nd - 1, -1]


def test_reports_round_trip(tmp_path):
    plan = plan_runs(resolve_variants(["base"]))
    res = fabricate(plan, {"B3": 0.01, "B5": 0.005, "B5p": 0.002}, n=1000)
    s = run_summary(plan, res, meta={"config": "prior"})
    assert s["decision"]["outcome"] == "NO-GO"
    paths = write_reports(tmp_path, s, res, plan, png=True)
    names = {p.name for p in paths}
    assert {"summary.json", "cells.csv", "bands.csv", "map_base_rgbd.png"} <= names
    assert json.loads((tmp_path / "summary.json").read_text())["decision"]["outcome"] == "NO-GO"
    with (tmp_path / "cells.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 45 * 3 and {r["in_R"] for r in rows} == {"1"}
    r0 = next(iter(res.values()))
    assert cell_result_from_dict(cell_result_to_dict(r0)).counts == r0.counts
