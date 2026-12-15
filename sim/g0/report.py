"""G0 simulator outputs: per-cell results, grid summaries, JSON / CSV files and PNG maps.

README section 9 ("Simulator specification" and "Deliverables") asks for, per cell: n, the
wrong-twin count, the miss count, HS@1 and its Wilson CI; over the grid: ``WTR_R`` per
baseline, ``W* = min(WTR_R(B3), WTR_R(B5))``, ``W*_prop = WTR_R(B5p)``, each error term's
share of ``tr S``, ``W*`` by approach-angle band, every robustness variant and the
*robust* flag; and B3 and B5 failure-region maps per speed and wrist sensor.

* ``WTR_R`` of a variant is the unweighted mean of the per-cell WTR over its cells (README
  section 9 formula); its interval covers Monte Carlo noise only.
* Handoff distance (README section 9: "recorded as a factor"): counts per handoff-distance
  band (:data:`sim.g0.variants.HANDOFF_BANDS`, plus a bin for episodes without ``t_0``)
  per cell and method (``handoff.csv``), the mean over cells of the per-cell band WTR per
  variant, and the mean, smallest and largest handoff distance per cell.
* Shares of ``tr S``: :func:`dpt.prior.projection.trace_contributions` of the target entry
  on the 2 x 2 pixel block at the handoff frame (``t_0``, or frame 0 without ``t_0``),
  averaged over a cell's episodes; a term's share is its mean contribution over the mean
  trace (README H1.2 reads the ledger term against the robot terms).
* The decision table (:mod:`sim.g0.decision`) is evaluated only when the base variant
  covers the 45-cell grid in R under the prior error model or a measured error file
  (status ``measured``); it is provisional under the prior model and always
  simulator-only (no real-data checks).
* **B5 tuning pooled over rho** (ADR-070 D3): results are kept per variant
  (:data:`ResultKey`), because B5's ``sigma_iso`` is chosen per (variant, ``sigma_z^G``,
  speed, wrist) group on the tuning counts summed over the variant's rho levels. Per group,
  ``summary.json`` ("b5_pooled") and ``b5_tuning.csv`` hold the pooled counts per
  ``sigma_iso`` and the chosen value. The per-cell ("oracle-rho") choice is evaluated as the
  diagnostic line ``B5_cell`` (:data:`sim.g0.baselines.B5_CELL`): ``summary.json``
  "diagnostic_B5_cell" (per-cell ``sigma_iso``, WTR, MR and its ``WTR_R``), the
  ``diag_B5_cell_*`` columns of the B5 rows of ``cells.csv`` and ``b5_tuning_cell.csv``. It
  never enters ``W*``, :func:`sim.g0.decision.decide`, the robust flag, the override or the
  ``W*_prop`` cap.

Every number these files hold comes from the simulator, under the prior error model (est.),
a measured or synthetic error file (:mod:`sim.g0.measured`; labelled with its status and
sha256) or a sanity configuration (labelled); nothing here is a measurement on the robot.
For custom cells (smoke runs), sanity configurations and synthetic error files the "WTR_R"
and "W*" fields are means over the run's cells, labelled as such, not G0 statistics.
"""

from __future__ import annotations

import csv
import dataclasses
import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from sim.g0.baselines import B5_CELL, METHODS, B5Tuning
from sim.g0.config import BASE_GRID, Cell
from sim.g0.decision import (
    BAND,
    ROBUSTNESS_VARIANTS,
    TAU,
    DecisionInputs,
    decide,
    is_robust,
    missing_variants,
)
from sim.g0.scoring import Counts, grid_mean
from sim.g0.variants import (
    HANDOFF_BANDS,
    RunPlan,
    VariantKey,
    VariantPlan,
    b5_group_label,
    band_label,
    distance_labels,
)

#: Methods entering W* (README sections 2 and 9) and the secondary statistic.
W_STAR_METHODS: tuple[str, ...] = ("B3", "B5")
W_PROP_METHOD = "B5p"
#: Honesty label written into every output file.
LABEL = (
    "G0 simulator under the prior error model (every input est.); not a measurement on the "
    "robot; README section 9"
)
#: What the ``B5_cell`` diagnostic is (ADR-070 D3), written next to every number of it.
B5_CELL_NOTE = (
    "diagnostic only (ADR-070 D3): B5 with sigma_iso tuned per cell on the cell's own tuning "
    "counts (an oracle that knows rho); never enters W*, the decision, the robust flag, the "
    "override or the W*_prop cap"
)
#: How B5 is tuned (ADR-070 D3, D4), for the summaries.
B5_TUNING_NOTE = (
    "one sigma_iso per (variant, sigma_z^G level, speed, wrist sensor), chosen on the B5 "
    "tuning counts summed over the variant's rho levels in the run (ADR-070 D3) by the D4 "
    "criterion: lowest pooled WTR among the values whose pooled MR is within mr_tolerance of "
    "the lowest pooled MR, then lowest MR, then smallest sigma_iso"
)

#: Key of one result: ``(variant, config_hash, generation_key, wrist)`` (ADR-070 D3: B5 is
#: tuned per variant, so results are per variant; the episodes stay shared).
ResultKey = VariantKey


def _errors_status(errors: Mapping[str, Any] | None) -> str | None:
    """``status`` of a measured-error summary (:meth:`MeasuredErrors.summary`), or None."""
    if not errors:
        return None
    return str(errors.get("status"))


def _errors_source(errors: Mapping[str, Any]) -> str:
    """Short description of an error file: status and the start of its sha256."""
    sha = str(errors.get("sha256") or "")[:12]
    return f"{_errors_status(errors)} error file (sha256 {sha}...)"


def run_label(config_kind: str = "prior", errors: Mapping[str, Any] | None = None) -> str:
    """Honesty label of a run's outputs; ``errors`` is the run's measured-error summary
    (:meth:`sim.g0.measured.MeasuredErrors.summary`, ``meta["errors"]``) or None."""
    if config_kind != "prior":
        return (
            f"G0 simulator, {config_kind} sanity configuration (README section 9 sanity "
            "tests); not a G0 statistic and not a measurement on the robot"
        )
    if not errors:
        return LABEL
    if _errors_status(errors) == "measured":
        return (
            f"G0 simulator under the {_errors_source(errors)}: robot errors and sigma_z(D) "
            "from the file, every other input the prior model (est.); a simulation, not a "
            "measurement on the robot; README section 9"
        )
    return (
        f"G0 simulator under a {_errors_source(errors)}: not measured on the robot, every "
        "other input the prior model (est.); not a G0 statistic; README section 9"
    )


def _map_source(config_kind: str, errors: Mapping[str, Any] | None) -> str:
    """Source line of the PNG maps."""
    if config_kind != "prior":
        return f"simulator, {config_kind} sanity configuration"
    if errors:
        return f"simulator, {_errors_source(errors)}"
    return "simulator, prior error model (est.)"


# ------------------------------------------------------------------------------ results


@dataclass
class CellResult:
    """Aggregated results of one (variant, configuration, cell, wrist sensor); additive over
    chunks. Variants that share a configuration and cell share the episodes, hence the B3,
    B5p and ``B5_cell`` counts; B5's counts are per variant (ADR-070 D3).

    Attributes:
        config_hash: generation hash of the configuration.
        cell: the cell, with its wrist sensor.
        variants: the variant this result belongs to (one name; results are per variant).
        bands: approach-angle bands (deg).
        distance_bands: handoff-distance bands (m); ``distance_counts`` has one more bin,
            the episodes without ``t_0``.
        counts: :class:`~sim.g0.scoring.Counts` per method (B3, B5, B5p) and for the
            :data:`~sim.g0.baselines.B5_CELL` diagnostic.
        band_counts: per method (B3, B5, B5p), one :class:`Counts` per band.
        distance_counts: per method (B3, B5, B5p), one :class:`Counts` per handoff-distance
            bin.
        b5_tuning: the B5 tuning B5 was evaluated with: pooled over the rho levels
            :attr:`b5_pool_rho` of the cell's (variant, ``sigma_z^G``, speed, wrist) group
            (ADR-070 D3).
        b5_cell_tuning: the cell's own tuning (its counts only), which the ``B5_cell``
            diagnostic was evaluated with.
        b5_pool_rho: rho levels whose tuning counts were pooled into :attr:`b5_tuning`.
        trace_sum: per error term, summed ``tr S`` contribution of the target entry at the
            handoff frame (px^2); trace_n: number of episodes summed.
        diag: summed diagnostics (episodes, frames, rejected, t0, cone fallbacks, ...).
        seconds: summed wall time per stage.
    """

    config_hash: str
    cell: Cell
    variants: tuple[str, ...]
    bands: tuple[tuple[float, float], ...]
    distance_bands: tuple[tuple[float, float], ...] = HANDOFF_BANDS
    counts: dict[str, Counts] = field(default_factory=dict)
    band_counts: dict[str, list[Counts]] = field(default_factory=dict)
    distance_counts: dict[str, list[Counts]] = field(default_factory=dict)
    b5_tuning: B5Tuning | None = None
    trace_sum: dict[str, float] = field(default_factory=dict)
    trace_n: int = 0
    diag: dict[str, float] = field(default_factory=dict)
    seconds: dict[str, float] = field(default_factory=dict)
    b5_cell_tuning: B5Tuning | None = None
    b5_pool_rho: tuple[float, ...] = ()

    @property
    def variant(self) -> str:
        """The variant of this result (``;``-joined if an old result lists several)."""
        return ";".join(self.variants)

    @property
    def key(self) -> ResultKey:
        return (self.variant, self.config_hash, self.cell.generation_key(), self.cell.wrist)

    def add(
        self,
        counts: Mapping[str, Counts],
        band_counts: Mapping[str, Sequence[Counts]],
        trace_sum: Mapping[str, float],
        trace_n: int,
        diag: Mapping[str, float],
        seconds: Mapping[str, float] | None = None,
        *,
        distance_counts: Mapping[str, Sequence[Counts]] | None = None,
    ) -> None:
        """Merge one chunk."""
        for m, c in counts.items():
            self.counts[m] = self.counts.get(m, Counts()) + c
        for target, add in (
            (self.band_counts, band_counts),
            (self.distance_counts, distance_counts or {}),
        ):
            for m, bc in add.items():
                cur = target.get(m)
                target[m] = (
                    list(bc) if cur is None else [a + b for a, b in zip(cur, bc, strict=True)]
                )
        for k, v in trace_sum.items():
            self.trace_sum[k] = self.trace_sum.get(k, 0.0) + float(v)
        self.trace_n += int(trace_n)
        for k, v in diag.items():
            if k.endswith("_min"):
                self.diag[k] = min(self.diag.get(k, math.inf), float(v))
            elif k.endswith("_max"):
                self.diag[k] = max(self.diag.get(k, -math.inf), float(v))
            else:
                self.diag[k] = self.diag.get(k, 0.0) + float(v)
        for k, v in (seconds or {}).items():
            self.seconds[k] = self.seconds.get(k, 0.0) + float(v)

    def trace_means(self) -> dict[str, float]:
        """Mean contribution of each error term to ``tr S`` (px^2) at the handoff frame."""
        n = max(self.trace_n, 1)
        return {k: v / n for k, v in sorted(self.trace_sum.items())}

    def trace_shares(self) -> dict[str, float]:
        """Each term's share of the mean ``tr S`` (shares sum to 1)."""
        means = self.trace_means()
        total = sum(means.values())
        return {k: (v / total if total > 0 else float("nan")) for k, v in means.items()}

    def wtr(self, method: str) -> float:
        c = self.counts[method]
        return c.wrong / c.n if c.n else float("nan")

    def handoff_distance_mean(self) -> float:
        """Mean handoff distance (m) over the episodes with ``t_0`` (NaN without any)."""
        n = self.diag.get("with_t0", 0.0)
        return self.diag.get("handoff_distance_sum", math.nan) / n if n else math.nan


# ---------------------------------------------------------------------------- summaries


def _clean(x: Any) -> Any:
    """JSON-safe copy: NaN and infinities become None, numpy scalars become Python ones."""
    if isinstance(x, dict):
        return {str(k): _clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_clean(v) for v in x]
    if isinstance(x, (np.floating, float)):
        f = float(x)
        return f if math.isfinite(f) else None
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.bool_,)):
        return bool(x)
    return x


def _rate_block(cells: Sequence[CellResult], method: str, attr_k: str, attr_n: str) -> dict:
    """README section 9 grid mean of one per-cell rate with its Monte Carlo interval."""
    n = [max(getattr(r.counts[method], attr_n), 1) for r in cells]
    p = [getattr(r.counts[method], attr_k) / k for r, k in zip(cells, n, strict=True)]
    mean, lo, hi = grid_mean(p, n)
    return {"mean": mean, "mc_lo": lo, "mc_hi": hi}


def b5_pool_records(cells: Sequence[CellResult]) -> list[dict[str, Any]]:
    """Per B5 tuning group of a variant (ADR-070 D3): the pooled rho levels and cells, the
    pooled counts per ``sigma_iso`` and the chosen value (``summary.json`` "b5_pooled")."""
    groups: dict[tuple[int, int, str], list[CellResult]] = {}
    for r in cells:
        if r.b5_tuning is not None:
            _, s, v = r.cell.generation_key()
            groups.setdefault((s, v, r.cell.wrist), []).append(r)
    out = []
    for _, rs in sorted(groups.items()):
        rs = sorted(rs, key=lambda r: r.cell.rho)
        t = rs[0].b5_tuning
        assert t is not None
        c0 = rs[0].cell
        out.append(
            {
                "group": b5_group_label(c0),
                "sigma_z_G_mm": round(c0.sigma_z_G * 1e3, 6),
                "speed_m_s": c0.speed,
                "wrist": c0.wrist,
                "rho_levels": list(rs[0].b5_pool_rho) or [r.cell.rho for r in rs],
                "cells": [r.cell.label for r in rs],
                "n": t.n,
                "mr_tolerance": t.mr_tolerance,
                "index": t.index,
                "sigma_px": t.sigma_px,
                "counts": [
                    {k: row[k] for k in ("sigma_px", "wrong", "miss", "WTR", "MR")}
                    for row in t.table()
                ],
            }
        )
    return out


def b5_cell_diagnostic(cells: Sequence[CellResult]) -> dict[str, Any] | None:
    """The ``B5_cell`` diagnostic of a variant (ADR-070 D3): per cell the per-cell
    ``sigma_iso``, WTR and MR, and their grid means. Never used by ``W*`` or the decision."""
    rs = [r for r in cells if B5_CELL in r.counts]
    if not rs:
        return None
    per_cell = {}
    for r in rs:
        c = r.counts[B5_CELL]
        per_cell[r.cell.label] = {
            "sigma_px": r.b5_cell_tuning.sigma_px if r.b5_cell_tuning else None,
            "n": c.n,
            "wrong": c.wrong,
            "miss": c.miss,
            "WTR": c.wrong / c.n if c.n else float("nan"),
            "MR": c.miss / c.n if c.n else float("nan"),
        }
    return {
        "note": B5_CELL_NOTE,
        "n_cells": len(rs),
        "WTR_R": _rate_block(rs, B5_CELL, "wrong", "n"),
        "MR_R": _rate_block(rs, B5_CELL, "miss", "n"),
        "cells": per_cell,
    }


def variant_summary(
    vp: VariantPlan,
    results: Mapping[ResultKey, CellResult],
    *,
    tau: float = TAU,
    config_kind: str = "prior",
    errors_status: str | None = None,
) -> dict[str, Any]:
    """Grid statistics of one variant (README section 9).

    The statistic is README's ``WTR_R`` (with the variant's levels) only for the variant's
    own grid under the prior error model or a measured error file (``errors_status``
    ``"measured"``); otherwise it is labelled a mean over the run's cells (smoke, sanity and
    synthetic-error runs). ``W*`` reads B3 and B5 only; ``B5_cell`` is a separate,
    labelled diagnostic block (ADR-070 D3).
    """
    cells = [results[k] for k in vp.keys() if k in results]
    readme = not vp.custom_cells and config_kind == "prior" and errors_status in (None, "measured")
    out: dict[str, Any] = {
        "config_hash": vp.config_hash,
        "n_cells": len(cells),
        "n_cells_planned": len(vp.cells),
        "cells_in_R": int(sum(r.cell.in_realistic_region for r in cells)),
        "custom_cells": vp.custom_cells,
        "statistic": (
            "WTR_R (README section 9, the variant's levels)"
            if readme
            else "mean over the run's cells (not a G0 statistic)"
        ),
    }
    if not cells:
        return out
    for name, attr_k, attr_n in (
        ("WTR_R", "wrong", "n"),
        ("MR_R", "miss", "n"),
        ("HS1_R", "hs_success", "n_handoff"),
    ):
        out[name] = {m: _rate_block(cells, m, attr_k, attr_n) for m in METHODS}
    wtr = {m: out["WTR_R"][m]["mean"] for m in METHODS}
    best = min(W_STAR_METHODS, key=lambda m: wtr[m])
    out["W_star"] = wtr[best]
    out["W_star_method"] = best
    out["W_star_prop"] = wtr[W_PROP_METHOD]
    out["W_star_side"] = "at or above tau" if wtr[best] >= tau else "below tau"
    # by approach-angle band
    by_band: dict[str, dict[str, float]] = {}
    for b, band in enumerate(vp.bands):
        row: dict[str, float] = {}
        for m in METHODS:
            p = []
            for r in cells:
                c = r.band_counts[m][b]
                p.append(c.wrong / c.n if c.n else float("nan"))
            row[m] = float(np.nanmean(p)) if np.isfinite(p).any() else float("nan")
        row["n"] = float(sum(r.band_counts["B3"][b].n for r in cells))
        ws = [row[m] for m in W_STAR_METHODS if math.isfinite(row[m])]
        row["W_star"] = min(ws) if ws else float("nan")
        by_band[band_label(band)] = row
    out["W_star_by_band"] = by_band
    # by handoff-distance bin (README section 9: "recorded as a factor")
    by_dist: dict[str, dict[str, float]] = {}
    for b, label in enumerate(distance_labels(cells[0].distance_bands)):
        row = {}
        for m in METHODS:
            p = []
            for r in cells:
                dc = r.distance_counts.get(m)
                c = dc[b] if dc is not None and b < len(dc) else None
                p.append(c.wrong / c.n if c is not None and c.n else float("nan"))
            row[m] = float(np.nanmean(p)) if np.isfinite(p).any() else float("nan")
        row["n"] = float(
            sum(r.distance_counts["B3"][b].n for r in cells if "B3" in r.distance_counts)
        )
        ws = [row[m] for m in W_STAR_METHODS if math.isfinite(row[m])]
        row["W_star"] = min(ws) if ws else float("nan")
        by_dist[label] = row
    out["WTR_by_handoff_distance"] = by_dist
    hd = [r.handoff_distance_mean() for r in cells]
    out["handoff_distance_mean_m"] = (
        float(np.nanmean(hd)) if np.isfinite(hd).any() else float("nan")
    )
    # error-term shares of tr S (mean of the per-cell shares)
    terms = sorted({k for r in cells for k in r.trace_sum})
    out["trace_shares"] = {
        k: float(np.mean([r.trace_shares().get(k, 0.0) for r in cells])) for k in terms
    }
    out["trace_means_px2"] = {
        k: float(np.mean([r.trace_means().get(k, 0.0) for r in cells])) for k in terms
    }
    out["b5_tuning"] = B5_TUNING_NOTE
    out["b5_sigma_px"] = {
        r.cell.label: (r.b5_tuning.sigma_px if r.b5_tuning else None) for r in cells
    }
    out["b5_pooled"] = b5_pool_records(cells)
    diag = b5_cell_diagnostic(cells)
    if diag is not None:
        out["diagnostic_B5_cell"] = diag
    return out


def run_summary(
    plan: RunPlan,
    results: Mapping[ResultKey, CellResult],
    *,
    meta: Mapping[str, Any] | None = None,
    tau: float = TAU,
    band: tuple[float, float] = BAND,
) -> dict[str, Any]:
    """Summary of a run: every variant, the robust flag and (if applicable) the decision.

    ``meta["config"]`` names the base configuration (``prior``, ``zero_noise`` or
    ``huge_axial``) and ``meta["errors"]`` the measured-error summary of ``--errors``
    (:meth:`sim.g0.measured.MeasuredErrors.summary`) or None; the decision table is
    evaluated only for ``prior`` without an error file or with one of status ``measured``.
    ``W*``, the robust flag and the decision read B3 and B5 only (never ``B5_cell``).
    """
    kind = str((meta or {}).get("config", "prior"))
    errors = (meta or {}).get("errors")
    status = _errors_status(errors)
    variants = {
        vp.name: variant_summary(vp, results, tau=tau, config_kind=kind, errors_status=status)
        for vp in plan.variants
    }
    summary: dict[str, Any] = {
        "label": run_label(kind, errors),
        "meta": dict(meta or {}),
        "tau": tau,
        "band": list(band),
        "b5_tuning": B5_TUNING_NOTE,
        "variants": variants,
    }
    base = variants.get("base")
    w_var = {n: v["W_star"] for n, v in variants.items() if n != "base" and "W_star" in v}
    if base is not None and "W_star" in base:
        # SPEC O4: a variant without W* makes the flag false (as in decision.decide).
        missing = missing_variants(w_var, ROBUSTNESS_VARIANTS)
        summary["robustness"] = {
            "W_star_by_variant": w_var,
            "robust": is_robust(base["W_star"], w_var, tau=tau) and not missing,
            "complete": not missing,
            "missing_variants": missing,
        }
    eligible, why = decision_eligibility(plan, kind, status)
    if eligible and base is not None and "W_star" in base:
        measured = status == "measured"
        dec = decide(
            DecisionInputs(
                w_star=base["W_star"],
                w_star_by_variant=w_var,
                w_star_prop=base.get("W_star_prop"),
                real=None,
                errors_measured_by_day8=measured,
                tau=tau,
                band=band,
            )
        )
        summary["decision"] = dec.as_dict()
        summary["decision"]["error_model"] = (
            f"measured: {_errors_source(errors or {})}" if measured else "prior (est.)"
        )
        if measured:
            summary["decision"]["notes"].append(
                "error model from the measured file (status 'measured'), so not provisional; "
                "the runner cannot check that the errors were measured by day 8 (README "
                "section 9); simulator-only decision: the memo applies decide() with the real "
                "checks"
            )
    else:
        summary["decision"] = {"status": f"not computed: {why}"}
    return _clean(summary)


def decision_eligibility(
    plan: RunPlan, config_kind: str = "prior", errors_status: str | None = None
) -> tuple[bool, str]:
    """The decision table applies only to a run whose base variant is README's 45-cell grid in
    R, under the prior error model or a measured error file of status ``measured`` (a
    synthetic error file is not a measurement)."""
    if config_kind != "prior":
        return False, f"{config_kind} is a sanity configuration, not the prior error model"
    if errors_status not in (None, "measured"):
        return False, f"the error file has status {errors_status!r}, not a measurement"
    base = next((vp for vp in plan.variants if vp.name == "base"), None)
    if base is None:
        return False, "the run has no base variant"
    if base.custom_cells or set(base.cells) != set(BASE_GRID):
        return False, "the base variant does not cover the 45-cell grid in R (README section 9)"
    return True, "base variant covers the 45-cell grid in R"


# ------------------------------------------------------------------------------- files


def _sorted(results: Mapping[ResultKey, CellResult]) -> list[CellResult]:
    return sorted(results.values(), key=lambda x: (x.variant, x.config_hash, x.cell.label))


def _b5_columns(r: CellResult, m: str) -> dict[str, Any]:
    """The B5 tuning columns of a ``cells.csv`` row: on the B5 row, the pooled ``sigma_iso``
    it used (ADR-070 D3) and the ``B5_cell`` diagnostic (per-cell ``sigma_iso``, counts,
    WTR, MR); empty on the other rows."""
    out: dict[str, Any] = dict.fromkeys(
        (
            "b5_sigma_px",
            "b5_tuning_n",
            "b5_pool_rho",
            "diag_B5_cell_sigma_px",
            "diag_B5_cell_n",
            "diag_B5_cell_wrong",
            "diag_B5_cell_miss",
            "diag_B5_cell_WTR",
            "diag_B5_cell_MR",
        ),
        "",
    )
    if m != "B5":
        return out
    if r.b5_tuning is not None:
        out["b5_sigma_px"] = r.b5_tuning.sigma_px
        out["b5_tuning_n"] = r.b5_tuning.n
        out["b5_pool_rho"] = ";".join(f"{x:g}" for x in r.b5_pool_rho)
    c = r.counts.get(B5_CELL)
    if c is not None:
        out["diag_B5_cell_sigma_px"] = r.b5_cell_tuning.sigma_px if r.b5_cell_tuning else ""
        out["diag_B5_cell_n"] = c.n
        out["diag_B5_cell_wrong"] = c.wrong
        out["diag_B5_cell_miss"] = c.miss
        out["diag_B5_cell_WTR"] = c.wrong / c.n if c.n else ""
        out["diag_B5_cell_MR"] = c.miss / c.n if c.n else ""
    return out


def cell_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """One CSV row per (variant, cell) result and method B3, B5, B5p (README section 9
    per-cell outputs); the B5 row also carries the ``B5_cell`` diagnostic in its
    ``diag_B5_cell_*`` columns (ADR-070 D3), which no other output adds to ``W*``."""
    rows = []
    for r in _sorted(results):
        for m in METHODS:
            if m not in r.counts:
                continue
            c = r.counts[m]
            rates = c.rates()
            rows.append(
                {
                    "config_hash": r.config_hash[:12],
                    "variants": r.variant,
                    "cell": r.cell.label,
                    "rho": r.cell.rho,
                    "sigma_z_G_mm": round(r.cell.sigma_z_G * 1e3, 6),
                    "speed_m_s": r.cell.speed,
                    "wrist": r.cell.wrist,
                    "in_R": int(r.cell.in_realistic_region),
                    "method": m,
                    "n": c.n,
                    "correct": c.correct,
                    "wrong": c.wrong,
                    "wrong_twin": c.wrong_twin,
                    "wrong_other": c.wrong_other,
                    "miss": c.miss,
                    "WTR": rates["WTR"],
                    "WTR_lo": rates["WTR_lo"],
                    "WTR_hi": rates["WTR_hi"],
                    "MR": rates["MR"],
                    "MR_lo": rates["MR_lo"],
                    "MR_hi": rates["MR_hi"],
                    "n_handoff": c.n_handoff,
                    "hs1_success": c.hs_success,
                    "HS1": rates["HS"],
                    "HS1_lo": rates["HS_lo"],
                    "HS1_hi": rates["HS_hi"],
                    "hs1_wrong": c.hs_wrong,
                    "hs1_late": c.hs_late,
                    "hs1_missed": c.hs_missed,
                    **_b5_columns(r, m),
                    "handoff_distance_mean_m": r.handoff_distance_mean(),
                    "handoff_distance_min_m": r.diag.get("handoff_distance_min", math.nan),
                    "handoff_distance_max_m": r.diag.get("handoff_distance_max", math.nan),
                }
            )
    return rows


def band_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """One CSV row per (variant, cell) result, method and approach-angle band."""
    rows = []
    for r in _sorted(results):
        for m in METHODS:
            for band, c in zip(r.bands, r.band_counts.get(m, []), strict=False):
                rows.append(
                    {
                        "config_hash": r.config_hash[:12],
                        "variant": r.variant,
                        "cell": r.cell.label,
                        "wrist": r.cell.wrist,
                        "method": m,
                        "band": band_label(band),
                        "n": c.n,
                        "wrong": c.wrong,
                        "miss": c.miss,
                        "WTR": c.wrong / c.n if c.n else "",
                    }
                )
    return rows


def distance_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """One CSV row per (variant, cell) result, method and handoff-distance bin (README
    section 9: "the handoff distance is recorded as a factor")."""
    rows = []
    for r in _sorted(results):
        labels = distance_labels(r.distance_bands)
        for m in METHODS:
            for label, c in zip(labels, r.distance_counts.get(m, []), strict=False):
                rows.append(
                    {
                        "config_hash": r.config_hash[:12],
                        "variant": r.variant,
                        "cell": r.cell.label,
                        "wrist": r.cell.wrist,
                        "method": m,
                        "handoff_distance": label,
                        "n": c.n,
                        "wrong": c.wrong,
                        "miss": c.miss,
                        "WTR": c.wrong / c.n if c.n else "",
                    }
                )
    return rows


def tuning_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """The pooled B5 tuning curves (README section 9: tuned on held-out simulated episodes;
    ADR-070 D3): one row per (variant, ``sigma_z^G``, speed, wrist) group and ``sigma_iso``
    with the counts summed over the group's rho levels; ``chosen`` marks the value B5 used."""
    by_variant: dict[tuple[str, str], list[CellResult]] = {}
    for r in _sorted(results):
        by_variant.setdefault((r.variant, r.config_hash), []).append(r)
    rows = []
    for (variant, h), cells in by_variant.items():
        for g in b5_pool_records(cells):
            for i, c in enumerate(g["counts"]):
                rows.append(
                    {
                        "config_hash": h[:12],
                        "variant": variant,
                        "group": g["group"],
                        "sigma_z_G_mm": g["sigma_z_G_mm"],
                        "speed_m_s": g["speed_m_s"],
                        "wrist": g["wrist"],
                        "rho_levels": ";".join(f"{x:g}" for x in g["rho_levels"]),
                        "n_cells": len(g["cells"]),
                        "n": g["n"],
                        **c,
                        "chosen": int(i == g["index"]),
                    }
                )
    return rows


def cell_tuning_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """The per-cell B5 tuning curves (one cell's counts), whose choice is the ``B5_cell``
    diagnostic (ADR-070 D3); one block per (configuration, cell), listing the variants that
    contain the cell. ``chosen_cell`` marks the per-cell choice, which B5 does not use."""
    seen: dict[tuple[str, str], tuple[CellResult, list[str]]] = {}
    for r in _sorted(results):
        if r.b5_cell_tuning is None:
            continue
        k = (r.config_hash, r.cell.label)
        if k in seen:
            seen[k][1].append(r.variant)
        else:
            seen[k] = (r, [r.variant])
    rows = []
    for (h, label), (r, names) in sorted(seen.items()):
        assert r.b5_cell_tuning is not None
        for t in r.b5_cell_tuning.table():
            chosen = t.pop("chosen")
            rows.append(
                {
                    "config_hash": h[:12],
                    "variants": ";".join(names),
                    "cell": label,
                    **t,
                    "chosen_cell": chosen,
                    "role": "diagnostic (B5_cell)",
                }
            )
    return rows


def trace_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """Error-term contributions to ``tr S`` per (variant, cell) (README section 9 outputs)."""
    rows = []
    for r in _sorted(results):
        shares = r.trace_shares()
        for k, v in r.trace_means().items():
            rows.append(
                {
                    "config_hash": r.config_hash[:12],
                    "variant": r.variant,
                    "cell": r.cell.label,
                    "term": k,
                    "mean_px2": v,
                    "share": shares[k],
                }
            )
    return rows


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        path.write_text("")
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        for row in rows:
            w.writerow(
                {
                    k: ("" if isinstance(v, float) and not math.isfinite(v) else v)
                    for k, v in row.items()
                }
            )


def write_reports(
    out_dir: Path | str,
    summary: Mapping[str, Any],
    results: Mapping[ResultKey, CellResult],
    plan: RunPlan | None = None,
    *,
    png: bool = False,
) -> list[Path]:
    """Write ``summary.json`` and the CSV tables (and PNG maps); returns the paths."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    p = out / "summary.json"
    p.write_text(json.dumps(_clean(dict(summary)), indent=2, allow_nan=False) + "\n")
    paths.append(p)
    for name, rows in (
        ("cells.csv", cell_rows(results)),
        ("bands.csv", band_rows(results)),
        ("handoff.csv", distance_rows(results)),
        ("b5_tuning.csv", tuning_rows(results)),
        ("b5_tuning_cell.csv", cell_tuning_rows(results)),
        ("trace_shares.csv", trace_rows(results)),
    ):
        p = out / name
        _write_csv(p, rows)
        paths.append(p)
    meta = summary.get("meta", {})
    errors = meta.get("errors")
    p = out / "README.txt"
    p.write_text(
        f"{summary.get('label', LABEL)}\n"
        f"region: {meta.get('region', '')}; configuration: {meta.get('config', 'prior')}"
        + (f"; errors: {_errors_source(errors)}" if errors else "")
        + "\n"
        "files: summary.json (grid statistics, decision status, manifest), cells.csv "
        "(per variant, cell and method; diag_B5_cell_* columns: diagnostic only), bands.csv "
        "(approach-angle bands), handoff.csv (handoff-distance bins), b5_tuning.csv (B5 "
        "tuning curves pooled over rho per variant, sigma_z^G, speed and wrist; ADR-070 D3), "
        "b5_tuning_cell.csv (per-cell tuning curves of the B5_cell diagnostic), "
        "trace_shares.csv (error-term shares of tr S), map_*.png (maps)\n"
        f"B5_cell: {B5_CELL_NOTE}\n"
    )
    paths.append(p)
    if png and plan is not None:
        paths += plot_maps(
            out,
            plan,
            results,
            subtitle=str(meta.get("region", "")),
            config_kind=str(meta.get("config", "prior")),
            errors=errors,
        )
    return paths


# --------------------------------------------------------------------------------- maps

#: Sequential single-hue ramp (blue, light -> dark) of the reference data-viz palette.
_SEQ_BLUE = (
    "#cce3fd",
    "#b6d5f8",
    "#9dc8f7",
    "#84b9f3",
    "#6aabf1",
    "#519ced",
    "#338ced",
    "#257de0",
    "#2370cd",
    "#1b64be",
    "#1757ac",
    "#0f4a96",
    "#0e3d7e",
)
_INK = "#191919"
_INK2 = "#666666"


def plot_maps(
    out_dir: Path | str,
    plan: RunPlan,
    results: Mapping[ResultKey, CellResult],
    *,
    tau: float = TAU,
    subtitle: str = "",
    config_kind: str = "prior",
    errors: Mapping[str, Any] | None = None,
) -> list[Path]:
    """Failure-region maps: WTR over (rho, sigma_z^G) per method and speed, one PNG per
    variant and wrist sensor (README section 9 deliverables). Cells with WTR >= tau are
    outlined; the colour scale is shared by the panels of a figure. Rows B3, B5 (pooled
    ``sigma_iso``) and B5p; the ``B5_cell`` diagnostic is not drawn."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Rectangle

    cmap = LinearSegmentedColormap.from_list("seq_blue", _SEQ_BLUE)
    source = _map_source(config_kind, errors)
    out = Path(out_dir)
    paths: list[Path] = []
    for vp in plan.variants:
        for wrist in sorted({c.wrist for c in vp.cells}):
            res = {
                c: results.get(k)
                for c, k in zip(vp.cells, vp.keys(), strict=True)
                if c.wrist == wrist
            }
            cells = list(res)
            if not any(res.values()):
                continue
            rhos = sorted({c.rho for c in cells})
            sigmas = sorted({c.sigma_z_G for c in cells})
            speeds = sorted({c.speed for c in cells})
            grids = {}
            for m in METHODS:
                for v in speeds:
                    g = np.full((len(sigmas), len(rhos)), np.nan)
                    for c, r in res.items():
                        if r is not None and c.speed == v and m in r.counts:
                            g[sigmas.index(c.sigma_z_G), rhos.index(c.rho)] = r.wtr(m)
                    grids[m, v] = g
            vmax = max(tau * 2.0, float(np.nanmax([np.nanmax(g) for g in grids.values()])))
            fig, axes = plt.subplots(
                len(METHODS),
                len(speeds),
                figsize=(max(5.5, 2.6 * len(speeds) + 1.4), 2.2 * len(METHODS) + 1.2),
                squeeze=False,
                constrained_layout=True,
            )
            im = None
            for i, m in enumerate(METHODS):
                for j, v in enumerate(speeds):
                    ax = axes[i, j]
                    g = grids[m, v]
                    im = ax.imshow(
                        100.0 * g,
                        origin="lower",
                        cmap=cmap,
                        vmin=0.0,
                        vmax=100.0 * vmax,
                        aspect="auto",
                    )
                    for (a, b), val in np.ndenumerate(g):
                        if np.isfinite(val) and val >= tau:
                            for ec, lw in (("#ffffff", 3.0), (_INK, 1.2)):  # halo + ink
                                ax.add_patch(
                                    Rectangle((b - 0.5, a - 0.5), 1, 1, fill=False, ec=ec, lw=lw)
                                )
                    if np.isfinite(g).any() and np.nanmax(g) > 0.0:
                        a, b = np.unravel_index(np.nanargmax(g), g.shape)
                        ax.annotate(
                            f"{100 * g[a, b]:.1f}",
                            (b, a),
                            ha="center",
                            va="center",
                            fontsize=7,
                            color="#ffffff" if g[a, b] > 0.6 * vmax else _INK,
                        )
                    elif np.isfinite(g).any():
                        ax.text(
                            0.5,
                            0.5,
                            "0 in every cell",
                            transform=ax.transAxes,
                            ha="center",
                            va="center",
                            fontsize=7,
                            color=_INK2,
                        )
                    ax.set_xticks(range(len(rhos)), [f"{x:g}" for x in rhos], fontsize=7)
                    ax.set_yticks(range(len(sigmas)), [f"{1e3 * s:g}" for s in sigmas], fontsize=7)
                    for side in ("top", "right"):
                        ax.spines[side].set_visible(False)
                    for side in ("left", "bottom"):
                        ax.spines[side].set_color("#c2c2c2")
                    ax.tick_params(colors=_INK2, length=2)
                    if i == 0:
                        ax.set_title(f"{v:g} m/s", fontsize=8, color=_INK2)
                    if j == 0:
                        ax.set_ylabel(f"{m}\n$\\sigma_z^G$ [mm]", fontsize=8, color=_INK)
                    if i == len(METHODS) - 1:
                        ax.set_xlabel("twin spacing $\\rho$", fontsize=8, color=_INK2)
            if im is not None:
                cb = fig.colorbar(im, ax=axes, shrink=0.8)
                cb.set_label("WTR per cell [%]", fontsize=8, color=_INK2)
                cb.ax.axhline(100.0 * tau, color=_INK, lw=1.0)
                cb.ax.tick_params(labelsize=7, colors=_INK2)
            fig.suptitle(
                f"{vp.name}, {wrist} wrist: WTR per cell\n"
                f"outlined: WTR $\\geq \\tau$ = {100 * tau:g} %; printed: largest per panel\n"
                f"{source}{'; ' + subtitle if subtitle else ''}",
                fontsize=8,
                color=_INK,
            )
            p = out / f"map_{vp.name}_{wrist}.png"
            fig.savefig(p, dpi=150, facecolor="#ffffff")
            plt.close(fig)
            paths.append(p)
    return paths


def _diag_value(key: str, value: Any) -> float:
    """A diagnostic from JSON, where non-finite values are null: an empty ``*_min`` is
    +inf, an empty ``*_max`` -inf, anything else NaN."""
    if value is not None:
        return float(value)
    if key.endswith("_min"):
        return math.inf
    return -math.inf if key.endswith("_max") else math.nan


def cell_result_from_dict(d: Mapping[str, Any]) -> CellResult:
    """Rebuild a :class:`CellResult` from :func:`cell_result_to_dict` output."""
    cell = Cell(**d["cell"])
    r = CellResult(d["config_hash"], cell, tuple(d["variants"]), tuple(map(tuple, d["bands"])))
    if d.get("distance_bands"):
        r.distance_bands = tuple(tuple(b) for b in d["distance_bands"])
    r.counts = {m: Counts(**c) for m, c in d["counts"].items()}
    r.band_counts = {m: [Counts(**c) for c in v] for m, v in d["band_counts"].items()}
    r.distance_counts = {
        m: [Counts(**c) for c in v] for m, v in d.get("distance_counts", {}).items()
    }
    for name in ("b5_tuning", "b5_cell_tuning"):
        if d.get(name):
            t = {k: (tuple(v) if isinstance(v, list) else v) for k, v in d[name].items()}
            setattr(r, name, B5Tuning(**t))
    r.b5_pool_rho = tuple(float(x) for x in d.get("b5_pool_rho", ()))
    r.trace_sum = dict(d["trace_sum"])
    r.trace_n = int(d["trace_n"])
    r.diag = {k: _diag_value(k, v) for k, v in d["diag"].items()}
    r.seconds = dict(d.get("seconds", {}))
    return r


def cell_result_to_dict(r: CellResult) -> dict[str, Any]:
    """JSON-ready dict of a :class:`CellResult` (for ``cells.json``)."""
    d = dataclasses.asdict(r)
    return _clean(d)
