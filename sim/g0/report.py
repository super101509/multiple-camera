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
  covers the 45-cell grid in R; it is then provisional (prior error model, no real data).

Every number these files hold comes from the simulator, under the prior error model (est.)
or a sanity configuration (labelled); nothing here is a measurement on the robot. For
custom cells (smoke runs) and sanity configurations the "WTR_R" and "W*" fields are means
over the run's cells, labelled as such, not G0 statistics.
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

from sim.g0.baselines import METHODS, B5Tuning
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
    VariantPlan,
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

ResultKey = tuple[str, tuple[int, int, int], str]


def run_label(config_kind: str = "prior") -> str:
    """Honesty label of a run's outputs."""
    if config_kind == "prior":
        return LABEL
    return (
        f"G0 simulator, {config_kind} sanity configuration (README section 9 sanity tests); "
        "not a G0 statistic and not a measurement on the robot"
    )


# ------------------------------------------------------------------------------ results


@dataclass
class CellResult:
    """Aggregated results of one (configuration, cell, wrist sensor); additive over chunks.

    Attributes:
        config_hash: generation hash of the configuration.
        cell: the cell, with its wrist sensor.
        variants: variants that contain this cell.
        bands: approach-angle bands (deg).
        distance_bands: handoff-distance bands (m); ``distance_counts`` has one more bin,
            the episodes without ``t_0``.
        counts: :class:`~sim.g0.scoring.Counts` per method.
        band_counts: per method, one :class:`Counts` per band.
        distance_counts: per method, one :class:`Counts` per handoff-distance bin.
        b5_tuning: the B5 tuning on held-out episodes.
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

    @property
    def key(self) -> ResultKey:
        return (self.config_hash, self.cell.generation_key(), self.cell.wrist)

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


def variant_summary(
    vp: VariantPlan,
    results: Mapping[ResultKey, CellResult],
    *,
    tau: float = TAU,
    config_kind: str = "prior",
) -> dict[str, Any]:
    """Grid statistics of one variant (README section 9).

    The statistic is README's ``WTR_R`` (with the variant's levels) only for the variant's
    own grid under the prior error model; otherwise it is labelled a mean over the run's
    cells (smoke and sanity runs).
    """
    cells = [results[k] for k in vp.keys() if k in results]
    readme = not vp.custom_cells and config_kind == "prior"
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
        block = {}
        for m in METHODS:
            p = [getattr(r.counts[m], attr_k) / max(getattr(r.counts[m], attr_n), 1) for r in cells]
            n = [max(getattr(r.counts[m], attr_n), 1) for r in cells]
            mean, lo, hi = grid_mean(p, n)
            block[m] = {"mean": mean, "mc_lo": lo, "mc_hi": hi}
        out[name] = block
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
    out["b5_sigma_px"] = {
        r.cell.label: (r.b5_tuning.sigma_px if r.b5_tuning else None) for r in cells
    }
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
    ``huge_axial``); the decision table is evaluated only for ``prior``.
    """
    kind = str((meta or {}).get("config", "prior"))
    variants = {
        vp.name: variant_summary(vp, results, tau=tau, config_kind=kind) for vp in plan.variants
    }
    summary: dict[str, Any] = {
        "label": run_label(kind),
        "meta": dict(meta or {}),
        "tau": tau,
        "band": list(band),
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
    eligible, why = decision_eligibility(plan, kind)
    if eligible and base is not None and "W_star" in base:
        dec = decide(
            DecisionInputs(
                w_star=base["W_star"],
                w_star_by_variant=w_var,
                w_star_prop=base.get("W_star_prop"),
                real=None,
                errors_measured_by_day8=False,
                tau=tau,
                band=band,
            )
        )
        summary["decision"] = dec.as_dict()
    else:
        summary["decision"] = {"status": f"not computed: {why}"}
    return _clean(summary)


def decision_eligibility(plan: RunPlan, config_kind: str = "prior") -> tuple[bool, str]:
    """The decision table applies only to a prior-error-model run whose base variant is
    README's 45-cell grid in R."""
    if config_kind != "prior":
        return False, f"{config_kind} is a sanity configuration, not the prior error model"
    base = next((vp for vp in plan.variants if vp.name == "base"), None)
    if base is None:
        return False, "the run has no base variant"
    if base.custom_cells or set(base.cells) != set(BASE_GRID):
        return False, "the base variant does not cover the 45-cell grid in R (README section 9)"
    return True, "base variant covers the 45-cell grid in R"


# ------------------------------------------------------------------------------- files


def cell_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """One CSV row per cell result and method (README section 9 per-cell outputs)."""
    rows = []
    for r in sorted(results.values(), key=lambda x: (x.config_hash, x.cell.label)):
        for m in METHODS:
            if m not in r.counts:
                continue
            c = r.counts[m]
            rates = c.rates()
            rows.append(
                {
                    "config_hash": r.config_hash[:12],
                    "variants": ";".join(r.variants),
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
                    "b5_sigma_px": r.b5_tuning.sigma_px if (m == "B5" and r.b5_tuning) else "",
                    "handoff_distance_mean_m": r.handoff_distance_mean(),
                    "handoff_distance_min_m": r.diag.get("handoff_distance_min", math.nan),
                    "handoff_distance_max_m": r.diag.get("handoff_distance_max", math.nan),
                }
            )
    return rows


def band_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """One CSV row per cell result, method and approach-angle band."""
    rows = []
    for r in sorted(results.values(), key=lambda x: (x.config_hash, x.cell.label)):
        for m in METHODS:
            for band, c in zip(r.bands, r.band_counts.get(m, []), strict=False):
                rows.append(
                    {
                        "config_hash": r.config_hash[:12],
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
    """One CSV row per cell result, method and handoff-distance bin (README section 9:
    "the handoff distance is recorded as a factor")."""
    rows = []
    for r in sorted(results.values(), key=lambda x: (x.config_hash, x.cell.label)):
        labels = distance_labels(r.distance_bands)
        for m in METHODS:
            for label, c in zip(labels, r.distance_counts.get(m, []), strict=False):
                rows.append(
                    {
                        "config_hash": r.config_hash[:12],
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
    """The B5 tuning curves (README section 9: tuned on held-out simulated episodes)."""
    rows = []
    for r in sorted(results.values(), key=lambda x: (x.config_hash, x.cell.label)):
        if r.b5_tuning is None:
            continue
        for t in r.b5_tuning.table():
            rows.append({"config_hash": r.config_hash[:12], "cell": r.cell.label, **t})
    return rows


def trace_rows(results: Mapping[ResultKey, CellResult]) -> list[dict[str, Any]]:
    """Error-term contributions to ``tr S`` per cell (README section 9 outputs)."""
    rows = []
    for r in sorted(results.values(), key=lambda x: (x.config_hash, x.cell.label)):
        shares = r.trace_shares()
        for k, v in r.trace_means().items():
            rows.append(
                {
                    "config_hash": r.config_hash[:12],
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
        ("trace_shares.csv", trace_rows(results)),
    ):
        p = out / name
        _write_csv(p, rows)
        paths.append(p)
    meta = summary.get("meta", {})
    p = out / "README.txt"
    p.write_text(
        f"{summary.get('label', LABEL)}\n"
        f"region: {meta.get('region', '')}; configuration: {meta.get('config', 'prior')}\n"
        "files: summary.json (grid statistics, decision status, manifest), cells.csv "
        "(per cell and method), bands.csv (approach-angle bands), handoff.csv "
        "(handoff-distance bins), b5_tuning.csv (B5 tuning curves), trace_shares.csv "
        "(error-term shares of tr S), map_*.png (maps)\n"
    )
    paths.append(p)
    if png and plan is not None:
        paths += plot_maps(
            out,
            plan,
            results,
            subtitle=str(meta.get("region", "")),
            config_kind=str(meta.get("config", "prior")),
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
) -> list[Path]:
    """Failure-region maps: WTR over (rho, sigma_z^G) per method and speed, one PNG per
    variant and wrist sensor (README section 9 deliverables). Cells with WTR >= tau are
    outlined; the colour scale is shared by the panels of a figure."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Rectangle

    cmap = LinearSegmentedColormap.from_list("seq_blue", _SEQ_BLUE)
    source = (
        "simulator, prior error model (est.)"
        if config_kind == "prior"
        else f"simulator, {config_kind} sanity configuration"
    )
    out = Path(out_dir)
    paths: list[Path] = []
    for vp in plan.variants:
        for wrist in sorted({c.wrist for c in vp.cells}):
            cells = [c for c in vp.cells if c.wrist == wrist]
            res = {c: results.get((vp.config_hash, c.generation_key(), wrist)) for c in cells}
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
    if d.get("b5_tuning"):
        t = {k: (tuple(v) if isinstance(v, list) else v) for k, v in d["b5_tuning"].items()}
        r.b5_tuning = B5Tuning(**t)
    r.trace_sum = dict(d["trace_sum"])
    r.trace_n = int(d["trace_n"])
    r.diag = {k: _diag_value(k, v) for k, v in d["diag"].items()}
    r.seconds = dict(d.get("seconds", {}))
    return r


def cell_result_to_dict(r: CellResult) -> dict[str, Any]:
    """JSON-ready dict of a :class:`CellResult` (for ``cells.json``)."""
    d = dataclasses.asdict(r)
    return _clean(d)
