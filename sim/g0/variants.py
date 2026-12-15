"""Robustness variants of the G0 grid: run planning, shared episodes and angle bands.

README section 9: "The decision is *robust* if every variant lands on the same side of
tau: errors x0.75 and x1.25; rho ranges 1.0-1.5 and 1.0-2.5; sigma range 15-35 mm;
approach angle uniform 0-90 deg; Gaussian vs Student-t (4 degrees of freedom) errors;
RGB-only wrist. W* is also reported by approach-angle band."

The variants themselves (levels, error scale, distribution, wrist) are defined in
:data:`sim.g0.config.VARIANTS`; this module turns a selection of variants into

* :class:`VariantPlan`: the variant's configuration hash and its cells (with the wrist
  sensor), over which ``WTR_R`` is the unweighted mean (README section 9 formula with the
  variant's levels), and its B5 tuning groups (:meth:`VariantPlan.b5_groups`);
* :class:`Unit`: a distinct (configuration, generation cell) pair with the wrist sensors to
  evaluate on it. Variants that share a configuration and cell share episodes: the RGB-only
  variant reuses the base episodes (paired, README section 9 "RGB-only as a separate map
  and robustness variant"), and the rho 1.0-1.5 and range variants reuse the base cells
  they contain (:func:`sim.g0.config.unique_generation_units` counts the same units).

**B5 tuning groups** (ADR-070 D3, "B5 tuning scope: pooled over rho"; README section 8 tunes
on val layouts, not per test layout): one ``sigma_iso`` per (variant, ``sigma_z^G`` level,
speed, wrist sensor), chosen on the B5 tuning counts summed over the rho levels of that
variant's cells in the run plan (its README grid, or the custom cells of a smoke run). A
deployed B5 knows the G distance (hence ``sigma_z^G``) and its commanded speed, but not the
local twin spacing. Because the rho 1.0-1.5 and 1.0-2.5 variants pool over other rho levels
than the base grid, a cell they share with it can get another ``sigma_iso``; results are
therefore kept per variant (:meth:`VariantPlan.keys`), while the episodes stay shared.

Approach-angle bands are 10 deg wide over the variant's angle range (40-80 deg: four
bands; 0-90 deg: nine), a reporting choice (README fixes no band width).

Handoff-distance bands (README section 9: "the handoff distance is recorded as a factor")
are 5 cm wide with edges at 0.15, 0.20, 0.25 and 0.30 m (open at both ends), plus one bin
for episodes without a GT handoff ``t_0`` (no handoff distance); also a reporting choice.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from typing import Literal

import numpy as np
from numpy.typing import ArrayLike, NDArray

from sim.g0.config import VARIANTS, Cell, SimConfig, Variant

I64 = NDArray[np.int64]
#: Result key ``(variant, config_hash, generation_key, wrist)``: one result per variant and
#: cell, since B5's ``sigma_iso`` is pooled per variant (ADR-070 D3).
VariantKey = tuple[str, str, tuple[int, int, int], str]
#: B5 tuning group ``(sigma_z^G key, speed key, wrist)`` within a variant (ADR-070 D3); the
#: integer keys are those of :meth:`sim.g0.config.Cell.generation_key`.
B5GroupKey = tuple[int, int, str]

#: Width of the approach-angle bands (deg); a reporting choice.
ANGLE_BAND_WIDTH_DEG = 10.0
#: Inner edges of the handoff-distance bands (m); a reporting choice around the measured
#: handoff distances (P5/50/95 = 0.17/0.19/0.24 m at rho = 3, zero noise; SPEC.md).
HANDOFF_EDGES_M: tuple[float, ...] = (0.15, 0.20, 0.25, 0.30)
#: Upper edge of the last handoff-distance band (m): beyond any wrist view (W5: at most
#: 0.32 m from the target) and the D405 depth range, so the last band is open in practice.
HANDOFF_MAX_M = 1.0
#: Label of the extra bin for episodes without ``t_0``.
NO_T0_LABEL = "no_t0"

Wrist = Literal["rgbd", "rgb"]


def angle_bands(
    angle_range_deg: tuple[float, float], width_deg: float = ANGLE_BAND_WIDTH_DEG
) -> tuple[tuple[float, float], ...]:
    """Consecutive bands of ``width_deg`` covering ``angle_range_deg`` (deg)."""
    lo, hi = angle_range_deg
    if not hi > lo or width_deg <= 0.0:
        raise ValueError("need hi > lo and a positive band width")
    n = max(1, math.ceil((hi - lo) / width_deg - 1e-9))
    edges = [lo + i * width_deg for i in range(n)] + [hi]
    return tuple((edges[i], min(edges[i + 1], hi)) for i in range(n))


def band_label(band: tuple[float, float]) -> str:
    return f"{band[0]:g}-{band[1]:g}deg"


def band_index(angle_rad: ArrayLike, bands: Sequence[tuple[float, float]]) -> I64:
    """Band of every angle (rad); the upper edge of the last band is included; -1 outside."""
    a = np.rad2deg(np.asarray(angle_rad, dtype=np.float64))
    out = np.full(a.shape, -1, dtype=np.int64)
    for i, (lo, hi) in enumerate(bands):
        last = i == len(bands) - 1
        sel = (a >= lo - 1e-9) & ((a <= hi + 1e-9) if last else (a < hi))
        out = np.where((out < 0) & sel, i, out)
    return out


def distance_bands(
    edges_m: Sequence[float] = HANDOFF_EDGES_M, max_m: float = HANDOFF_MAX_M
) -> tuple[tuple[float, float], ...]:
    """Handoff-distance bands ``[0, e_0), [e_0, e_1), ..., [e_last, max_m)`` (m)."""
    e = [0.0, *(float(x) for x in edges_m), float(max_m)]
    if any(b <= a for a, b in zip(e[:-1], e[1:], strict=True)):
        raise ValueError("handoff-distance edges must increase strictly inside (0, max_m)")
    return tuple((e[i], e[i + 1]) for i in range(len(e) - 1))


#: The handoff-distance bands of every run (README section 9 factor).
HANDOFF_BANDS: tuple[tuple[float, float], ...] = distance_bands()


def distance_label(band: tuple[float, float]) -> str:
    return f"{band[0]:g}-{band[1]:g}m"


def unique_cells(cells: Sequence[Cell]) -> tuple[Cell, ...]:
    """``cells`` in order without repeats of a (generation key, wrist) pair: a repeated
    custom cell (``--rho 3 3``) would otherwise count twice in ``WTR_R`` and in the pooled
    B5 tuning (ADR-070 D3)."""
    out: dict[tuple[tuple[int, int, int], str], Cell] = {}
    for c in cells:
        out.setdefault((c.generation_key(), c.wrist), c)
    return tuple(out.values())


def b5_group_label(cell: Cell) -> str:
    """Label of the B5 tuning group of ``cell`` (ADR-070 D3): its ``sigma_z^G`` level, speed
    and wrist sensor, without rho (e.g. ``sz25mm_v0.1_rgbd``)."""
    return f"sz{cell.sigma_z_G * 1e3:g}mm_v{cell.speed:g}_{cell.wrist}"


def distance_labels(bands: Sequence[tuple[float, float]] = HANDOFF_BANDS) -> tuple[str, ...]:
    """Labels of the bands followed by the ``no_t0`` bin (the layout of the counts)."""
    return (*(distance_label(b) for b in bands), NO_T0_LABEL)


def distance_index(distance_m: ArrayLike, bands: Sequence[tuple[float, float]]) -> I64:
    """Bin of every handoff distance (m): the band index, ``len(bands)`` for NaN (episode
    without ``t_0``), -1 outside every band."""
    d = np.asarray(distance_m, dtype=np.float64)
    out = np.full(d.shape, -1, dtype=np.int64)
    for i, (lo, hi) in enumerate(bands):
        out = np.where((out < 0) & (d >= lo) & (d < hi), i, out)
    return np.where(np.isnan(d), len(bands), out)


@dataclass(frozen=True)
class VariantPlan:
    """One robustness variant as run: configuration, hash and cells (with wrist)."""

    name: str
    config: SimConfig
    config_hash: str
    cells: tuple[Cell, ...]
    bands: tuple[tuple[float, float], ...]
    custom_cells: bool = False

    def keys(self) -> list[VariantKey]:
        """Result keys ``(variant, config_hash, generation_key, wrist)`` of the variant's
        cells, in the order of :attr:`cells` (per variant: ADR-070 D3)."""
        return [(self.name, self.config_hash, c.generation_key(), c.wrist) for c in self.cells]

    def b5_groups(self) -> dict[B5GroupKey, tuple[Cell, ...]]:
        """The variant's cells grouped for the B5 tuning pooled over rho (ADR-070 D3).

        One group per (``sigma_z^G`` level, speed, wrist sensor), holding every cell of the
        variant with those levels (all its rho levels in the run plan), sorted by rho; the
        groups are sorted by key, so the grouping is deterministic.
        """
        groups: dict[B5GroupKey, list[Cell]] = {}
        for c in unique_cells(self.cells):
            _, s, v = c.generation_key()
            groups.setdefault((s, v, c.wrist), []).append(c)
        return {k: tuple(sorted(g, key=lambda c: c.rho)) for k, g in sorted(groups.items())}


@dataclass(frozen=True)
class Unit:
    """A distinct (configuration, generation cell) pair and the wrist sensors to evaluate."""

    config: SimConfig
    config_hash: str
    cell: Cell
    wrists: tuple[str, ...]
    variants: tuple[str, ...]
    bands: tuple[tuple[float, float], ...]

    @property
    def key(self) -> tuple[str, tuple[int, int, int]]:
        return (self.config_hash, self.cell.generation_key())

    def cell_for(self, wrist: str) -> Cell:
        return replace(self.cell, wrist=wrist)  # type: ignore[arg-type]


@dataclass(frozen=True)
class RunPlan:
    """Variants and the distinct generation units they need."""

    variants: tuple[VariantPlan, ...]
    units: tuple[Unit, ...]
    base_config: SimConfig = field(default_factory=SimConfig)

    @property
    def n_cells(self) -> int:
        return sum(len(u.wrists) for u in self.units)


def resolve_variants(names: Sequence[str]) -> tuple[Variant, ...]:
    """Variants by name; ``"all"`` = every README section 9 variant including the base."""
    if not names:
        names = ["base"]
    if "all" in names:
        return tuple(VARIANTS.values())
    unknown = [n for n in names if n not in VARIANTS]
    if unknown:
        raise ValueError(f"unknown variants {unknown}; choose from {sorted(VARIANTS)} or 'all'")
    return tuple(VARIANTS[n] for n in dict.fromkeys(names))


def plan_runs(
    variants: Sequence[Variant],
    base: SimConfig | None = None,
    *,
    cells: Sequence[Cell] | None = None,
    wrist: Wrist | None = None,
) -> RunPlan:
    """Plan the runs of ``variants`` derived from ``base``.

    Args:
        variants: the variants to run (:data:`sim.g0.config.VARIANTS`).
        base: base configuration (default :class:`~sim.g0.config.SimConfig`).
        cells: optional custom cells that replace every variant's grid (smoke runs); their
            ``WTR_R`` is then a mean over these cells, not README's ``WTR_R``.
        wrist: optional wrist sensor that replaces every cell's sensor.
    """
    base = SimConfig() if base is None else base
    vplans: list[VariantPlan] = []
    units: dict[tuple[str, tuple[int, int, int]], dict[str, object]] = {}
    for var in variants:
        cfg = var.apply(base)
        h = cfg.generation_hash()
        vcells = tuple(var.cells()) if cells is None else tuple(cells)
        if cells is not None and var.wrist == "rgb":
            vcells = tuple(replace(c, wrist="rgb") for c in vcells)
        if wrist is not None:
            vcells = tuple(replace(c, wrist=wrist) for c in vcells)
        vcells = unique_cells(vcells)
        bands = angle_bands(cfg.world.approach_angle_deg)
        vplans.append(VariantPlan(var.name, cfg, h, vcells, bands, custom_cells=cells is not None))
        for c in vcells:
            u = units.setdefault(
                (h, c.generation_key()),
                {"cfg": cfg, "cell": replace(c, wrist="rgbd"), "wrists": [], "variants": []},
            )
            if c.wrist not in u["wrists"]:  # type: ignore[operator]
                u["wrists"].append(c.wrist)  # type: ignore[union-attr]
            if var.name not in u["variants"]:  # type: ignore[operator]
                u["variants"].append(var.name)  # type: ignore[union-attr]
    out_units = []
    for (h, _), u in units.items():
        cfg_u: SimConfig = u["cfg"]  # type: ignore[assignment]
        out_units.append(
            Unit(
                config=cfg_u,
                config_hash=h,
                cell=u["cell"],  # type: ignore[arg-type]
                wrists=tuple(sorted(u["wrists"])),  # type: ignore[arg-type]
                variants=tuple(u["variants"]),  # type: ignore[arg-type]
                bands=angle_bands(cfg_u.world.approach_angle_deg),
            )
        )
    return RunPlan(tuple(vplans), tuple(out_units), base)


def parse_cell(token: str, wrist: Wrist = "rgbd") -> Cell:
    """A cell from ``"rho:sigma_mm:speed"`` (e.g. ``"3.0:25:0.10"``), optional ``":rgb"``."""
    parts = token.split(":")
    if len(parts) not in (3, 4):
        raise ValueError(f"cell {token!r}: expected rho:sigma_mm:speed[:rgbd|rgb]")
    w = parts[3] if len(parts) == 4 else wrist
    return Cell(float(parts[0]), float(parts[1]) * 1e-3, float(parts[2]), w)  # type: ignore[arg-type]
