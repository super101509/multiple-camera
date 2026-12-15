"""G0 grid runner: ``python -m sim.g0.run`` (README section 9, WP0.3).

Runs the baselines B3, B5 and B5p (:mod:`sim.g0.baselines`) on simulated episodes
(:mod:`sim.g0.episode`) for the cells of the selected robustness variants
(:mod:`sim.g0.variants`), scores them (:mod:`sim.g0.scoring`) and writes the outputs of
README section 9 (:mod:`sim.g0.report`).

Execution, per distinct (configuration, cell) unit:

1. *Tune*: ``--tune-n`` held-out episodes (purpose ``tune``, own random streams) give the
   B5 counts for every ``sigma_iso`` of the grid, per wrist sensor.
2. *Pool* (ADR-070 D3): per variant, the counts of the cells that share a ``sigma_z^G``
   level, speed and wrist sensor are summed over the variant's rho levels in the run, and
   the ADR-070 D4 criterion on the pooled counts gives that group's ``sigma_iso`` (for the
   base grid 5 x ``--tune-n`` = 10,000 episodes per group). The per-cell choice from the
   cell's own counts is kept as the diagnostic ``B5_cell``. Both are fixed before any
   evaluation episode is scored (README section 9: "tuned on held-out simulated episodes").
3. *Evaluate*: ``--n`` episodes (purpose ``eval``; README: 20,000 per cell) are generated
   once and replayed through B3 (wrist-independent), B5p and B5 per wrist sensor; B5 runs
   at the pooled ``sigma_iso`` of every variant that contains the cell (the rho 1.0-1.5 and
   1.0-2.5 variants pool over other rho levels than the base grid, so a shared cell can
   need two values) and at the ``B5_cell`` value. Results are per (variant, cell, wrist);
   ``B5_cell`` never enters ``W*`` or the decision (:mod:`sim.g0.report`).

Chunks of ``SeedConfig.chunk_size`` episodes are independent tasks with their own
``SeedSequence`` (:func:`sim.g0.config.chunk_seed`), farmed out to ``--workers`` processes;
results are merged in task order and the pooling only sums integer counts, so the output
does not depend on the worker count. ``--seed`` replaces the base entropy (and so the
configuration hash).

**Error model.** The default base configuration is the prior error model (est.).
``--errors PATH`` loads a ``measured_errors.json`` through :mod:`sim.g0.measured`
(README section 9, days 13-14; ADR-070 D12) and puts it on the prior configuration; the
variants apply on top as usual. The file's sha256 enters the configuration hash (so every
random stream) and, with its status (``measured`` or ``synthetic``), the run metadata.
``--errors`` cannot be combined with ``--config zero_noise`` or ``huge_axial``. A plan with
a cell whose ``sigma_z^G`` is not above the G depth floor ``a`` (a measured floor can exceed
a planned level) is refused before any process starts (:func:`unreachable_cells`).

**Pre-registration guard** (README section 9 discipline): every cell that
:func:`sim.g0.config.check_prereg` refuses (``rho < 3`` with realistic noise, measured
errors included; this includes the whole region R) is refused before any process starts,
unless ``--confirm-prereg`` is given *and* ``git tag -l prereg/g0`` lists the tag as an
annotated tag (read-only git); generation then re-checks it with ``git cat-file -t``.
Allowed without the tag: ``rho >= 3`` cells, ``--config zero_noise`` and
``--config huge_axial`` (the README's two sanity tests).

``--bench`` measures the per-episode cost of every stage outside R (``rho = 3`` with the
prior noise, ``rho = 1`` with zero noise) and projects the full grid with all variants;
``--code-hash`` prints the analysis-code fingerprint for the ``prereg/g0`` tag message
(ADR-070 D11: the simulator's import closure inside the repository and the data files it
reads, :data:`CODE_GLOBS`).
"""

from __future__ import annotations

import argparse
import dataclasses
import datetime as _dt
import hashlib
import json
import multiprocessing
import os
import platform
import subprocess
import sys
import time
from collections import Counter
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np
import scipy
import yaml
from numpy.typing import NDArray

from dpt.prior.projection import trace_contributions
from sim.g0.baselines import (
    B5_CELL,
    METHODS,
    AssocParams,
    B3Config,
    B5Config,
    B5pConfig,
    B5Tuning,
    BaselineConfig,
    b5_tuning_counts,
    pool_tuning_counts,
    run_b3,
    run_b5,
    run_b5_sigmas,
    run_b5p,
    tune_b5_from_counts,
    tune_b5_pooled,
)
from sim.g0.config import (
    PREREG_TAG,
    REPO_ROOT,
    SPEED_LEVELS,
    VARIANTS,
    Cell,
    PreregistrationError,
    SimConfig,
    check_prereg,
    chunk_sizes,
    grid_cells,
    prereg_tag_exists,
)
from sim.g0.measured import MeasuredErrors, load_measured
from sim.g0.report import CellResult, ResultKey, cell_result_to_dict, run_summary, write_reports
from sim.g0.scoring import TARGET, Counts, count, score_batch
from sim.g0.variants import (
    HANDOFF_BANDS,
    RunPlan,
    Unit,
    band_index,
    distance_index,
    parse_cell,
    plan_runs,
    resolve_variants,
)

I64 = NDArray[np.int64]

#: Default output root (git-ignored, README section 12: outputs never live in git).
DEFAULT_OUT_ROOT = REPO_ROOT / "sim" / "g0" / "out"
#: Baseline parameters frozen with the simulator spec (est. choices, see SPEC.md).
DEFAULT_BASELINES_CONF = Path(__file__).resolve().parent / "conf" / "baselines.yaml"
#: Python modules of the analysis-code fingerprint (README section 8: the ``prereg/g0`` tag
#: records an analysis-script hash; ADR-070 D11): the simulator's import closure inside the
#: repository. ``dpt/platform/calib``, ``capture``, ``recorder`` and ``dpt/cli`` are outside
#: it, so bring-up fixes there leave the frozen hash unchanged. ``tests/sim/test_run.py``
#: checks that every in-repository module a run loads matches one of these globs.
CODE_MODULE_GLOBS: tuple[str, ...] = (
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
#: Data files the simulator reads (ADR-070 D11): the pinned SO-101 URDF, the nominal D405
#: mount, the README that holds the URDF's sha256 pin, and the baseline parameters.
#: ``sim/g0/SPEC.md`` is frozen by its own sha256 in the pre-registration, not here.
CODE_DATA_GLOBS: tuple[str, ...] = (
    "hardware/so101/so101_new_calib.urdf",
    "hardware/so101/mount_d405.yaml",
    "hardware/so101/README.md",
    "sim/g0/conf/*.yaml",
)
#: Every file whose path and bytes make up the analysis-code fingerprint (ADR-070 D11).
CODE_GLOBS: tuple[str, ...] = CODE_MODULE_GLOBS + CODE_DATA_GLOBS

ConfigKind = Literal["prior", "zero_noise", "huge_axial"]


# --------------------------------------------------------------------------- utilities


def prereg_tag_listed(repo: Path = REPO_ROOT) -> bool:
    """True if ``git tag -l prereg/g0`` lists the tag and it is annotated (README section 8:
    "Tags are dated, annotated git tags"; :func:`sim.g0.config.prereg_tag_exists`, which
    generation re-checks). Read-only git."""
    try:
        res = subprocess.run(
            ["git", "-C", str(repo), "tag", "-l", PREREG_TAG],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    listed = res.returncode == 0 and PREREG_TAG in res.stdout.split()
    return listed and prereg_tag_exists(repo)


def _git(args: Sequence[str]) -> str | None:
    """Output of a read-only git command, or None."""
    try:
        res = subprocess.run(
            ["git", "-C", str(REPO_ROOT), *args],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    return res.stdout.strip() if res.returncode == 0 else None


def code_files(root: Path = REPO_ROOT, globs: Sequence[str] = CODE_GLOBS) -> list[Path]:
    """The files the analysis-code fingerprint covers, sorted (``__pycache__`` left out)."""
    return sorted(
        {p for g in globs for p in root.glob(g) if p.is_file() and "__pycache__" not in p.parts}
    )


def code_fingerprint(root: Path = REPO_ROOT, globs: Sequence[str] = CODE_GLOBS) -> str:
    """sha256 over the repository-relative paths and bytes of :func:`code_files` (ADR-070
    D11; ``python -m sim.g0.run --code-hash``)."""
    h = hashlib.sha256()
    for p in code_files(root, globs):
        h.update(p.relative_to(root).as_posix().encode())
        h.update(b"\0")
        h.update(p.read_bytes())
        h.update(b"\0")
    return h.hexdigest()


def _display_path(path: str | Path) -> str:
    """``path`` relative to the repository, else its file name (no local directory names
    in the run metadata)."""
    p = Path(path).resolve()
    try:
        return p.relative_to(REPO_ROOT).as_posix()
    except ValueError:
        return p.name


def _argv_for_meta(argv: Sequence[str]) -> list[str]:
    """The command line with the values of the path options shortened by
    :func:`_display_path`."""
    out = list(argv)
    for i, a in enumerate(out):
        for opt in ("--errors", "--out", "--baselines-conf"):
            if a == opt and i + 1 < len(out):
                out[i + 1] = _display_path(out[i + 1])
            elif a.startswith(opt + "="):
                out[i] = f"{opt}={_display_path(a.split('=', 1)[1])}"
    return out


def load_baseline_config(path: Path | str | None = DEFAULT_BASELINES_CONF) -> BaselineConfig:
    """:class:`BaselineConfig` from a YAML file with sections ``b3``, ``b5``, ``b5p`` and
    ``assoc`` (shared by B5 and B5p); unknown keys are an error. ``None``: code defaults."""
    if path is None:
        return BaselineConfig()
    data = yaml.safe_load(Path(path).read_text()) or {}
    unknown = set(data) - {"b3", "b5", "b5p", "assoc"}
    if unknown:
        raise ValueError(f"{path}: unknown sections {sorted(unknown)}")

    def build(cls: type, d: Mapping[str, Any] | None, **extra: Any) -> Any:
        d = dict(d or {})
        names = {f.name for f in dataclasses.fields(cls)}
        bad = set(d) - names
        if bad:
            raise ValueError(f"{path}: unknown {cls.__name__} keys {sorted(bad)}")
        for k, v in d.items():
            if isinstance(v, list):
                d[k] = tuple(float(x) for x in v)
        return cls(**d, **extra)

    assoc = build(AssocParams, data.get("assoc"))
    return BaselineConfig(
        b3=build(B3Config, data.get("b3")),
        b5=build(B5Config, data.get("b5"), assoc=assoc),
        b5p=build(B5pConfig, data.get("b5p"), assoc=assoc),
    )


def base_config(
    kind: ConfigKind = "prior", *, seed: int | None = None, huge_sigma: float = 0.2
) -> SimConfig:
    """The base :class:`SimConfig` of a run (variants are applied on top)."""
    if kind == "prior":
        cfg = SimConfig()
    elif kind == "zero_noise":
        cfg = SimConfig.zero_noise()
    elif kind == "huge_axial":
        cfg = SimConfig.huge_axial(huge_sigma)
    else:
        raise ValueError(f"unknown config kind {kind!r}")
    if seed is not None:
        cfg = dataclasses.replace(cfg, seeds=dataclasses.replace(cfg.seeds, base=int(seed)))
    return cfg


def run_base_config(
    kind: ConfigKind = "prior",
    *,
    seed: int | None = None,
    huge_sigma: float = 0.2,
    errors: Path | str | None = None,
) -> tuple[SimConfig, MeasuredErrors | None]:
    """The base configuration of a run and its measured errors (ADR-070 D12).

    Without ``errors`` this is :func:`base_config` (the prior error model for ``"prior"``).
    With ``errors`` (a ``measured_errors.json``) the file is read by
    :func:`sim.g0.measured.load_measured` and put on :func:`base_config` with
    :meth:`~sim.g0.measured.MeasuredErrors.sim_config`; that raises :class:`ValueError`
    for the sanity configurations ``zero_noise`` and ``huge_axial``, and
    :class:`~sim.g0.measured.MeasuredFileError` (a :class:`ValueError`) for a malformed
    file.
    """
    base = base_config(kind, seed=seed, huge_sigma=huge_sigma)
    if errors is None:
        return base, None
    measured = load_measured(errors)
    return measured.sim_config(base), measured


# ------------------------------------------------------------------- G placement


def unreachable_cells(plan: RunPlan) -> list[str]:
    """Cells of ``plan`` whose ``sigma_z^G`` their configuration's G depth model cannot reach.

    README section 9 places G on the target's optical axis at the distance where
    ``sigma_z(D) = a + b D^2`` equals the cell's ``sigma_z^G``
    (:meth:`sim.g0.config.Cell.g_distance`), which needs ``sigma_z^G > a``. A measured depth
    floor ``a`` (``--errors``, ADR-070 D12) can lie above a planned level, for example the
    15 mm level of the sigma_z^G 15-35 mm variant. Such a plan is refused before any process
    starts (:func:`run_plan`, :func:`main`) instead of failing in a worker after other chunks
    have run. Pure: computes ``D`` only, simulates nothing. Returns ``"<cell>: <reason>"``.
    """
    out = []
    for u in plan.units:
        try:
            u.cell.g_distance(u.config.errors)
        except ValueError as exc:
            out.append(f"{u.cell.label.rsplit('_', 1)[0]}: {exc}")
    return out


def _unreachable_message(bad: Sequence[str], n_units: int) -> str:
    more = f" and {len(bad) - 4} more" if len(bad) > 4 else ""
    return (
        f"the G depth model cannot reach sigma_z^G in {len(bad)} of {n_units} cells "
        f"({'; '.join(bad[:4])}{more}). README section 9 places G where sigma_z(D) = a + b D^2 "
        "equals the cell's sigma_z^G, which needs sigma_z^G above the depth floor a."
    )


# ------------------------------------------------------------------- pre-registration


def blocked_units(plan: RunPlan) -> list[Unit]:
    """Units that :func:`sim.g0.config.check_prereg` refuses without the tag."""
    out = []
    for u in plan.units:
        try:
            check_prereg(u.cell, u.config, unlock=False)
        except PreregistrationError:
            out.append(u)
    return out


def check_run_allowed(
    plan: RunPlan, confirm: bool, *, tag_listed: Callable[[], bool] = prereg_tag_listed
) -> bool:
    """README section 9 guard; returns the ``unlock`` flag for generation.

    Raises :class:`~sim.g0.config.PreregistrationError` if any cell needs the
    pre-registration and either ``confirm`` is False or the tag does not exist.
    """
    blocked = blocked_units(plan)
    if not blocked:
        return False
    n_r = sum(u.cell.in_realistic_region for u in blocked)
    names = ", ".join(u.cell.label.rsplit("_", 1)[0] for u in blocked[:4])
    more = f" and {len(blocked) - 4} more" if len(blocked) > 4 else ""
    msg = (
        f"{len(blocked)} of {len(plan.units)} cells ({n_r} inside the realistic region R) "
        f"have rho < 3 with realistic noise: {names}{more}. README section 9: the G0 grid "
        f"is simulated only after the '{PREREG_TAG}' tag exists."
    )
    if not confirm:
        raise PreregistrationError(msg + " Refused (no --confirm-prereg).")
    if not tag_listed():
        raise PreregistrationError(msg + f" Refused: 'git tag -l {PREREG_TAG}' lists no tag.")
    return True


# -------------------------------------------------------------------------------- tasks


@dataclass(frozen=True)
class Task:
    """One chunk of one unit: generate it, then tune (B5 counts) or evaluate (all methods).

    ``b5_sigmas_px`` (evaluation only): per wrist sensor, the distinct ``sigma_iso`` values
    B5 runs at (pooled values of the variants containing the cell and the per-cell
    ``B5_cell`` value; ADR-070 D3), sorted.
    """

    kind: Literal["tune", "eval"]
    unit: int
    config: SimConfig
    cell: Cell
    wrists: tuple[str, ...]
    chunk: int
    n_total: int
    bands: tuple[tuple[float, float], ...]
    baselines: BaselineConfig
    b5_sigmas_px: tuple[tuple[str, tuple[float, ...]], ...] = ()
    unlock: bool = False


def handoff_rows(batch: Any) -> np.ndarray:
    """Frame row of the GT handoff ``t_0`` of every episode (frame 0 if it has none)."""
    t0 = batch.events.t0_frame
    return batch.frame_start + np.where(t0 >= 0, t0, 0)


def trace_sums(batch: Any) -> dict[str, float]:
    """Summed contribution of each error term to ``tr S`` (pixel block) of the target entry
    at the handoff frame (README section 9 outputs)."""
    proj, _ = batch.projection(handoff_rows(batch), with_depth=False)
    return {k: float(v[:, TARGET].sum()) for k, v in trace_contributions(proj).items()}


def batch_diag(batch: Any) -> dict[str, float]:
    """Additive diagnostics of a batch (``*_min`` / ``*_max`` entries merge by min / max).

    ``handoff_distance_sum`` over the episodes with ``t_0`` (``with_t0``) gives the mean
    handoff distance (README section 9: "the handoff distance is recorded as a factor").
    """
    ev = batch.events
    hd = ev.handoff_distance[np.isfinite(ev.handoff_distance)]
    return {
        "episodes": float(batch.n_episodes),
        "frames": float(batch.n_frames_total),
        "rejected": float(batch.n_rejected),
        "with_t0": float((ev.t0_frame >= 0).sum()),
        "cone_fallback": float((batch.approach.source > 0).sum()),
        "detections": float(batch.detections.valid.sum()),
        "min_clearance_min": float(ev.min_clearance.min()),
        "handoff_distance_sum": float(hd.sum()),
        "handoff_distance_min": float(hd.min()) if hd.size else float("inf"),
        "handoff_distance_max": float(hd.max()) if hd.size else float("-inf"),
    }


MethodCounts = tuple[Counts, list[Counts], list[Counts]]


def run_task(task: Task) -> dict[str, Any]:
    """Worker entry point (module level, so it pickles under the spawn start method).

    Tuning returns per wrist the B5 counts ``(wrong, miss, n)`` over the grid; evaluation
    returns per wrist ``{"B3": c, "B5p": c, "B5": [c per b5_sigmas_px value]}`` with
    ``c = (counts, per-band counts, per-distance-bin counts)``.
    """
    from sim.g0.episode import generate_chunk

    sec: dict[str, float] = {}
    t = time.perf_counter()
    batch = generate_chunk(
        task.cell, task.config, task.kind, task.chunk, task.n_total, unlock_prereg=task.unlock
    )
    sec["generate"] = time.perf_counter() - t
    cfg = task.baselines
    if task.kind == "tune":
        out: dict[str, Any] = {}
        t = time.perf_counter()
        for w in task.wrists:
            wrong, miss, n = b5_tuning_counts(batch, cfg.b5, with_depth=w == "rgbd")
            out[w] = (wrong.tolist(), miss.tolist(), int(n))
        sec["tune_b5"] = time.perf_counter() - t
        return {"tune": out, "seconds": sec, "episodes": batch.n_episodes}

    sigmas = dict(task.b5_sigmas_px)
    bidx = band_index(batch.events.approach_angle, task.bands)
    nb = len(task.bands)
    didx = distance_index(batch.events.handoff_distance, HANDOFF_BANDS)
    nd = len(HANDOFF_BANDS) + 1  # the bands and the bin without t_0

    def counts_of(col: np.ndarray) -> MethodCounts:
        sc = score_batch(batch, col)
        return (
            count(sc),
            [count(sc, bidx == b) for b in range(nb)],
            [count(sc, didx == b) for b in range(nd)],
        )

    t = time.perf_counter()
    b3 = counts_of(run_b3(batch, cfg.b3))
    sec["B3"] = time.perf_counter() - t
    per_wrist: dict[str, Any] = {}
    for w in task.wrists:
        wd = w == "rgbd"
        t = time.perf_counter()
        b5 = [counts_of(col) for col in run_b5_sigmas(batch, sigmas[w], cfg.b5, with_depth=wd)]
        t1 = time.perf_counter()
        b5p = counts_of(run_b5p(batch, cfg.b5p, with_depth=wd))
        t2 = time.perf_counter()
        sec["B5"] = sec.get("B5", 0.0) + t1 - t
        sec["B5p"] = sec.get("B5p", 0.0) + t2 - t1
        per_wrist[w] = {"B3": b3, "B5": b5, "B5p": b5p}
    t = time.perf_counter()
    tr = trace_sums(batch)
    sec["trace"] = time.perf_counter() - t
    return {
        "eval": per_wrist,
        "trace": tr,
        "trace_n": batch.n_episodes,
        "diag": batch_diag(batch),
        "seconds": sec,
        "episodes": batch.n_episodes,
    }


def _execute(
    tasks: Sequence[Task], workers: int, log: Callable[[str], None] | None, label: str
) -> list[dict[str, Any]]:
    """Run the tasks; results in task order (independent of completion order)."""
    out: list[dict[str, Any] | None] = [None] * len(tasks)
    if not tasks:
        return []
    t_start = time.perf_counter()
    step = max(1, len(tasks) // 20)

    def note(done: int) -> None:
        if log is not None and (done % step == 0 or done == len(tasks)):
            el = time.perf_counter() - t_start
            eta = el / done * (len(tasks) - done)
            log(f"{label}: {done}/{len(tasks)} tasks, {el:.0f} s elapsed, ~{eta:.0f} s left")

    if workers <= 1:
        for i, task in enumerate(tasks):
            out[i] = run_task(task)
            note(i + 1)
        return out  # type: ignore[return-value]
    for var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ.setdefault(var, "1")  # one BLAS thread per worker process
    ctx = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=workers, mp_context=ctx) as ex:
        futs = {ex.submit(run_task, task): i for i, task in enumerate(tasks)}
        try:
            for done, fut in enumerate(as_completed(futs), start=1):
                out[futs[fut]] = fut.result()
                note(done)
        except BaseException:
            for fut in futs:  # do not wait for the queued chunks after a failure
                fut.cancel()
            raise
    return out  # type: ignore[return-value]


# ------------------------------------------------------------------------ B5 tuning


#: B5 tuning counts ``(wrong, miss, n)`` per ``(unit index, wrist)``.
TuningCounts = Mapping[tuple[int, str], tuple[I64, I64, int]]


def tuning_counts(
    tasks: Sequence[Task], outputs: Sequence[Mapping[str, Any]]
) -> dict[tuple[int, str], tuple[I64, I64, int]]:
    """B5 tuning counts per ``(unit, wrist)``, summed over the unit's tuning chunks."""
    parts: dict[tuple[int, str], list[tuple[Any, Any, int]]] = {}
    for task, res in zip(tasks, outputs, strict=True):
        for w, (wrong, miss, n) in res["tune"].items():
            parts.setdefault((task.unit, w), []).append((wrong, miss, n))
    return {k: pool_tuning_counts(v) for k, v in sorted(parts.items())}


@dataclass(frozen=True)
class B5Tunings:
    """The B5 tunings of a run (ADR-070 D3, D4).

    Attributes:
        cell: per ``(unit, wrist)``, the tuning on the cell's own counts (the ``B5_cell``
            diagnostic).
        pooled: per ``(variant, unit, wrist)``, the tuning on the counts of the cell's
            (variant, ``sigma_z^G``, speed, wrist) group summed over its rho levels, and
            those rho levels; B5 is evaluated with it.
    """

    cell: dict[tuple[int, str], B5Tuning]
    pooled: dict[tuple[str, int, str], tuple[B5Tuning, tuple[float, ...]]]

    def sigmas(self, unit: int, wrist: str) -> tuple[float, ...]:
        """Distinct ``sigma_iso`` values B5 runs at on ``(unit, wrist)``, sorted: the pooled
        value of every variant containing the cell and the per-cell value."""
        vals = {t.sigma_px for (_, u, w), (t, _) in self.pooled.items() if (u, w) == (unit, wrist)}
        vals.add(self.cell[unit, wrist].sigma_px)
        return tuple(sorted(vals))


def b5_tunings(plan: RunPlan, counts: TuningCounts, cfg: B5Config | None = None) -> B5Tunings:
    """Per-cell and pooled B5 tunings of ``plan`` from the per-unit tuning counts.

    Every variant's cells are grouped by :meth:`sim.g0.variants.VariantPlan.b5_groups`
    (``sigma_z^G`` level, speed, wrist); a group's counts are summed over its rho levels
    (:func:`sim.g0.baselines.pool_tuning_counts`) and the ADR-070 D4 criterion picks its
    ``sigma_iso`` (:func:`sim.g0.baselines.tune_b5_pooled`). Pure: no simulation.
    """
    cfg = B5Config() if cfg is None else cfg
    unit_of = {u.key: ui for ui, u in enumerate(plan.units)}
    cell = {k: tune_b5_from_counts(w, m, n, cfg) for k, (w, m, n) in sorted(counts.items())}
    pooled: dict[tuple[str, int, str], tuple[B5Tuning, tuple[float, ...]]] = {}
    for vp in plan.variants:
        for cells in vp.b5_groups().values():
            units = [unit_of[vp.config_hash, c.generation_key()] for c in cells]
            parts = [counts[ui, c.wrist] for ui, c in zip(units, cells, strict=True)]
            tuning = tune_b5_pooled(parts, cfg)
            rhos = tuple(c.rho for c in cells)
            for ui, c in zip(units, cells, strict=True):
                pooled[vp.name, ui, c.wrist] = (tuning, rhos)
    return B5Tunings(cell, pooled)


# ---------------------------------------------------------------------------------- run


def run_plan(
    plan: RunPlan,
    *,
    n_eval: int,
    n_tune: int,
    workers: int = 1,
    baselines: BaselineConfig | None = None,
    unlock: bool = False,
    log: Callable[[str], None] | None = None,
) -> tuple[dict[ResultKey, CellResult], dict[str, Any]]:
    """Tune B5 per unit and wrist, pool the counts per variant group (ADR-070 D3), then
    evaluate every method; returns the cell results (one per variant, cell and wrist) and
    timing information. Call :func:`check_run_allowed` first (``unlock``). Raises
    ``ValueError`` before any task runs if a cell's ``sigma_z^G`` is below its G depth
    model's floor (:func:`unreachable_cells`)."""
    if n_eval < 1 or n_tune < 1:
        raise ValueError("need n_eval >= 1 and n_tune >= 1")
    bad = unreachable_cells(plan)
    if bad:
        raise ValueError(_unreachable_message(bad, len(plan.units)))
    cfg = load_baseline_config(None) if baselines is None else baselines
    t0 = time.perf_counter()
    tune_tasks = [
        Task("tune", ui, u.config, u.cell, u.wrists, k, n_tune, u.bands, cfg, (), unlock)
        for ui, u in enumerate(plan.units)
        for k in range(len(chunk_sizes(n_tune, u.config.seeds.chunk_size)))
    ]
    tune_out = _execute(tune_tasks, workers, log, "tune")
    tun = b5_tunings(plan, tuning_counts(tune_tasks, tune_out), cfg.b5)
    t1 = time.perf_counter()
    eval_tasks = [
        Task(
            "eval",
            ui,
            u.config,
            u.cell,
            u.wrists,
            k,
            n_eval,
            u.bands,
            cfg,
            tuple((w, tun.sigmas(ui, w)) for w in u.wrists),
            unlock,
        )
        for ui, u in enumerate(plan.units)
        for k in range(len(chunk_sizes(n_eval, u.config.seeds.chunk_size)))
    ]
    eval_out = _execute(eval_tasks, workers, log, "eval")
    t2 = time.perf_counter()
    unit_of = {u.key: ui for ui, u in enumerate(plan.units)}
    results: dict[ResultKey, CellResult] = {}
    members: dict[tuple[int, str], list[ResultKey]] = {}
    for vp in plan.variants:
        for c, key in zip(vp.cells, vp.keys(), strict=True):
            if key in results:  # a repeated cell is evaluated once (plan_runs drops repeats)
                continue
            ui = unit_of[vp.config_hash, c.generation_key()]
            pooled, rhos = tun.pooled[vp.name, ui, c.wrist]
            results[key] = CellResult(
                vp.config_hash,
                c,
                (vp.name,),
                vp.bands,
                b5_tuning=pooled,
                b5_cell_tuning=tun.cell[ui, c.wrist],
                b5_pool_rho=rhos,
            )
            members.setdefault((ui, c.wrist), []).append(key)
    stage: dict[str, float] = {}
    for task, res in zip(tune_tasks + eval_tasks, tune_out + eval_out, strict=True):
        for k, v in res["seconds"].items():
            stage[k] = stage.get(k, 0.0) + v
        if task.kind != "eval":
            continue
        sig = dict(task.b5_sigmas_px)
        for w, r in res["eval"].items():
            for key in members[task.unit, w]:
                cr = results[key]
                assert cr.b5_tuning is not None and cr.b5_cell_tuning is not None
                b5 = r["B5"][sig[w].index(cr.b5_tuning.sigma_px)]
                b5_cell = r["B5"][sig[w].index(cr.b5_cell_tuning.sigma_px)]
                cr.add(
                    {"B3": r["B3"][0], "B5": b5[0], "B5p": r["B5p"][0], B5_CELL: b5_cell[0]},
                    {"B3": r["B3"][1], "B5": b5[1], "B5p": r["B5p"][1]},
                    res["trace"],
                    res["trace_n"],
                    res["diag"],
                    distance_counts={"B3": r["B3"][2], "B5": b5[2], "B5p": r["B5p"][2]},
                )
    n_eps = sum(r["episodes"] for r in tune_out + eval_out)
    timing = {
        "wall_s_tune": t1 - t0,
        "wall_s_eval": t2 - t1,
        "wall_s": t2 - t0,
        "cpu_s_by_stage": stage,
        "cpu_s": float(sum(stage.values())),
        "episodes_generated": int(n_eps),
        "episodes_per_s_wall": n_eps / max(t2 - t0, 1e-9),
        "workers": int(workers),
        "parallel_efficiency": float(sum(stage.values())) / max((t2 - t0) * max(workers, 1), 1e-9),
        "b5_evaluations": int(sum(len(s) for t in eval_tasks for _, s in t.b5_sigmas_px)),
    }
    return results, timing


# -------------------------------------------------------------------------------- bench


class _Ticker:
    """Stores milliseconds per episode since ``t`` under ``name``; returns the new time."""

    def __init__(self, ms: dict[str, float], n: int):
        self.ms, self.n = ms, n

    def __call__(self, name: str, t: float) -> float:
        now = time.perf_counter()
        self.ms[name] = 1e3 * (now - t) / self.n
        return now


def bench(
    n: int = 300,
    *,
    baselines: BaselineConfig | None = None,
    sigma_px: float = 16.0,
    workers: int = 4,
    n_eval: int | None = None,
    n_tune: int | None = None,
    log: Callable[[str], None] | None = None,
) -> dict[str, Any]:
    """Per-episode cost of every stage outside R and the projected full run.

    Cases: ``rho = 3`` with the prior noise and ``rho = 1`` with zero noise (both allowed
    before ``prereg/g0``), ``sigma_z^G = 25 mm``, every speed. The projection takes the
    slower case per speed and stage and sums over the distinct units of every README
    section 9 variant: generation of ``n_eval + n_tune`` episodes, B3 and the
    ``tr S`` terms once per evaluation episode, and per wrist sensor the B5 tuning sweep
    on the tuning episodes, B5p on the evaluation episodes and B5 on the evaluation
    episodes once per ``sigma_iso`` it needs: at most one pooled value per variant that
    contains the cell plus the per-cell ``B5_cell`` value (ADR-070 D3; an upper bound,
    equal values are evaluated once). Wall time assumes ``workers`` processes at the
    parallel efficiency given in the result (not measured here: 1.0).
    """
    from dpt.platform.so101 import default_so101
    from sim.g0.episode import cfg_lib_size, generate_episodes

    cfg_b = load_baseline_config(None) if baselines is None else baselines
    robot = default_so101()
    robot.seed_library(cfg_lib_size(), 0.0)  # one-time set-up outside the timing
    cases = [
        ("prior noise, rho 3.0", 3.0, SimConfig()),
        ("zero noise, rho 1.0", 1.0, SimConfig.zero_noise()),
    ]
    rows: list[dict[str, Any]] = []
    worst: dict[float, dict[str, float]] = {}
    for label, rho, cfg in cases:
        for v in SPEED_LEVELS:
            cell = Cell(rho, 0.025, v)
            ms: dict[str, float] = {}
            tick = _Ticker(ms, n)
            t = time.perf_counter()
            batch = generate_episodes(cell, n, cfg, robot=robot, purpose="bench")
            t = tick("generate", t)
            col = run_b3(batch, cfg_b.b3)
            t = tick("B3", t)
            for w in ("rgbd", "rgb"):
                wd = w == "rgbd"
                b5_tuning_counts(batch, cfg_b.b5, with_depth=wd)
                t = tick(f"tune_b5_{w}", t)
                run_b5(batch, sigma_px, cfg_b.b5, with_depth=wd)
                t = tick(f"B5_{w}", t)
                run_b5p(batch, cfg_b.b5p, with_depth=wd)
                t = tick(f"B5p_{w}", t)
            trace_sums(batch)
            t = tick("trace", t)
            count(score_batch(batch, col))
            tick("score_per_method", t)
            row = {
                "case": label,
                "rho": rho,
                "speed": v,
                "frames_per_episode": batch.n_frames_total / batch.n_episodes,
                **{f"ms_{k}": val for k, val in ms.items()},
            }
            rows.append(row)
            if log is not None:
                log(
                    f"bench {label} v={v:.2f}: "
                    + ", ".join(f"{k} {val:.2f} ms" for k, val in ms.items())
                )
            w_ms = worst.setdefault(v, {})
            for k, val in ms.items():
                w_ms[k] = max(w_ms.get(k, 0.0), val)
    plan = plan_runs(resolve_variants(["all"]))
    ne = VARIANTS["base"].n_eval if n_eval is None else n_eval
    nt = VARIANTS["base"].n_tune if n_tune is None else n_tune
    n_var = Counter(k[1:] for vp in plan.variants for k in vp.keys())
    parts = {"generate": 0.0, "B3+trace+score": 0.0, "tune_b5": 0.0, "B5": 0.0, "B5p": 0.0}
    n_b5 = 0
    for u in plan.units:
        c = worst[u.cell.speed]
        parts["generate"] += (ne + nt) * c["generate"]
        parts["B3+trace+score"] += ne * (c["B3"] + c["trace"] + c["score_per_method"])
        for w in u.wrists:
            k = n_var[u.config_hash, u.cell.generation_key(), w] + 1  # pooled + B5_cell
            n_b5 += k
            parts["tune_b5"] += nt * c[f"tune_b5_{w}"]
            parts["B5"] += k * ne * (c[f"B5_{w}"] + c["score_per_method"])
            parts["B5p"] += ne * (c[f"B5p_{w}"] + c["score_per_method"])
    cpu_ms = sum(parts.values())
    n_cells = sum(len(u.wrists) for u in plan.units)
    return {
        "rows": rows,
        "n_bench": n,
        "units": len(plan.units),
        "cells_evaluated": n_cells,
        "b5_evaluations_max": n_b5,
        "episodes": len(plan.units) * (ne + nt),
        "cpu_hours_by_stage": {k: v / 3.6e6 for k, v in parts.items()},
        "cpu_hours": cpu_ms / 3.6e6,
        "workers": workers,
        "wall_hours_ideal": cpu_ms / 3.6e6 / max(workers, 1),
    }


# --------------------------------------------------------------------------------- CLI


def _cells_from_args(args: argparse.Namespace) -> list[Cell] | None:
    if args.cells and (args.rho or args.sigma_mm or args.speed):
        raise SystemExit("use either --cells or --rho/--sigma-mm/--speed, not both")
    if args.cells:
        return [parse_cell(tok) for tok in args.cells]
    if args.rho or args.sigma_mm or args.speed:
        if not (args.rho and args.sigma_mm and args.speed):
            raise SystemExit("--rho, --sigma-mm and --speed must be given together")
        return list(
            grid_cells(tuple(args.rho), tuple(s * 1e-3 for s in args.sigma_mm), tuple(args.speed))
        )
    return None


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="python -m sim.g0.run",
        description="G0 grid runner (README section 9): B3, B5, B5p on simulated handoffs.",
    )
    ap.add_argument(
        "--variant",
        nargs="+",
        default=["base"],
        help=f"variants to run: {', '.join(VARIANTS)} or 'all' (default: base)",
    )
    ap.add_argument(
        "--cells",
        nargs="+",
        help="custom cells rho:sigma_mm:speed[:rgbd|rgb] replacing every variant's grid "
        "(default: each variant's README grid; the base grid is the 45 cells in R)",
    )
    ap.add_argument("--rho", nargs="+", type=float, help="custom grid: rho levels")
    ap.add_argument("--sigma-mm", nargs="+", type=float, help="custom grid: sigma_z^G (mm)")
    ap.add_argument("--speed", nargs="+", type=float, help="custom grid: speeds (m/s)")
    ap.add_argument("--n", type=int, default=VARIANTS["base"].n_eval, help="eval episodes/cell")
    ap.add_argument(
        "--tune-n",
        type=int,
        default=VARIANTS["base"].n_tune,
        help="B5 tuning episodes per cell (pooled over the variant's rho levels, ADR-070 D3)",
    )
    ap.add_argument("--seed", type=int, help="replace the base entropy of the random streams")
    ap.add_argument("--wrist", choices=("rgbd", "rgb"), help="force the wrist sensor")
    ap.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    ap.add_argument("--out", type=Path, help=f"output directory (default under {DEFAULT_OUT_ROOT})")
    ap.add_argument(
        "--config",
        choices=("prior", "zero_noise", "huge_axial"),
        default="prior",
        help="base configuration: prior error model (est.), or a README sanity configuration",
    )
    ap.add_argument(
        "--errors",
        type=Path,
        metavar="PATH",
        help="measured_errors.json (schema dpt.g0.measured, ADR-070 D12) on the prior "
        "configuration, variants on top (default: the prior error model, est.); its sha256 "
        "enters the configuration hash; not with --config zero_noise/huge_axial or --bench",
    )
    ap.add_argument("--huge-sigma", type=float, default=0.2, help="axial G std (m), huge_axial")
    ap.add_argument(
        "--baselines-conf",
        type=Path,
        default=DEFAULT_BASELINES_CONF,
        help="baseline parameters (YAML)",
    )
    ap.add_argument(
        "--confirm-prereg",
        action="store_true",
        help=f"allow cells with rho < 3 and realistic noise (needs the tag {PREREG_TAG})",
    )
    ap.add_argument("--png", action="store_true", help="also write PNG failure-region maps")
    ap.add_argument("--bench", action="store_true", help="runtime benchmark outside R, then exit")
    ap.add_argument("--bench-n", type=int, default=300, help="episodes per bench case and speed")
    ap.add_argument(
        "--code-hash",
        action="store_true",
        help="print the analysis-code fingerprint (ADR-070 D11), then exit",
    )
    ap.add_argument("--quiet", action="store_true")
    return ap


def _versions(png: bool) -> dict[str, str]:
    """Interpreter and numerical-library versions for the run metadata (ADR-070 D11)."""
    out = {
        "python": platform.python_version(),
        "numpy": np.__version__,
        "scipy": scipy.__version__,
        "pyyaml": yaml.__version__,
    }
    if png:
        import matplotlib

        out["matplotlib"] = matplotlib.__version__
    return out


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    def log(msg: str) -> None:
        if not args.quiet:
            print(msg, file=sys.stderr, flush=True)

    if args.code_hash:
        print(code_fingerprint())
        return 0
    if args.errors is not None and (args.bench or args.config != "prior"):
        raise SystemExit(
            "--errors goes on the prior configuration only: not with --config zero_noise or "
            "huge_axial (README section 9 sanity tests) and not with --bench"
        )
    baselines = load_baseline_config(args.baselines_conf)
    if args.bench:
        res = bench(args.bench_n, baselines=baselines, workers=args.workers, log=log)
        print(json.dumps(res, indent=2))
        return 0
    try:
        variants = resolve_variants(args.variant)
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    cells = _cells_from_args(args)
    try:
        base, measured = run_base_config(
            args.config, seed=args.seed, huge_sigma=args.huge_sigma, errors=args.errors
        )
    except (OSError, ValueError) as exc:  # MeasuredFileError is a ValueError
        if args.errors is None:  # e.g. --huge-sigma below the sanity minimum
            raise SystemExit(f"--config {args.config}: {exc}") from exc
        # load_measured already names the file; keep "--errors <path>: <reason>"
        reason = str(exc).removeprefix(f"{args.errors}: ")
        raise SystemExit(f"--errors {args.errors}: {reason}") from exc
    plan = plan_runs(variants, base, cells=cells, wrist=args.wrist)
    bad = unreachable_cells(plan)
    if bad:  # before the guard and before any process starts
        where = "" if measured is None else f"--errors {args.errors}: "
        raise SystemExit(where + _unreachable_message(bad, len(plan.units)))
    try:
        unlock = check_run_allowed(plan, args.confirm_prereg, tag_listed=prereg_tag_listed)
    except PreregistrationError as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    stamp = _dt.datetime.now(_dt.UTC).strftime("%Y%m%dT%H%M%SZ")
    out = args.out if args.out is not None else DEFAULT_OUT_ROOT / stamp
    log(
        f"{len(plan.units)} units, {plan.n_cells} cell evaluations, n={args.n}, "
        f"tune-n={args.tune_n}, workers={args.workers}, out={out}"
        + ("" if measured is None else f", errors={measured.status} file")
    )
    results, timing = run_plan(
        plan,
        n_eval=args.n,
        n_tune=args.tune_n,
        workers=args.workers,
        baselines=baselines,
        unlock=unlock,
        log=log,
    )
    in_r = [u.cell.in_realistic_region for u in plan.units]
    levels = "inside R" if all(in_r) else "outside R" if not any(in_r) else "partly inside R"
    region = levels if args.config == "prior" else f"cell levels {levels}"
    if args.config != "prior":
        region += f"; {args.config} sanity configuration"
    if measured is not None:
        region += f"; {measured.status} error file"
    meta = {
        "created_utc": stamp,
        "argv": _argv_for_meta(sys.argv[1:] if argv is None else argv),
        "config": args.config,
        "error_model": "prior (est.)" if measured is None else f"{measured.status} error file",
        "errors": None if measured is None else measured.summary(),
        "region": region,
        "n_eval": args.n,
        "n_tune": args.tune_n,
        "unlock_prereg": unlock,
        "prereg_tag_listed": prereg_tag_listed(),
        "git_head": _git(["rev-parse", "HEAD"]),
        "git_dirty": bool(_git(["status", "--porcelain"])),
        "code_sha256": code_fingerprint(),
        "code_sha256_globs": list(CODE_GLOBS),
        "baselines": dataclasses.asdict(baselines),
        "variants": {vp.name: vp.config_hash for vp in plan.variants},
        **_versions(args.png),
        "timing": timing,
    }
    summary = run_summary(plan, results, meta=meta)
    paths = write_reports(out, summary, results, plan, png=args.png)
    (out / "cell_results.json").write_text(
        json.dumps([cell_result_to_dict(r) for r in results.values()], indent=1) + "\n"
    )
    _print_summary(summary, METHODS)
    log("wrote " + ", ".join(str(p) for p in [*paths, out / "cell_results.json"]))
    return 0


def _print_summary(summary: Mapping[str, Any], methods: Sequence[str]) -> None:
    print(f"[{summary['meta'].get('region', '')}] {summary['label']}")
    for name, v in summary["variants"].items():
        if "W_star" not in v:
            print(f"{name}: no results")
            continue
        wtr = "  ".join(f"{m} {100 * v['WTR_R'][m]['mean']:.2f}%" for m in methods)
        mr = "  ".join(f"{m} {100 * v['MR_R'][m]['mean']:.2f}%" for m in methods)
        print(
            f"{name} ({v['n_cells']} cells; {v['statistic']}): WTR {wtr} | MR {mr} | "
            f"W* {100 * v['W_star']:.2f}% ({v['W_star_method']}), "
            f"W*_prop {100 * v['W_star_prop']:.2f}%"
        )
        diag = v.get("diagnostic_B5_cell")
        if diag:
            print(
                f"  {B5_CELL} (diagnostic only, sigma_iso per cell; not in W* or the "
                f"decision): WTR {100 * diag['WTR_R']['mean']:.2f}%, "
                f"MR {100 * diag['MR_R']['mean']:.2f}%"
            )
    dec = summary.get("decision", {})
    print("decision: " + str(dec.get("outcome", dec.get("status"))))


if __name__ == "__main__":
    sys.exit(main())
