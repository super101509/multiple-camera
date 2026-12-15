"""G0 grid runner: ``python -m sim.g0.run`` (README section 9, WP0.3).

Runs the baselines B3, B5 and B5p (:mod:`sim.g0.baselines`) on simulated episodes
(:mod:`sim.g0.episode`) for the cells of the selected robustness variants
(:mod:`sim.g0.variants`), scores them (:mod:`sim.g0.scoring`) and writes the outputs of
README section 9 (:mod:`sim.g0.report`).

Execution, per distinct (configuration, cell) unit:

1. *Tune*: ``--tune-n`` held-out episodes (purpose ``tune``, own random streams) give the
   B5 counts for every ``sigma_iso`` of the grid, per wrist sensor; the chosen value is
   fixed before any evaluation episode is scored (README section 9: "tuned on held-out
   simulated episodes").
2. *Evaluate*: ``--n`` episodes (purpose ``eval``; README: 20,000 per cell) are generated
   once and replayed through B3 (wrist-independent), B5 and B5p per wrist sensor.

Chunks of ``SeedConfig.chunk_size`` episodes are independent tasks with their own
``SeedSequence`` (:func:`sim.g0.config.chunk_seed`), farmed out to ``--workers`` processes;
results are merged in task order, so the output does not depend on the worker count.
``--seed`` replaces the base entropy (and so the configuration hash).

**Pre-registration guard** (README section 9 discipline): every cell that
:func:`sim.g0.config.check_prereg` refuses (``rho < 3`` with realistic noise; this
includes the whole region R) is refused before any process starts, unless
``--confirm-prereg`` is given *and* ``git tag -l prereg/g0`` lists the tag as an annotated
tag (read-only git); generation then re-checks it with ``git cat-file -t``. Allowed without the tag:
``rho >= 3`` cells, ``--config zero_noise`` and ``--config huge_axial`` (the README's two
sanity tests).

``--bench`` measures the per-episode cost of every stage outside R (``rho = 3`` with the
prior noise, ``rho = 1`` with zero noise) and projects the full grid with all variants;
``--code-hash`` prints the analysis-code fingerprint for the ``prereg/g0`` tag message.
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
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np

from dpt.prior.projection import trace_contributions
from sim.g0.baselines import (
    METHODS,
    AssocParams,
    B3Config,
    B5Config,
    B5pConfig,
    B5Tuning,
    BaselineConfig,
    b5_tuning_counts,
    run_b3,
    run_b5,
    run_b5p,
    tune_b5_from_counts,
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

#: Default output root (git-ignored, README section 12: outputs never live in git).
DEFAULT_OUT_ROOT = REPO_ROOT / "sim" / "g0" / "out"
#: Baseline parameters frozen with the simulator spec (est. choices, see SPEC.md).
DEFAULT_BASELINES_CONF = Path(__file__).resolve().parent / "conf" / "baselines.yaml"
#: Files whose bytes make up the analysis-code fingerprint (README section 8: the
#: ``prereg/g0`` tag records an analysis-script hash).
CODE_GLOBS: tuple[str, ...] = ("sim/g0/*.py", "sim/g0/conf/*.yaml", "dpt/**/*.py")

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


def code_fingerprint(root: Path = REPO_ROOT, globs: Sequence[str] = CODE_GLOBS) -> str:
    """sha256 over the paths and bytes of the analysis code (sorted, ``__pycache__`` out)."""
    files = sorted(
        {p for g in globs for p in root.glob(g) if p.is_file() and "__pycache__" not in p.parts}
    )
    h = hashlib.sha256()
    for p in files:
        h.update(p.relative_to(root).as_posix().encode())
        h.update(b"\0")
        h.update(p.read_bytes())
        h.update(b"\0")
    return h.hexdigest()


def load_baseline_config(path: Path | str | None = DEFAULT_BASELINES_CONF) -> BaselineConfig:
    """:class:`BaselineConfig` from a YAML file with sections ``b3``, ``b5``, ``b5p`` and
    ``assoc`` (shared by B5 and B5p); unknown keys are an error. ``None``: code defaults."""
    if path is None:
        return BaselineConfig()
    import yaml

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
    """One chunk of one unit: generate it, then tune (B5 counts) or evaluate (all methods)."""

    kind: Literal["tune", "eval"]
    unit: int
    config: SimConfig
    cell: Cell
    wrists: tuple[str, ...]
    chunk: int
    n_total: int
    bands: tuple[tuple[float, float], ...]
    baselines: BaselineConfig
    sigma_px: tuple[tuple[str, float], ...] = ()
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


def run_task(task: Task) -> dict[str, Any]:
    """Worker entry point (module level, so it pickles under the spawn start method)."""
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

    sigma = dict(task.sigma_px)
    bidx = band_index(batch.events.approach_angle, task.bands)
    nb = len(task.bands)
    didx = distance_index(batch.events.handoff_distance, HANDOFF_BANDS)
    nd = len(HANDOFF_BANDS) + 1  # the bands and the bin without t_0

    def counts_of(col: np.ndarray) -> tuple[Counts, list[Counts], list[Counts]]:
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
        b5 = counts_of(run_b5(batch, sigma[w], cfg.b5, with_depth=wd))
        t1 = time.perf_counter()
        b5p = counts_of(run_b5p(batch, cfg.b5p, with_depth=wd))
        t2 = time.perf_counter()
        sec["B5"] = sec.get("B5", 0.0) + t1 - t
        sec["B5p"] = sec.get("B5p", 0.0) + t2 - t1
        per_wrist[w] = {
            "counts": {"B3": b3[0], "B5": b5[0], "B5p": b5p[0]},
            "bands": {"B3": b3[1], "B5": b5[1], "B5p": b5p[1]},
            "distance": {"B3": b3[2], "B5": b5[2], "B5p": b5p[2]},
        }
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
    """Tune B5 per unit and wrist, then evaluate every method; returns the cell results
    and timing information. Call :func:`check_run_allowed` first (``unlock``)."""
    if n_eval < 1 or n_tune < 1:
        raise ValueError("need n_eval >= 1 and n_tune >= 1")
    cfg = load_baseline_config(None) if baselines is None else baselines
    t0 = time.perf_counter()
    tune_tasks = [
        Task("tune", ui, u.config, u.cell, u.wrists, k, n_tune, u.bands, cfg, (), unlock)
        for ui, u in enumerate(plan.units)
        for k in range(len(chunk_sizes(n_tune, u.config.seeds.chunk_size)))
    ]
    tune_out = _execute(tune_tasks, workers, log, "tune")
    acc: dict[tuple[int, str], tuple[Any, Any, int]] = {}
    for task, res in zip(tune_tasks, tune_out, strict=True):
        for w, (wrong, miss, n) in res["tune"].items():
            w0, m0, n0 = acc.get((task.unit, w), (0, 0, 0))
            acc[task.unit, w] = (w0 + np.asarray(wrong), m0 + np.asarray(miss), n0 + n)
    tuning: dict[tuple[int, str], B5Tuning] = {
        k: tune_b5_from_counts(w, m, n, cfg.b5) for k, (w, m, n) in acc.items()
    }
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
            tuple((w, tuning[ui, w].sigma_px) for w in u.wrists),
            unlock,
        )
        for ui, u in enumerate(plan.units)
        for k in range(len(chunk_sizes(n_eval, u.config.seeds.chunk_size)))
    ]
    eval_out = _execute(eval_tasks, workers, log, "eval")
    t2 = time.perf_counter()
    results: dict[ResultKey, CellResult] = {}
    for ui, u in enumerate(plan.units):
        for w in u.wrists:
            cell = u.cell_for(w)
            key = (u.config_hash, cell.generation_key(), w)
            names = tuple(vp.name for vp in plan.variants if key in vp.keys())
            results[key] = CellResult(u.config_hash, cell, names, u.bands, b5_tuning=tuning[ui, w])
    stage: dict[str, float] = {}
    for task, res in zip(tune_tasks + eval_tasks, tune_out + eval_out, strict=True):
        for k, v in res["seconds"].items():
            stage[k] = stage.get(k, 0.0) + v
        if task.kind != "eval":
            continue
        u = plan.units[task.unit]
        for w, r in res["eval"].items():
            key = (u.config_hash, u.cell.generation_key(), w)
            results[key].add(
                r["counts"],
                r["bands"],
                res["trace"],
                res["trace_n"],
                res["diag"],
                distance_counts=r["distance"],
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
    on the tuning episodes plus B5 and B5p on the evaluation episodes. Wall time assumes
    ``workers`` processes at the parallel efficiency given in the result (not measured
    here: 1.0).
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
    parts = {"generate": 0.0, "B3+trace+score": 0.0, "tune_b5": 0.0, "B5": 0.0, "B5p": 0.0}
    for u in plan.units:
        c = worst[u.cell.speed]
        parts["generate"] += (ne + nt) * c["generate"]
        parts["B3+trace+score"] += ne * (c["B3"] + c["trace"] + c["score_per_method"])
        for w in u.wrists:
            parts["tune_b5"] += nt * c[f"tune_b5_{w}"]
            parts["B5"] += ne * (c[f"B5_{w}"] + c["score_per_method"])
            parts["B5p"] += ne * (c[f"B5p_{w}"] + c["score_per_method"])
    cpu_ms = sum(parts.values())
    n_cells = sum(len(u.wrists) for u in plan.units)
    return {
        "rows": rows,
        "n_bench": n,
        "units": len(plan.units),
        "cells_evaluated": n_cells,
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
        "--tune-n", type=int, default=VARIANTS["base"].n_tune, help="B5 tuning episodes/cell"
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
    ap.add_argument("--code-hash", action="store_true", help="print the code fingerprint, exit")
    ap.add_argument("--quiet", action="store_true")
    return ap


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    def log(msg: str) -> None:
        if not args.quiet:
            print(msg, file=sys.stderr, flush=True)

    if args.code_hash:
        print(code_fingerprint())
        return 0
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
    base = base_config(args.config, seed=args.seed, huge_sigma=args.huge_sigma)
    plan = plan_runs(variants, base, cells=cells, wrist=args.wrist)
    try:
        unlock = check_run_allowed(plan, args.confirm_prereg)
    except PreregistrationError as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    stamp = _dt.datetime.now(_dt.UTC).strftime("%Y%m%dT%H%M%SZ")
    out = args.out if args.out is not None else DEFAULT_OUT_ROOT / stamp
    log(
        f"{len(plan.units)} units, {plan.n_cells} cell evaluations, n={args.n}, "
        f"tune-n={args.tune_n}, workers={args.workers}, out={out}"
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
    meta = {
        "created_utc": stamp,
        "argv": list(sys.argv[1:] if argv is None else argv),
        "config": args.config,
        "region": region,
        "n_eval": args.n,
        "n_tune": args.tune_n,
        "unlock_prereg": unlock,
        "prereg_tag_listed": prereg_tag_listed(),
        "git_head": _git(["rev-parse", "HEAD"]),
        "git_dirty": bool(_git(["status", "--porcelain"])),
        "code_sha256": code_fingerprint(),
        "baselines": dataclasses.asdict(baselines),
        "variants": {vp.name: vp.config_hash for vp in plan.variants},
        "python": platform.python_version(),
        "numpy": np.__version__,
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
    dec = summary.get("decision", {})
    print("decision: " + str(dec.get("outcome", dec.get("status"))))


if __name__ == "__main__":
    sys.exit(main())
