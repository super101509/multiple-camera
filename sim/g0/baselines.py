"""G0 geometric baselines B3, B5 and B5p (README sections 8 and 9).

All three read the same oracle wrist detections, the same G ledger and the same method-side
chain ``Y_hat fk(q(t - delta_hat)) X_hat`` (README section 8, "Fairness": one shared front
end). Each returns, per W frame, the detection column that carries the committed (target)
ID, or -1; :mod:`sim.g0.scoring` turns that into ``g_e``, WTR, MR and HS@1.

* **B3** (README section 8 table: "single-target back-projection, lowest image-plane
  error, held by 2D tracking", Robofruit, re-implemented; README section 9: "B3 picks the
  detection with the lowest image-plane error at the first W frame and holds it by 2D IoU
  tracking"). The G estimate of the target is projected into W through the method chain;
  at the *lock frame* B3 takes the detection nearest to that projection, then follows it
  by 2D box IoU from frame to frame. The lock frame (this module's definition of README's
  "first W frame") is the first frame of the episode, in time order from the start of the
  approach, that holds at least one wrist detection. Justification: (i) README section 8
  scores the online, causal track, so the frame must be observable by the method; the GT
  handoff ``t_0`` (defined from the GT visible fraction ``nu_W`` and area ``A_W``) is not;
  (ii) the episode starts at the pre-pose with the target inside the W field of view
  (README section 9, "Simulator specification"), and ``v0_pilot`` replays detections from
  0.5 s before ``t_0`` (README section 9, day 12), so in both the first frame of the
  recorded approach that shows a detection is the first frame at which B3 can pick;
  (iii) a frame without detections gives B3 nothing to pick, so it waits. No gate is used
  at the lock frame (the README names none; ``B3Config.lock_radius_px`` can add one).
  Tracking: a SORT-style IoU tracker over every W detection (per frame an optimal
  one-to-one matching that maximises the summed IoU of the pairs with IoU >= 0.3, the
  threshold of SORT, Bewley et al. 2016; unmatched detections start tracks), coasting
  through at most 5 missed frames (README M3's coasting limit); the committed ID stays
  with the locked track and is not re-acquired once that track dies (``reacquire`` is an
  option; ``tracker="single"`` follows only the committed box, an ablation). B3 uses no
  wrist depth, so it is identical for RGB-D and RGB-only wrists.
* **B5** (README section 8: "fixed isotropic covariance projection, chi2-gated Hungarian
  ... with a dustbin", "M2 + M5 with propagation and window off"; README section 9: "a
  fixed isotropic covariance tuned on held-out simulated episodes, a dustbin and a 3D gate
  when W depth exists"). Per frame, :func:`dpt.assoc.stage1` with
  :func:`dpt.assoc.b5_config` over every ledger entry: ``S = sigma_iso^2 I`` px, gate
  ``gamma_2`` (``gamma_3`` with a valid wrist depth), dustbins. The depth std of the 3D
  gate makes the covariance isotropic in 3D at the 0.15 m standoff (README section 9):
  ``sigma_z = sigma_iso * 0.15 m / f_W``. ``sigma_iso`` is tuned on held-out episodes
  (purpose ``tune``, separate random streams) over a log grid (15 values, 2 to 256 px in
  steps of sqrt 2; within README's budget of <= 50 configurations; ADR-070 D4): lowest WTR
  among the values whose MR is within ``mr_tolerance`` (1 point, est.) of the grid's lowest
  MR, then lowest MR, then the smallest sigma. The MR guard is needed because "lowest WTR"
  alone is minimised by a tiny gate that never attaches (WTR -> 0, MR -> 1). **Scope**
  (ADR-070 D3): one ``sigma_iso`` per (variant, ``sigma_z^G`` level, speed, wrist sensor),
  chosen by that criterion on the tuning counts summed over the variant's rho levels
  (:func:`pool_tuning_counts`, :func:`tune_b5_pooled`; the counts are additive, so the
  pooled rates are the rates over all pooled episodes). A deployed B5 knows the G distance
  and its speed but not the local twin spacing; per-cell tuning made B5 optimistic and
  biased ``W*`` toward NO-GO. The per-cell ("oracle-rho") choice is still computed from the
  same counts and reported as the diagnostic line :data:`B5_CELL`, which never enters
  ``W*``, the decision, the robust flag or the override.
* **B5p** (README section 8: "per-frame matching with our costs: propagated S_ij, common
  correction, chi2-gated Hungarian with dustbins", "M5 stage 1 alone (window, births, gaps
  and deaths off)"): :func:`dpt.assoc.stage1` with :func:`dpt.assoc.b5p_config` on the M2
  projection (:meth:`sim.g0.episode.EpisodeBatch.projection`). README M5 carries the
  common correction across frames as a slowly varying state; B5p does the same
  (``carry=True``): the static parts of ``c`` (X, Y, flange twist, depth scale; constant
  within an episode, so no process noise) keep their posterior, and the latency entry is
  reset to its prior every frame (the jitter is redrawn per frame). ``carry=False`` gives
  strictly independent frames (ablation).

Shared stage-1 inputs (simulator choices, est.): ``lambda_clut`` = one unexplained
detection per W frame spread over the image; ``p_vis * P_D = 0.9`` for every entry (the
simulator has no blur model, and the method does not know the GT visible fraction); gate
level alpha = 0.003 (README M2). In the zero-noise sanity configuration ``R_det``,
``Sigma_G``, ``Sigma_c`` and ``sigma_zW`` are all zero, so B5p floors the detection std at
1 px and the depth-row std at 1 mm (both inactive under the prior error model, where they
are at least 2 px and about 1.8 mm).
"""

from __future__ import annotations

import dataclasses
from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Literal

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.assoc.per_frame import DetectionBatch, EntryBatch, b5_config, b5p_config, stage1
from dpt.assoc.solvers import assign_dp
from dpt.core.se3 import inv_se3, transform_points
from sim.g0.scoring import TARGET, count, score_batch

if TYPE_CHECKING:  # pragma: no cover - typing only
    from sim.g0.episode import EpisodeBatch

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]
B = NDArray[np.bool_]

METHODS: tuple[str, ...] = ("B3", "B5", "B5p")
#: Diagnostic secondary line (ADR-070 D3): B5 evaluated with the per-cell ("oracle-rho")
#: ``sigma_iso`` chosen from the cell's own tuning counts. Reported next to B5, never a
#: member of :data:`METHODS`: it never enters ``W*``, the decision, the robust flag, the
#: override or the ``W*_prop`` cap.
B5_CELL = "B5_cell"
#: Entries whose predicted centre is nearer than this to the W camera plane are not used.
_Z_NEAR = 0.01  # m (the simulator's rendering limit, sim.g0.config.WorldConfig.z_near)


# ---------------------------------------------------------------------------- configuration


def _default_lambda_clut() -> float:
    # One unexplained wrist detection per frame, uniform over the 848 x 480 D405 image (est.).
    return 1.0 / (848.0 * 480.0)


@dataclass(frozen=True)
class AssocParams:
    """Stage-1 inputs shared by B5 and B5p (README M5); simulator choices, all est."""

    lambda_clut: float = field(default_factory=_default_lambda_clut)  # 1/px^2 (est.)
    p_detect: float = 0.9  # p_vis * P_D for every ledger entry (est.)
    alpha: float = 0.003  # gate level, gamma_m = chi2_m(1 - alpha) (README M2)

    def __post_init__(self) -> None:
        if self.lambda_clut <= 0.0:
            raise ValueError("lambda_clut must be positive")
        if not 0.0 < self.p_detect < 1.0:
            raise ValueError("p_detect must lie in (0, 1)")


@dataclass(frozen=True)
class B3Config:
    """B3: lowest image-plane error at the lock frame, then 2D IoU tracking (est. choices).

    ``tracker = "multi"`` (default) runs a SORT-style IoU tracker over every W detection
    (per frame an optimal one-to-one matching that maximises the summed IoU of the pairs
    with IoU >= ``iou_min``; unmatched detections start tracks), and the committed ID
    stays with the track B3 locked; ``"single"`` follows only the committed track by its
    best-IoU detection (a weaker variant that can jump onto a neighbour's box).
    """

    iou_min: float = 0.3  # SORT's IoU threshold (Bewley et al. 2016)
    max_coast: int = 5  # frames without a match before a track is lost (README M3)
    tracker: Literal["multi", "single"] = "multi"
    lock_radius_px: float | None = None  # optional gate at the lock frame (README: none)
    reacquire: bool = False  # re-lock after the committed track is lost (README: "holds")

    def __post_init__(self) -> None:
        if not 0.0 < self.iou_min <= 1.0:
            raise ValueError("iou_min must lie in (0, 1]")
        if self.max_coast < 0:
            raise ValueError("max_coast must be non-negative")
        if self.tracker not in ("multi", "single"):
            raise ValueError(f"unknown tracker {self.tracker!r}")


#: B5 tuning grid (px): 2^(k/2) for k = 2..16, i.e. 2 to 256 px in steps of sqrt(2).
SIGMA_GRID_PX: tuple[float, ...] = tuple(float(2.0 ** (k / 2.0)) for k in range(2, 17))


@dataclass(frozen=True)
class B5Config:
    """B5: fixed isotropic covariance tuned on held-out episodes (README sections 8, 9)."""

    sigma_grid_px: tuple[float, ...] = SIGMA_GRID_PX
    depth_ref_m: float = 0.15  # isotropic in 3D at the README's 0.15 m standoff
    mr_tolerance: float = 0.01  # MR guard of the tuning criterion (est.)
    assoc: AssocParams = field(default_factory=AssocParams)

    def __post_init__(self) -> None:
        if not self.sigma_grid_px or min(self.sigma_grid_px) <= 0.0:
            raise ValueError("sigma_grid_px must hold positive values")
        if len(self.sigma_grid_px) > 50:
            raise ValueError("README section 8 'Fairness': at most 50 tuning configurations")
        if self.mr_tolerance < 0.0:
            raise ValueError("mr_tolerance must be non-negative")


@dataclass(frozen=True)
class B5pConfig:
    """B5p: M5 stage 1 alone with propagated ``S_ij`` and the common correction."""

    carry: bool = True  # carry the common correction across frames (README M5)
    n_iter: int = 3  # assignment / GLS iterations (README M5: 2-3)
    floor_px: float = 1.0  # detection std floor (zero-noise sanity case only)
    floor_z_m: float = 1.0e-3  # depth-row std floor (zero-noise sanity case only)
    assoc: AssocParams = field(default_factory=AssocParams)


@dataclass(frozen=True)
class BaselineConfig:
    """Configuration of the three G0 baselines."""

    b3: B3Config = field(default_factory=B3Config)
    b5: B5Config = field(default_factory=B5Config)
    b5p: B5pConfig = field(default_factory=B5pConfig)


def _with_depth(batch: EpisodeBatch, with_depth: bool | None) -> bool:
    return batch.cell.wrist == "rgbd" if with_depth is None else bool(with_depth)


def _rows(batch: EpisodeBatch, rows: ArrayLike | None) -> I64:
    if rows is None:
        return np.arange(batch.n_frames_total)
    return np.asarray(rows, dtype=np.int64)


# -------------------------------------------------------------------------------------- B3


def target_prediction(batch: EpisodeBatch, rows: ArrayLike | None = None) -> F64:
    """Projection of the G estimate of the target into W per frame, ``(F, 2)`` px.

    ``u_hat = pi_W(T_G_W_hat^-1 mu_G[target])`` with the method chain
    ``T_G_W_hat = Y_hat fk(q(t - delta_hat)) X_hat`` (README section 9 "single-target
    back-projection"); NaN if the estimate is behind the camera.
    """
    r = _rows(batch, rows)
    ep = batch.frames.episode[r]
    p_W = transform_points(inv_se3(batch.frames.T_G_W_hat[r]), batch.ledger.mu_G[ep, TARGET])
    u = batch.cam_W.project(np.where(p_W[:, 2:] > _Z_NEAR, p_W, np.nan))
    return u


def box_iou(a: ArrayLike, b: ArrayLike) -> F64:
    """IoU of axis-aligned boxes ``(u0, v0, u1, v1)``, broadcast over leading axes."""
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    iw = np.minimum(a[..., 2], b[..., 2]) - np.maximum(a[..., 0], b[..., 0])
    ih = np.minimum(a[..., 3], b[..., 3]) - np.maximum(a[..., 1], b[..., 1])
    with np.errstate(invalid="ignore"):
        inter = np.clip(iw, 0.0, None) * np.clip(ih, 0.0, None)
        area_a = (a[..., 2] - a[..., 0]) * (a[..., 3] - a[..., 1])
        area_b = (b[..., 2] - b[..., 0]) * (b[..., 3] - b[..., 1])
        union = area_a + area_b - inter
        out = np.where(union > 0.0, inter / np.where(union > 0.0, union, 1.0), 0.0)
    return np.nan_to_num(out, nan=0.0)


def _lock_choice(u_t: F64, du: F64, dval: B, radius: float | None) -> tuple[I64, B]:
    """Per row: the valid detection nearest to the projected target, and whether one exists."""
    with np.errstate(invalid="ignore"):
        d2 = ((du - u_t[:, None, :]) ** 2).sum(-1)
        ok = dval & np.isfinite(d2)
        if radius is not None:
            ok &= d2 <= radius**2
    return np.argmin(np.where(ok, d2, np.inf), axis=1), ok.any(axis=1)


def b3_track(
    frame_start: ArrayLike,
    n_frames: ArrayLike,
    u_target: ArrayLike,
    det_u: ArrayLike,
    det_box: ArrayLike,
    det_valid: ArrayLike,
    cfg: B3Config | None = None,
) -> I64:
    """B3 on arrays: lock by lowest image-plane error, then hold by 2D IoU tracking.

    The lock frame is the first frame of an episode with at least one valid detection;
    there the committed ID goes to the detection nearest to ``u_target`` (optionally within
    ``cfg.lock_radius_px``). From then on it stays with that detection's 2D track
    (:class:`B3Config`).

    Args:
        frame_start, n_frames: per-episode frame rows (frames of an episode consecutive,
            in time order), ``(E,)``.
        u_target: projected G estimate of the target per frame, ``(F, 2)`` px.
        det_u, det_box, det_valid: detections per frame, ``(F, M, 2)``, ``(F, M, 4)``,
            ``(F, M)``.
        cfg: :class:`B3Config`.

    Returns:
        ``(F,)`` detection column carrying the committed ID per frame (-1 = none).
    """
    cfg = B3Config() if cfg is None else cfg
    start = np.asarray(frame_start, dtype=np.int64)
    nf = np.asarray(n_frames, dtype=np.int64)
    u_t = np.asarray(u_target, dtype=np.float64)
    du = np.asarray(det_u, dtype=np.float64)
    dbox = np.asarray(det_box, dtype=np.float64)
    dval = np.asarray(det_valid, dtype=bool)
    if start.shape[0] == 0:
        return np.full(du.shape[0], -1, dtype=np.int64)
    if cfg.tracker == "single":
        return _b3_single(start, nf, u_t, du, dbox, dval, cfg)
    return _b3_multi(start, nf, u_t, du, dbox, dval, cfg)


def _b3_single(start: I64, nf: I64, u_t: F64, du: F64, dbox: F64, dval: B, cfg: B3Config) -> I64:
    """Single-target variant: follow the committed box by its best-IoU detection."""
    E = start.shape[0]
    col = np.full(du.shape[0], -1, dtype=np.int64)
    locked = np.zeros(E, dtype=bool)
    lost = np.zeros(E, dtype=bool)
    box = np.full((E, 4), np.nan)
    coast = np.zeros(E, dtype=np.int64)
    for k in range(int(nf.max())):
        eps = np.flatnonzero(nf > k)
        rows = start[eps] + k
        just = np.zeros(eps.size, dtype=bool)
        cand = ~locked[eps]
        if cand.any():
            r1 = rows[cand]
            j, hit = _lock_choice(u_t[r1], du[r1], dval[r1], cfg.lock_radius_px)
            e1 = eps[cand][hit]
            col[r1[hit]] = j[hit]
            box[e1] = dbox[r1[hit], j[hit]]
            locked[e1] = True
            lost[e1] = False
            coast[e1] = 0
            just[np.flatnonzero(cand)[hit]] = True
        trk = locked[eps] & ~lost[eps] & ~just
        if trk.any():
            e2, r2 = eps[trk], rows[trk]
            iou = np.where(dval[r2], box_iou(box[e2][:, None, :], dbox[r2]), -1.0)
            j = np.argmax(iou, axis=1)
            best = iou[np.arange(j.size), j]
            hit = best >= cfg.iou_min
            col[r2[hit]] = j[hit]
            box[e2[hit]] = dbox[r2[hit], j[hit]]
            coast[e2[hit]] = 0
            miss = e2[~hit]
            coast[miss] += 1
            gone = miss[coast[miss] > cfg.max_coast]
            lost[gone] = True
            if cfg.reacquire:
                locked[gone] = False
    return col


def _b3_multi(start: I64, nf: I64, u_t: F64, du: F64, dbox: F64, dval: B, cfg: B3Config) -> I64:
    """SORT-style IoU tracker over every detection; the committed ID stays on its track."""
    E = start.shape[0]
    M = dval.shape[1]
    # A track is matched or created at most M times per frame and lives at most
    # max_coast frames unmatched, so M (max_coast + 1) slots never overflow.
    T = max(1, M * (cfg.max_coast + 1))
    col = np.full(du.shape[0], -1, dtype=np.int64)
    tbox = np.full((E, T, 4), np.nan)
    alive = np.zeros((E, T), dtype=bool)
    coast = np.zeros((E, T), dtype=np.int64)
    committed = np.full(E, -1, dtype=np.int64)  # track slot of the committed ID (-1: none)
    ever = np.zeros(E, dtype=bool)  # locked at least once
    for k in range(int(nf.max())):
        eps = np.flatnonzero(nf > k)
        rows = start[eps] + k
        n = eps.size
        ar = np.arange(n)
        val = dval[rows]
        al = alive[eps]
        # 1) optimal IoU matching of the live tracks (maximum summed IoU, IoU >= iou_min)
        iou = box_iou(tbox[eps][:, :, None, :], dbox[rows][:, None, :, :])
        ok = al[:, :, None] & val[:, None, :] & (iou >= cfg.iou_min)
        a = assign_dp(np.where(ok, -iou, np.inf))  # (n, T) detection or -1
        matched = a >= 0
        ii, tt = np.nonzero(matched)
        jj = a[ii, tt]
        tbox[eps[ii], tt] = dbox[rows[ii], jj]
        co = np.where(matched, 0, coast[eps] + al)
        al = al & (co <= cfg.max_coast)
        track_of_det = np.full((n, M), -1, dtype=np.int64)
        track_of_det[ii, jj] = tt
        # 2) unmatched detections start tracks in free slots
        new = val & (track_of_det < 0)
        if new.any():
            free_order = np.argsort(al, axis=1, kind="stable")  # free slots first
            rank = np.cumsum(new, axis=1) - 1
            ni, nj = np.nonzero(new)
            slot = free_order[ni, rank[ni, nj]]
            if al[ni, slot].any():  # cannot happen with T = M (max_coast + 1)
                raise RuntimeError("B3 track table overflow")
            track_of_det[ni, nj] = slot
            tbox[eps[ni], slot] = dbox[rows[ni], nj]
            al[ni, slot] = True
            co[ni, slot] = 0
        alive[eps] = al
        coast[eps] = co
        # 3) the committed ID: attached where its track matched, lost when the track died
        cm = committed[eps]
        has = cm >= 0
        j_c = np.where(has, a[ar, np.maximum(cm, 0)], -1)
        col[rows] = j_c
        died = has & ~al[ar, np.maximum(cm, 0)]
        committed[eps[died]] = -1
        # 4) lock: lowest image-plane error at the first frame with a detection
        need = ~ever[eps]
        if cfg.reacquire:
            need |= committed[eps] < 0
        need &= val.any(axis=1)
        if need.any():
            i1 = np.flatnonzero(need)
            r1 = rows[i1]
            j, hit = _lock_choice(u_t[r1], du[r1], dval[r1], cfg.lock_radius_px)
            i1, j = i1[hit], j[hit]
            committed[eps[i1]] = track_of_det[i1, j]
            ever[eps[i1]] = True
            col[rows[i1]] = j
    return col


def run_b3(batch: EpisodeBatch, cfg: B3Config | None = None) -> I64:
    """B3 on a simulated batch; ``(F,)`` committed detection column per frame (-1 = none)."""
    d = batch.detections
    return b3_track(
        batch.frame_start,
        batch.n_frames,
        target_prediction(batch),
        d.u,
        d.box,
        d.valid,
        cfg,
    )


# -------------------------------------------------------------------------------------- B5


def isotropic_entries(
    batch: EpisodeBatch,
    rows: ArrayLike | None = None,
    *,
    with_depth: bool | None = None,
    p_detect: float = 0.9,
) -> EntryBatch:
    """Ledger predictions without covariances (B5 input): ``u_hat``, ``z_hat_s``, validity.

    ``u_hat = pi_W(T_G_W_hat^-1 mu_G)`` and ``z_hat_s = z_hat - kappa_W r`` (README M2) for
    every ledger entry; absent entries and entries behind the camera are invalid.
    """
    r = _rows(batch, rows)
    ep = batch.frames.episode[r]
    led = batch.ledger
    valid = led.in_ledger[ep]
    mu = np.where(valid[..., None], led.mu_G[ep], led.mu_G[ep, :1])
    rad = np.where(valid, led.radius[ep], led.radius[ep, :1])
    p_W = transform_points(inv_se3(batch.frames.T_G_W_hat[r])[:, None], mu)
    front = p_W[..., 2] > _Z_NEAR
    u_hat = batch.cam_W.project(np.where(front[..., None], p_W, 1.0))
    z_s = p_W[..., 2] - batch.config.errors.kappa_W * rad
    return EntryBatch(
        u_hat=u_hat,
        p_vis=1.0,
        P_D=p_detect,
        z_hat_s=z_s if _with_depth(batch, with_depth) else None,
        valid=valid & front,
    )


def b5_columns(
    ent: EntryBatch,
    dets: DetectionBatch,
    sigma_px: float,
    *,
    fx: float,
    cfg: B5Config | None = None,
    depth_range_m: tuple[float, float] = (0.07, 0.5),
) -> I64:
    """B5 assignment of the target entry per frame for one ``sigma_iso`` (px)."""
    cfg = B5Config() if cfg is None else cfg
    a = cfg.assoc
    sigma_z = sigma_px * cfg.depth_ref_m / fx if ent.z_hat_s is not None else None
    s1 = b5_config(
        a.lambda_clut,
        float(sigma_px),
        sigma_z,
        alpha=a.alpha,
        depth_range_m=tuple(depth_range_m),
        posterior_outputs=False,
    )
    return stage1(ent, dets, s1).assignment[:, TARGET].copy()


def run_b5(
    batch: EpisodeBatch,
    sigma_px: float,
    cfg: B5Config | None = None,
    *,
    with_depth: bool | None = None,
) -> I64:
    """B5 with a given ``sigma_iso`` on a batch; ``(F,)`` committed column (-1 = none)."""
    return run_b5_sigmas(batch, (sigma_px,), cfg, with_depth=with_depth)[0]


def run_b5_sigmas(
    batch: EpisodeBatch,
    sigmas_px: tuple[float, ...] | list[float],
    cfg: B5Config | None = None,
    *,
    with_depth: bool | None = None,
) -> list[I64]:
    """B5 on a batch for several ``sigma_iso`` values, one ``(F,)`` committed column each.

    The runner evaluates a cell at the pooled ``sigma_iso`` of every variant that contains
    it and at the per-cell diagnostic value (ADR-070 D3); the entries and detections are
    built once and shared by the values.
    """
    cfg = B5Config() if cfg is None else cfg
    wd = _with_depth(batch, with_depth)
    ent = isotropic_entries(batch, with_depth=wd, p_detect=cfg.assoc.p_detect)
    dets = batch.detection_batch(with_depth=wd)
    return [
        b5_columns(
            ent,
            dets,
            s,
            fx=batch.cam_W.fx,
            cfg=cfg,
            depth_range_m=batch.config.detection.w_depth_range,
        )
        for s in sigmas_px
    ]


@dataclass(frozen=True)
class B5Tuning:
    """Result of the B5 tuning on held-out episodes (README section 9; ADR-070 D3, D4).

    The same type holds a per-cell tuning (one cell's counts; the :data:`B5_CELL`
    diagnostic) and a pooled one (counts summed over a group's rho levels, the value B5
    uses; :func:`tune_b5_pooled`).

    Attributes:
        sigma_grid_px: the grid; wrong, miss: counts per grid value; n: tuning episodes
            (summed over the pooled cells for a pooled tuning).
        index: chosen grid index; sigma_px: the chosen ``sigma_iso``.
        mr_tolerance: the MR guard used.
    """

    sigma_grid_px: tuple[float, ...]
    wrong: tuple[int, ...]
    miss: tuple[int, ...]
    n: int
    index: int
    mr_tolerance: float

    @property
    def sigma_px(self) -> float:
        return float(self.sigma_grid_px[self.index])

    def table(self) -> list[dict[str, float]]:
        """Rows ``sigma_px, n, wrong, miss, WTR, MR, chosen`` for the reports."""
        return [
            {
                "sigma_px": s,
                "n": self.n,
                "wrong": w,
                "miss": m,
                "WTR": w / self.n if self.n else float("nan"),
                "MR": m / self.n if self.n else float("nan"),
                "chosen": int(i == self.index),
            }
            for i, (s, w, m) in enumerate(
                zip(self.sigma_grid_px, self.wrong, self.miss, strict=True)
            )
        ]


def select_sigma(
    wrong: ArrayLike, miss: ArrayLike, n: int, sigma_grid_px: ArrayLike, mr_tolerance: float
) -> int:
    """Index of the chosen ``sigma_iso`` (ADR-070 D4): lowest WTR among the grid values whose
    MR is within ``mr_tolerance`` of the lowest MR on the grid, then lowest MR, then the
    smallest sigma. With pooled counts (:func:`pool_tuning_counts`) every rate is a pooled
    rate (ADR-070 D3)."""
    w = np.asarray(wrong, dtype=np.int64)
    m = np.asarray(miss, dtype=np.int64)
    s = np.asarray(sigma_grid_px, dtype=np.float64)
    if not (w.shape == m.shape == s.shape) or w.size == 0:
        raise ValueError("wrong, miss and sigma_grid_px must be non-empty and aligned")
    if n <= 0:
        raise ValueError("need at least one tuning episode")
    mr = m / n
    idx = np.flatnonzero(mr <= mr.min() + mr_tolerance + 1e-12)
    order = np.lexsort((s[idx], m[idx], w[idx]))
    return int(idx[order[0]])


def b5_tuning_counts(
    batch: EpisodeBatch, cfg: B5Config | None = None, *, with_depth: bool | None = None
) -> tuple[I64, I64, int]:
    """Wrong-twin and miss counts of B5 on ``batch`` for every grid value."""
    cfg = B5Config() if cfg is None else cfg
    wd = _with_depth(batch, with_depth)
    ent = isotropic_entries(batch, with_depth=wd, p_detect=cfg.assoc.p_detect)
    dets = batch.detection_batch(with_depth=wd)
    wrong, miss = [], []
    for s in cfg.sigma_grid_px:
        col = b5_columns(
            ent,
            dets,
            s,
            fx=batch.cam_W.fx,
            cfg=cfg,
            depth_range_m=batch.config.detection.w_depth_range,
        )
        c = count(score_batch(batch, col))
        wrong.append(c.wrong)
        miss.append(c.miss)
    return np.asarray(wrong), np.asarray(miss), batch.n_episodes


def tune_b5_from_counts(
    wrong: ArrayLike, miss: ArrayLike, n: int, cfg: B5Config | None = None
) -> B5Tuning:
    """:class:`B5Tuning` from (summed) tuning counts."""
    cfg = B5Config() if cfg is None else cfg
    w = np.asarray(wrong, dtype=np.int64)
    m = np.asarray(miss, dtype=np.int64)
    i = select_sigma(w, m, n, cfg.sigma_grid_px, cfg.mr_tolerance)
    return B5Tuning(
        sigma_grid_px=tuple(cfg.sigma_grid_px),
        wrong=tuple(int(x) for x in w),
        miss=tuple(int(x) for x in m),
        n=int(n),
        index=i,
        mr_tolerance=cfg.mr_tolerance,
    )


def pool_tuning_counts(parts: Iterable[tuple[ArrayLike, ArrayLike, int]]) -> tuple[I64, I64, int]:
    """Sum B5 tuning counts ``(wrong, miss, n)`` over cells (ADR-070 D3, pooled over rho).

    The counts are additive: pooling the chunks of one cell gives that cell's counts, and
    pooling cells gives counts whose WTR and MR are the rates over every pooled tuning
    episode. Every part must hold one count per grid value.
    """
    wrong: I64 | None = None
    miss: I64 | None = None
    n = 0
    for w_part, m_part, n_part in parts:
        w = np.asarray(w_part, dtype=np.int64)
        m = np.asarray(m_part, dtype=np.int64)
        if w.ndim != 1 or w.shape != m.shape:
            raise ValueError("wrong and miss must be 1-d and aligned")
        if int(n_part) < 0 or (w < 0).any() or (m < 0).any():
            raise ValueError("tuning counts must be non-negative")
        if wrong is None or miss is None:
            wrong, miss = w.copy(), m.copy()
        elif w.shape != wrong.shape:
            raise ValueError("every part needs one count per grid value")
        else:
            wrong += w
            miss += m
        n += int(n_part)
    if wrong is None or miss is None:
        raise ValueError("need at least one part to pool")
    return wrong, miss, n


def tune_b5_pooled(
    parts: Iterable[tuple[ArrayLike, ArrayLike, int]], cfg: B5Config | None = None
) -> B5Tuning:
    """B5 tuning of one (variant, ``sigma_z^G``, speed, wrist) group (ADR-070 D3): the D4
    criterion (:func:`select_sigma`) applied to the counts pooled over the group's cells."""
    wrong, miss, n = pool_tuning_counts(parts)
    return tune_b5_from_counts(wrong, miss, n, cfg)


def tune_b5(
    batches: list[EpisodeBatch], cfg: B5Config | None = None, *, with_depth: bool | None = None
) -> B5Tuning:
    """Tune ``sigma_iso`` on held-out batches (purpose ``tune``; README section 9)."""
    cfg = B5Config() if cfg is None else cfg
    if not batches:
        raise ValueError("need at least one tuning batch")
    if any(b.purpose == "eval" for b in batches):
        raise ValueError("B5 must be tuned on held-out episodes, not on the eval stream")
    tot_w = np.zeros(len(cfg.sigma_grid_px), dtype=np.int64)
    tot_m = np.zeros_like(tot_w)
    n = 0
    for b in batches:
        w, m, k = b5_tuning_counts(b, cfg, with_depth=with_depth)
        tot_w += w
        tot_m += m
        n += k
    return tune_b5_from_counts(tot_w, tot_m, n, cfg)


# ------------------------------------------------------------------------------------- B5p


def _b5p_inputs(
    batch: EpisodeBatch, rows: I64, with_depth: bool, cfg: B5pConfig
) -> tuple[EntryBatch, DetectionBatch]:
    """M2 entries and detections of ``rows`` with B5p's noise floors applied."""
    proj, valid = batch.projection(rows, with_depth=with_depth)
    ent = EntryBatch.from_projection(proj, 1.0, cfg.assoc.p_detect, valid & (proj.z_hat > _Z_NEAR))
    if with_depth and cfg.floor_z_m > 0.0 and ent.S_indep is not None:
        S = np.array(ent.S_indep, copy=True)
        S[..., 2, 2] = np.maximum(S[..., 2, 2], cfg.floor_z_m**2)
        ent = dataclasses.replace(ent, S_indep=S)
    dets = batch.detection_batch(rows, with_depth=with_depth)
    R = np.array(dets.R[:1, :1], copy=True)  # one shared R_det
    d = np.arange(2)
    R[..., d, d] = np.maximum(R[..., d, d], cfg.floor_px**2)
    dets = DetectionBatch(u=dets.u, R=R[0, 0], z=dets.z, valid=dets.valid)
    return ent, dets


def carry_prior(
    c_hat: ArrayLike, Sigma_post: ArrayLike, Sigma_c: ArrayLike, latency: slice
) -> tuple[F64, F64]:
    """Next frame's prior of the common correction (README M5, carried state).

    The static parts keep their posterior (constant within an episode, so no process
    noise); the latency entry, whose jitter is redrawn every frame, is reset to its prior
    mean 0 and variance with zero cross-covariance.
    """
    c = np.array(c_hat, dtype=np.float64, copy=True)
    P = np.array(Sigma_post, dtype=np.float64, copy=True)
    Sc = np.asarray(Sigma_c, dtype=np.float64)
    c[..., latency] = 0.0
    P[..., latency, :] = 0.0
    P[..., :, latency] = 0.0
    P[..., latency, latency] = Sc[latency, latency]
    return c, P


def run_b5p(
    batch: EpisodeBatch,
    cfg: B5pConfig | None = None,
    *,
    with_depth: bool | None = None,
    block: int = 4096,
) -> I64:
    """B5p on a batch; ``(F,)`` committed detection column per frame (-1 = none)."""
    cfg = B5pConfig() if cfg is None else cfg
    wd = _with_depth(batch, with_depth)
    a = cfg.assoc
    s1 = b5p_config(
        a.lambda_clut,
        n_iter=cfg.n_iter,
        alpha=a.alpha,
        depth_range_m=tuple(batch.config.detection.w_depth_range),
        posterior_outputs=cfg.carry,
    )
    F = batch.n_frames_total
    col = np.full(F, -1, dtype=np.int64)
    if not cfg.carry:
        for k in range(0, F, block):
            rows = np.arange(k, min(k + block, F))
            ent, dets = _b5p_inputs(batch, rows, wd, cfg)
            col[rows] = stage1(ent, dets, s1).assignment[:, TARGET]
        return col
    model = batch.error_model()
    Sigma_c = model.Sigma_c()
    lat = model.c_slices()["latency"]
    E = batch.n_episodes
    c = np.zeros((E, model.n_c))
    P = np.broadcast_to(Sigma_c, (E, model.n_c, model.n_c)).copy()
    for k in range(int(batch.n_frames.max())):
        eps = np.flatnonzero(batch.n_frames > k)
        rows = batch.frame_start[eps] + k
        ent, dets = _b5p_inputs(batch, rows, wd, cfg)
        res = stage1(ent, dets, s1, c0=c[eps], P0=P[eps])
        col[rows] = res.assignment[:, TARGET]
        assert res.c_hat is not None and res.Sigma_c_post is not None
        c[eps], P[eps] = carry_prior(res.c_hat, res.Sigma_c_post, Sigma_c, lat)
    return col


# ---------------------------------------------------------------------------------- driver


def run_baselines(
    batch: EpisodeBatch,
    *,
    b5_sigma_px: float,
    cfg: BaselineConfig | None = None,
    with_depth: bool | None = None,
    b3_column: I64 | None = None,
) -> dict[str, I64]:
    """Committed detection columns of B3, B5 and B5p on one batch and wrist sensor.

    ``b3_column`` reuses a B3 result (B3 does not depend on the wrist sensor).
    """
    cfg = BaselineConfig() if cfg is None else cfg
    return {
        "B3": run_b3(batch, cfg.b3) if b3_column is None else b3_column,
        "B5": run_b5(batch, b5_sigma_px, cfg.b5, with_depth=with_depth),
        "B5p": run_b5p(batch, cfg.b5p, with_depth=with_depth),
    }
