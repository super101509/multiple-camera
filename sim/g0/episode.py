"""G0 simulator episodes: robot errors, G ledger, wrist approach, W frames and detections.

Implements the episode part of README section 9 ("Simulator specification") on top of the
scene of :mod:`sim.g0.world`:

* robot errors drawn per episode: X and Y jointly, the tier-0 flange twist (FK residual)
  and the latency offset ``delta_0 ~ N(delta_hat, sigma_offset^2)``; latency jitter per
  frame, ``delta = delta_0 + N(0, sigma_jitter^2)`` (:func:`draw_robot_errors`; from the
  prior model, or from the measured errors of :mod:`sim.g0.measured`, ADR-070 D12, with
  X and Y resampled from the bootstrap replicates);
* the G measurement ledger: the true centre plus Gaussian noise in the G optical frame
  (axial std ``sigma_z(D)``, lateral 2 px of mask-centroid noise), with the M1
  back-projected covariance ``Sigma_G = J_bp diag(s_u^2, s_v^2, s_z^2) J_bp^T`` (README M1);
* the wrist motion: an IK-feasible pre-pose with the target inside the W field of view and a
  straight approach to a 0.15 m standoff, aimed at the G estimate, at the cell's speed
  (:mod:`dpt.platform.reach`);
* W frames at 30 Hz rendered through the *true* chain
  ``T_G_W = Y_true fk(q(t - delta_true)) Exp(xi_E) X_true``, while a method only knows
  ``Y_hat``, ``X_hat``, ``delta_hat`` and the joint log ``q`` (:class:`Frames`);
* oracle wrist detections: the projected visible centre plus 2 px noise, detected with a
  probability that depends on the visible fraction, an RGB-D surface depth with D405-like
  noise, the ground-truth fruit id and a box for IoU tracking (:class:`Detections`);
* events (README section 8): ``t_0``, the first frame with ``nu_W(target) >= 0.25`` and
  ``A_W >= 1024 px``; the act frame (the terminal frame in approach-only mode); and the
  approach angle and handoff distance as recorded factors (:class:`Events`).

Everything is vectorised over the episodes of a chunk; frames are stored flattened
(ragged), with ``EpisodeBatch.frame_start`` and ``n_frames`` per episode. Every random
draw comes from one generator seeded by :func:`sim.g0.config.chunk_seed` (configuration
hash, cell, purpose, chunk), so a chunk is reproducible and chunks can run in parallel
processes. Choices README section 9 leaves open are listed in ``sim/g0/SPEC.md``
("Episode").

Pre-registration discipline (README section 9): :func:`generate_episodes` calls
:func:`sim.g0.config.check_prereg`, which refuses realistic-noise cells with ``rho < 3``
until the ``prereg/g0`` tag exists.
"""

from __future__ import annotations

import argparse
import dataclasses
import sys
import time
from dataclasses import dataclass
from typing import ClassVar

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.assoc.per_frame import DetectionBatch, EntryBatch
from dpt.core.camera import PinholeCamera
from dpt.core.se3 import exp_se3, inv_se3, transform_points
from dpt.platform.reach import (
    NO_PREPOSE,
    ApproachPlan,
    check_view,
    evaluate_views,
    pan_axis_xy,
    plan_approach,
    view_angles,
)
from dpt.platform.so101 import SO101, default_so101, solve_look_at
from dpt.prior.errors import ErrorModel
from dpt.prior.projection import Projection, project_entries
from sim.g0.config import (
    SPEED_LEVELS,
    VARIANTS,
    Cell,
    ErrorConfig,
    SimConfig,
    check_prereg,
    chunk_seed,
    chunk_sizes,
    unique_generation_units,
)
from sim.g0.world import (
    TARGET,
    Visibility,
    World,
    angle_between,
    concat_rows,
    cone_directions,
    fruit_in_camera,
    generate_worlds,
    occluder_mask,
    take_rows,
    visibility,
)

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]
B = NDArray[np.bool_]


# ----------------------------------------------------------------------------- error draws


def psd_factor(cov: ArrayLike) -> F64:
    """``L`` with ``L L^T = cov`` for a symmetric positive semi-definite ``cov`` (eigh-based,
    so zero blocks, as in the zero-noise configuration, are allowed)."""
    cov = np.asarray(cov, dtype=np.float64)
    lam, V = np.linalg.eigh(0.5 * (cov + cov.T))
    return V * np.sqrt(np.clip(lam, 0.0, None))


def _t_factor(shape: tuple[int, ...], rng: np.random.Generator, errors: ErrorConfig) -> F64:
    """Per-vector multiplier: 1 (Gaussian) or ``sqrt((nu - 2) / g)``, ``g ~ chi2_nu``."""
    if errors.distribution != "student_t":
        return np.ones(shape)
    nu = errors.t_dof
    return np.sqrt((nu - 2.0) / rng.chisquare(nu, shape))


def draw_vectors(L: ArrayLike, n: int, rng: np.random.Generator, errors: ErrorConfig) -> F64:
    """``n`` zero-mean error vectors with covariance ``L L^T``, ``(n, d)``.

    Gaussian, or (``errors.distribution == "student_t"``) multivariate Student-t with
    ``errors.t_dof`` degrees of freedom scaled to the same covariance (README section 9
    robustness variant): ``x = L z sqrt((nu - 2) / g)`` with one ``g ~ chi2_nu`` per vector.
    """
    L = np.atleast_2d(np.asarray(L, dtype=np.float64))
    x = rng.standard_normal((n, L.shape[1])) @ L.T
    return x * _t_factor((n,), rng, errors)[:, None]


def draw_scaled(std: ArrayLike, rng: np.random.Generator, errors: ErrorConfig) -> F64:
    """Independent error vectors with per-component stds ``std`` (``(..., d)``).

    One Student-t mixing variable per vector (last axis) when the variant asks for it.
    """
    std = np.asarray(std, dtype=np.float64)
    x = rng.standard_normal(std.shape) * std
    return x * _t_factor(std.shape[:-1], rng, errors)[..., None]


# ------------------------------------------------------------------------------- dataclasses


@dataclass(frozen=True, eq=False)
class ChainErrors:
    """True robot-side errors of every episode (README sections 5, 6 M2 and 9), ``(E, ...)``.

    A method knows ``X_hat`` (the nominal mount), ``Y_hat`` and ``delta_hat``; the truth is
    ``X_true = X_hat Exp(xi_X)``, ``Y_true = Y_hat Exp(xi_Y)`` (README section 4 right
    perturbations; ``Y_true`` is the placed G pose of :class:`~sim.g0.world.World`), the
    flange pose ``fk(q) Exp(xi_E)`` (FK tier 0) and the latency
    ``delta_true = delta_hat + delta_offset + jitter`` (jitter per frame, see
    :class:`Frames`). With the depth-scale error ``s_G`` (true centre ``(1 + s_G) mu_G``)
    these form README M2's shared-error vector ``c`` (:meth:`EpisodeBatch.c_true`).

    Attributes:
        xi_X, xi_Y, xi_E: twists ``[rho; theta]``, ``(E, 6)``.
        delta_offset: ``delta_0 - delta_hat`` per episode, ``(E,)`` s.
        delta_hat: the methods' latency estimate, ``(E,)`` s.
        s_G: relative G depth-scale error, ``(E,)``.
        X_hat, X_true, Y_hat, Y_true: ``(E, 4, 4)`` poses (``X = T_E_W``, ``Y = T_G_B``).
    """

    xi_X: F64
    xi_Y: F64
    xi_E: F64
    delta_offset: F64
    delta_hat: F64
    s_G: F64
    X_hat: F64
    X_true: F64
    Y_hat: F64
    Y_true: F64


@dataclass(frozen=True, eq=False)
class Ledger:
    """The G ledger at selection time (README M1 and section 9), ``(E, N, ...)``.

    Entry ``i`` is fruit slot ``i`` of the world (entry 0 = the selected target ``f*``).

    Attributes:
        in_ledger: entry exists, ``(E, N)``; the target always, other fruit with
            probability ``p_det(nu_G)`` (SPEC.md); absent entries hold NaN.
        mu_G: measured centres in G, ``(E, N, 3)`` m.
        Sigma_G: M1 covariances in G, ``(E, N, 3, 3)`` m^2 (fruit-specific part).
        radius: estimated fruit radius ``r_i`` (M2 depth row), ``(E, N)`` m.
        centre_G_true: true centres in G, ``(E, N, 3)`` m (all valid fruit).
        sigma_axial: axial std the noise was drawn with, ``(E, N)`` m (at the true depth).
        noise: drawn ``(du px, dv px, dz m)``, ``(E, N, 3)``.
    """

    in_ledger: B
    mu_G: F64
    Sigma_G: F64
    radius: F64
    centre_G_true: F64
    sigma_axial: F64
    noise: F64


@dataclass(frozen=True, eq=False)
class Approach:
    """Pre-pose and straight approach of every episode (README section 9), ``(E, ...)``.

    The W optical centre moves from the pre-pose centre on a straight line to the standoff
    point ``aim - standoff * view_dir`` while looking at ``aim`` (the G estimate of the
    target in B, ``Y_hat^-1 mu_G[target]``), at the cell's speed
    (:func:`dpt.platform.reach.plan_approach`). The plan arrays are those of
    :class:`~dpt.platform.reach.ApproachPlan` (:meth:`plan` rebuilds it).

    Attributes:
        aim_B: aim point, ``(E, 3)`` m.
        q_pre: pre-pose, ``(E, 5)`` rad.
        view_dir_B: commanded viewing and approach direction ``unit(aim - c_0)``, ``(E, 3)``;
            its angle to the true G optical axis is the episode's approach angle.
        pre_distance: aim distance of the pre-pose, ``(E,)`` m.
        source: 0 = the natural view of :class:`~sim.g0.world.World` re-aimed at the G
            estimate, ``r >= 1`` = found in cone round ``r``, -1 = none (SPEC.md).
        feasible, reason: plan status and :mod:`dpt.platform.reach` reason flags.
        q_knots, dq_ds, start_centre, end_centre, look_start, length, duration,
        max_pos_dev, max_ang_dev, joint_rate: per-episode plan arrays.
        s_knots, speed: shared by the batch.
    """

    _static_fields: ClassVar[tuple[str, ...]] = ("s_knots", "speed")

    aim_B: F64
    q_pre: F64
    view_dir_B: F64
    pre_distance: F64
    source: I64
    feasible: B
    reason: I64
    q_knots: F64
    dq_ds: F64
    start_centre: F64
    end_centre: F64
    look_start: F64
    length: F64
    duration: F64
    max_pos_dev: F64
    max_ang_dev: F64
    joint_rate: F64
    s_knots: F64
    speed: float

    def plan(self) -> ApproachPlan:
        """The :class:`~dpt.platform.reach.ApproachPlan` of these episodes."""
        return ApproachPlan(
            feasible=self.feasible,
            reason=self.reason,
            speed=self.speed,
            s_knots=self.s_knots,
            q_knots=self.q_knots,
            dq_ds=self.dq_ds,
            start_centre=self.start_centre,
            end_centre=self.end_centre,
            look_start=self.look_start,
            aim=self.aim_B,
            length=self.length,
            duration=self.duration,
            max_pos_dev=self.max_pos_dev,
            max_ang_dev=self.max_ang_dev,
            joint_rate=self.joint_rate,
        )


@dataclass(frozen=True, eq=False)
class Frames:
    """Every W frame of a batch, flattened over episodes (README section 9), ``(F, ...)``.

    Frame ``k`` of episode ``e`` is taken at ``t_k = phase_e + k / fps`` (s after the start
    of the motion); the last approach frame is the first one with ``t_k >= duration``.

    Method inputs (what a baseline may use): ``q_hat``, ``qdot_hat`` (the joint log
    interpolated at ``t - delta_hat``), ``T_B_E_hat``, ``J_b_hat``, ``T_G_W_hat``
    (``Y_hat fk(q_hat) X_hat``), plus the ledger, the intrinsics and the detections.
    Ground truth (scoring and diagnostics only): ``q_true`` at ``t - delta_true``,
    ``T_B_W_true``, ``T_G_W_true`` and the W visibility ``vis`` of every fruit slot.

    Attributes:
        episode, index: episode and frame number, ``(F,)``.
        t: frame time, ``(F,)`` s; delta_true: true latency, ``(F,)`` s.
        moving: the arm moves at ``t - delta_hat``; is_act: the act (terminal) frame.
    """

    episode: I64
    index: I64
    t: F64
    delta_true: F64
    q_hat: F64
    qdot_hat: F64
    q_true: F64
    T_B_E_hat: F64
    J_b_hat: F64
    T_G_W_hat: F64
    T_B_W_true: F64
    T_G_W_true: F64
    moving: B
    is_act: B
    vis: Visibility


@dataclass(frozen=True, eq=False)
class Detections:
    """Oracle wrist detections per frame, ``(F, M, ...)`` (README section 9).

    Columns are shuffled per frame so that the column order carries no identity; padding
    columns have ``valid = False``.

    Attributes:
        u: detected centre (visible centre + noise), ``(F, M, 2)`` px.
        z: RGB-D surface depth with noise, ``(F, M)`` m (NaN: no valid depth).
        valid: real detection, ``(F, M)``.
        fruit: ground-truth fruit slot, ``(F, M)`` (-1: clutter or padding).
        box: box of the visible part shifted by the centre noise, ``(F, M, 4)``
            ``(u0, v0, u1, v1)`` px, for 2D IoU tracking.
        u_true: noise-free centre, ``(F, M, 2)`` px; nu: visible fraction, ``(F, M)``.
        sigma_px: isotropic detection std (``R_det = sigma_px^2 I``), shared.
    """

    _static_fields: ClassVar[tuple[str, ...]] = ("sigma_px",)

    u: F64
    z: F64
    valid: B
    fruit: I64
    box: F64
    u_true: F64
    nu: F64
    sigma_px: float


@dataclass(frozen=True, eq=False)
class Events:
    """Per-episode events and recorded factors (README sections 8 and 9), ``(E,)``.

    Attributes:
        t0_frame: README section 8 handoff ``t_0``: first frame with
            ``nu_W(target) >= 0.25`` and ``A_W >= 1024 px`` (-1: never).
        act_frame: the act frame, the terminal frame of the approach-only mode.
        t0_time, act_time: their times, s (NaN if absent).
        handoff_distance: true W centre to target centre at ``t_0``, m (NaN if no ``t_0``).
        start_distance: true W centre to target centre at frame 0, m.
        approach_angle: drawn angle between the commanded W viewing direction and the true
            G optical axis, rad (exact; README sections 5 and 9).
        angle_axis_t0: realised angle between the true W optical axis at ``t_0`` and the G
            optical axis, rad; angle_ray_t0: the same for the ray from W to the target.
        min_clearance: smallest distance from the true W optical centre to a fruit surface
            (centre distance minus largest semi-axis) over the frames, m.
    """

    t0_frame: I64
    act_frame: I64
    t0_time: F64
    act_time: F64
    handoff_distance: F64
    start_distance: F64
    approach_angle: F64
    angle_axis_t0: F64
    angle_ray_t0: F64
    min_clearance: F64


@dataclass(frozen=True, eq=False)
class EpisodeBatch:
    """A batch of ``E`` simulated handoff episodes of one grid cell (README section 9).

    Episode-level data: ``world`` (scene and G pose), ``chain`` (robot errors), ``ledger``
    (G measurement), ``approach`` (wrist plan), ``events``; frame-level data (flattened):
    ``frames`` and ``detections`` with ``frame_start``/``n_frames`` per episode.

    ``attempt`` is the regeneration round in which an episode was accepted and
    ``n_rejected`` the number of drawn episodes without a feasible approach (regenerated).
    """

    cell: Cell
    config: SimConfig
    config_hash: str
    purpose: str
    chunk: int
    cam_W: PinholeCamera
    cam_G: PinholeCamera
    world: World
    chain: ChainErrors
    ledger: Ledger
    approach: Approach
    events: Events
    frame_start: I64
    n_frames: I64
    frames: Frames
    detections: Detections
    attempt: I64
    n_rejected: int

    # -- sizes and indexing --------------------------------------------------------------

    @property
    def n_episodes(self) -> int:
        return int(self.frame_start.shape[0])

    @property
    def n_frames_total(self) -> int:
        return int(self.frames.t.shape[0])

    @property
    def n_slots(self) -> int:
        return self.world.n_slots

    def frame_slice(self, e: int) -> slice:
        """Rows of :attr:`frames` and :attr:`detections` that belong to episode ``e``."""
        s = int(self.frame_start[e])
        return slice(s, s + int(self.n_frames[e]))

    def frame_rows(self, episodes: ArrayLike) -> I64:
        """Frame rows of the given episodes, in episode order."""
        ep = np.atleast_1d(np.asarray(episodes, dtype=np.int64))
        n = self.n_frames[ep]
        new_start = np.cumsum(n) - n
        return np.repeat(self.frame_start[ep] - new_start, n) + np.arange(int(n.sum()))

    def frame_of(self, episodes: ArrayLike, k: ArrayLike) -> I64:
        """Frame row of frame number ``k`` of each episode (no bounds check on ``k``)."""
        return self.frame_start[np.asarray(episodes)] + np.asarray(k)

    def take(self, episodes: ArrayLike) -> EpisodeBatch:
        """Sub-batch of the given episodes (re-indexed from 0)."""
        ep = np.atleast_1d(np.asarray(episodes, dtype=np.int64))
        rows = self.frame_rows(ep)
        n = self.n_frames[ep]
        frames = take_rows(self.frames, rows)
        frames = dataclasses.replace(frames, episode=np.repeat(np.arange(ep.size), n))
        return dataclasses.replace(
            self,
            world=take_rows(self.world, ep),
            chain=take_rows(self.chain, ep),
            ledger=take_rows(self.ledger, ep),
            approach=take_rows(self.approach, ep),
            events=take_rows(self.events, ep),
            frame_start=np.cumsum(n) - n,
            n_frames=n.copy(),
            frames=frames,
            detections=take_rows(self.detections, rows),
            attempt=self.attempt[ep],
        )

    # -- method inputs -------------------------------------------------------------------

    def error_model(self) -> ErrorModel:
        """The M2 error model the methods assume (``config.errors.error_model()``)."""
        return self.config.errors.error_model()

    def entry_valid(self, rows: ArrayLike | None = None) -> B:
        """Ledger entries per frame, ``(F, N)`` (target always True)."""
        ep = self.frames.episode if rows is None else self.frames.episode[rows]
        return self.ledger.in_ledger[ep]

    def projection(
        self,
        rows: ArrayLike | None = None,
        *,
        with_depth: bool | None = None,
        model: ErrorModel | None = None,
    ) -> tuple[Projection, B]:
        """M2 prediction of every ledger entry in the frames ``rows`` (default: all).

        Uses only method-side knowledge: ``mu_G``, ``Sigma_G``, ``radius``, ``X_hat``,
        ``Y_hat``, ``fk(q_hat)``, ``J_b(q_hat)`` and ``qdot_hat``. ``with_depth`` defaults to
        the cell's wrist sensor. Absent entries are filled with the target entry and marked
        False in the returned ``(F, N)`` validity mask.
        """
        sel = slice(None) if rows is None else np.asarray(rows)
        fr = self.frames
        ep = fr.episode[sel]
        valid = self.ledger.in_ledger[ep]
        mu = np.where(valid[..., None], self.ledger.mu_G[ep], self.ledger.mu_G[ep, :1])
        Sig = np.where(valid[..., None, None], self.ledger.Sigma_G[ep], self.ledger.Sigma_G[ep, :1])
        rad = np.where(valid, self.ledger.radius[ep], self.ledger.radius[ep, :1])
        depth = self.cell.wrist == "rgbd" if with_depth is None else with_depth
        proj = project_entries(
            mu,
            Sig,
            fr.T_B_E_hat[sel],
            self.chain.X_hat[ep],
            self.chain.Y_hat[ep],
            self.cam_W,
            self.error_model() if model is None else model,
            J_b=fr.J_b_hat[sel],
            q_dot=fr.qdot_hat[sel],
            radius=rad,
            with_depth=depth,
        )
        return proj, valid

    def entry_batch(
        self,
        rows: ArrayLike | None = None,
        *,
        p_vis: ArrayLike = 1.0,
        P_D: ArrayLike = 1.0,
        with_depth: bool | None = None,
        model: ErrorModel | None = None,
    ) -> EntryBatch:
        """:class:`~dpt.assoc.per_frame.EntryBatch` of the frames ``rows`` (M5 stage 1 input).

        ``p_vis`` and ``P_D`` are method choices (defaults 1); see :meth:`projection`.
        """
        proj, valid = self.projection(rows, with_depth=with_depth, model=model)
        return EntryBatch.from_projection(proj, p_vis, P_D, valid)

    def detection_batch(
        self, rows: ArrayLike | None = None, *, with_depth: bool | None = None
    ) -> DetectionBatch:
        """:class:`~dpt.assoc.per_frame.DetectionBatch` of the frames ``rows``.

        ``R = sigma_px^2 I`` (the nominal ``R_det``); ``z`` only with depth (default: the
        cell's wrist sensor; an RGB-only wrist ignores the simulated depth).
        """
        sel = slice(None) if rows is None else np.asarray(rows)
        d = self.detections
        depth = self.cell.wrist == "rgbd" if with_depth is None else with_depth
        R = np.eye(2) * (self.config.errors.det_sigma_px**2)
        return DetectionBatch(u=d.u[sel], R=R, z=d.z[sel] if depth else None, valid=d.valid[sel])

    def c_true(self, rows: ArrayLike | None = None, model: ErrorModel | None = None) -> F64:
        """True shared-error vector ``c`` per frame, ``(F, n_c)`` (README M2 layout).

        ``c = [xi_X; xi_Y; xi_E; delta_true - delta_hat; s_G]`` for the tier-0 model, so that
        :func:`dpt.prior.montecarlo.perturbed_chain` applied to the method's chain reproduces
        the true chain (exactly with ``fk`` and ``q = q_hat``, up to the latency's second
        order).
        """
        model = self.error_model() if model is None else model
        sel = slice(None) if rows is None else np.asarray(rows)
        ep = self.frames.episode[sel]
        sl = model.c_slices()
        c = np.zeros((ep.size, model.n_c))
        c[:, sl["X"]] = self.chain.xi_X[ep]
        c[:, sl["Y"]] = self.chain.xi_Y[ep]
        if "fk_E" in sl:
            c[:, sl["fk_E"]] = self.chain.xi_E[ep]
        c[:, sl["latency"]] = (self.frames.delta_true[sel] - self.chain.delta_hat[ep])[:, None]
        c[:, sl["depth_scale"]] = self.chain.s_G[ep][:, None]
        return c

    def summary(self) -> dict[str, float]:
        """Diagnostics of the batch (means and rates; no association metric)."""
        ev = self.events
        has_t0 = ev.t0_frame >= 0
        hd = ev.handoff_distance[has_t0]
        return {
            "episodes": float(self.n_episodes),
            "frames_per_episode": float(self.n_frames.mean()),
            "rejected_rate": self.n_rejected / max(1, self.n_rejected + self.n_episodes),
            "t0_rate": float(has_t0.mean()),
            "t0_frame_mean": float(ev.t0_frame[has_t0].mean()) if has_t0.any() else np.nan,
            "handoff_distance_median": float(np.median(hd)) if hd.size else np.nan,
            "approach_duration_median": float(np.median(self.approach.duration)),
            "cone_fallback_rate": float((self.approach.source > 0).mean()),
            "target_nu_G_min": float(self.world.nu_G[:, TARGET].min()),
            "detections_per_frame": float(self.detections.valid.sum(1).mean()),
            "min_clearance_min": float(ev.min_clearance.min()),
        }


# ------------------------------------------------------------------------------ generation


def draw_robot_errors(
    err: ErrorConfig, n: int, rng: np.random.Generator
) -> tuple[F64, F64, F64, F64, F64]:
    """Per-episode robot-side draws ``(xi_X, xi_Y, xi_E, delta_offset, s_G)``, ``(n, ...)``.

    README section 9: "Robot errors are drawn per episode for X and Y jointly from the
    measured bootstrap and for the FK residual net of X, Y and measurement noise (M0.5)",
    plus the latency offset (the per-frame jitter is drawn in :func:`simulate_frames`).

    * Prior model (``err.measured is None``; SPEC.md E1): ``[xi_X; xi_Y]`` Gaussian (or
      Student-t, :func:`draw_vectors`) from ``err.Sigma_XY()``. The random calls are the
      ones the simulator has always made, so prior-model streams are unchanged.
    * Measured errors with bootstrap replicates (ADR-070 D12): one row per episode drawn
      with replacement from the centred, ``sqrt(n / (n - 1))``-scaled replicates
      (:meth:`sim.g0.measured.MeasuredErrors.resample_xy`), multiplied by ``err.scale``
      and, for the Student-t variant, by ``sqrt((nu - 2) / g)``, ``g ~ chi2_nu``, one ``g``
      per episode; the covariance is ``scale**2`` times the bootstrap covariance.
    * Measured errors with a covariance: Gaussian (or Student-t) from it, as the prior.

    The flange twist ``xi_E`` (Gaussian from ``err.Sigma_EE()``), the latency offset
    (``err.offset_std``) and the depth-scale error (``err.scale * err.sigma_s``) are drawn
    the same way in every case.
    """
    m = err.measured
    if m is not None and m.xy_rows is not None:
        xy = err.scale * m.resample_xy(n, rng)
        xy = xy * _t_factor((n,), rng, err)[:, None]
    else:
        xy = draw_vectors(psd_factor(err.Sigma_XY()), n, rng, err)
    xi_E = draw_vectors(psd_factor(err.Sigma_EE()), n, rng, err)
    d_off = draw_vectors([[err.offset_std]], n, rng, err)[:, 0]
    s_G = draw_vectors([[err.scale * err.sigma_s]], n, rng, err)[:, 0]
    return xy[:, :6], xy[:, 6:], xi_E, d_off, s_G


def draw_chain_errors(
    world: World, cfg: SimConfig, rng: np.random.Generator, X_hat: ArrayLike
) -> ChainErrors:
    """Per-episode robot errors (README section 9): X and Y jointly, flange twist, offset
    (:func:`draw_robot_errors`), and the poses a method knows and the true ones."""
    E = world.n_episodes
    err = cfg.errors
    xi_X, xi_Y, xi_E, d_off, s_G = draw_robot_errors(err, E, rng)
    X_hat_e = np.broadcast_to(np.asarray(X_hat, dtype=np.float64), (E, 4, 4)).copy()
    Y_true = world.T_G_B.copy()
    return ChainErrors(
        xi_X=xi_X,
        xi_Y=xi_Y,
        xi_E=xi_E,
        delta_offset=d_off,
        delta_hat=np.full(E, err.delta_hat),
        s_G=s_G,
        X_hat=X_hat_e,
        X_true=X_hat_e @ exp_se3(xi_X),
        Y_hat=Y_true @ exp_se3(-xi_Y),
        Y_true=Y_true,
    )


def backprojection_cov(
    cam: PinholeCamera, p: ArrayLike, sigma_px: ArrayLike, sigma_z: ArrayLike
) -> F64:
    """README M1 covariance ``J_bp diag(s_u^2, s_v^2, s_z^2) J_bp^T`` at points ``p``.

    ``p`` is ``(..., 3)`` in the camera frame and
    ``J_bp = d(x, y, z) / d(u, v, z) = [[z/fx, 0, x/z], [0, z/fy, y/z], [0, 0, 1]]``.
    """
    p = np.asarray(p, dtype=np.float64)
    x, y, z = p[..., 0], p[..., 1], p[..., 2]
    J = np.zeros(p.shape[:-1] + (3, 3))
    J[..., 0, 0] = z / cam.fx
    J[..., 0, 2] = x / z
    J[..., 1, 1] = z / cam.fy
    J[..., 1, 2] = y / z
    J[..., 2, 2] = 1.0
    s_px = np.broadcast_to(np.asarray(sigma_px, dtype=np.float64), z.shape)
    d = np.stack([s_px**2, s_px**2, np.broadcast_to(sigma_z, z.shape) ** 2], axis=-1)
    return (J * d[..., None, :]) @ np.swapaxes(J, -1, -2)


def measure_ledger(
    world: World,
    chain: ChainErrors,
    cfg: SimConfig,
    rng: np.random.Generator,
    cam_G: PinholeCamera,
) -> Ledger:
    """G measurement of every fruit (README section 9 "global measurement", README M1)."""
    err, det = cfg.errors, cfg.detection
    E, N = world.n_episodes, world.n_slots
    valid = world.fruit_valid
    cB = np.where(valid[..., None], world.centre_B, 0.0)
    cG = transform_points(chain.Y_true[:, None], cB)
    z = np.where(valid, cG[..., 2], 1.0)
    uv = cam_G.project(np.where(valid[..., None], cG, [0.0, 0.0, 1.0]))
    s_ax = np.where(valid, err.g_axial_std(z), 0.0)
    s_lat = np.full(z.shape, err.g_lateral_std_px)
    noise = draw_scaled(np.stack([s_lat, s_lat, s_ax], -1), rng, err)
    dr = draw_scaled(np.full((E, N, 1), err.radius_std), rng, err)[..., 0]
    u_mem = rng.random((E, N))
    p_meas = cam_G.back_project(uv + noise[..., :2], z + noise[..., 2])
    mu = p_meas / (1.0 + chain.s_G)[:, None, None]
    Sigma = backprojection_cov(cam_G, mu, err.g_lateral_std_px, err.g_axial_std(mu[..., 2]))
    in_l = valid & (u_mem < det.p_det(world.nu_G)) if det.g_detect else valid.copy()
    in_l[:, TARGET] = True
    radius = np.maximum(0.5 * world.d_bar[:, None] + dr, 1e-3)
    nan3 = np.full(3, np.nan)
    return Ledger(
        in_ledger=in_l,
        mu_G=np.where(in_l[..., None], mu, nan3),
        Sigma_G=np.where(in_l[..., None, None], Sigma, np.nan),
        radius=np.where(in_l, radius, np.nan),
        centre_G_true=np.where(valid[..., None], cG, nan3),
        sigma_axial=np.where(valid, s_ax, np.nan),
        noise=noise,
    )


_PLAN_FIELDS = (
    "feasible",
    "reason",
    "q_knots",
    "dq_ds",
    "start_centre",
    "end_centre",
    "look_start",
    "length",
    "duration",
    "max_pos_dev",
    "max_ang_dev",
    "joint_rate",
)


#: Reason flag (beyond those of :mod:`dpt.platform.reach`): the planned W optical-centre
#: path passes closer than ``EpisodeConfig.min_clearance`` to a fruit surface.
FRUIT_CLEARANCE = 512


def path_clearance(c0: ArrayLike, c1: ArrayLike, world: World, rows: ArrayLike) -> F64:
    """Smallest distance from the segments ``c0 -> c1`` (``(n, 3)``) to the fruit surfaces of
    episodes ``rows`` (centre distance minus largest semi-axis), ``(n,)`` m."""
    c0 = np.asarray(c0, dtype=np.float64)
    c1 = np.asarray(c1, dtype=np.float64)
    rows = np.asarray(rows)
    centre = np.nan_to_num(world.centre_B[rows])  # (n, N, 3)
    d = (c1 - c0)[:, None, :]
    L2 = np.maximum(np.einsum("nki,nki->nk", d, d), 1e-18)
    s = np.clip(np.einsum("nki,nki->nk", centre - c0[:, None, :], d) / L2, 0.0, 1.0)
    dist = np.linalg.norm(c0[:, None, :] + s[..., None] * d - centre, axis=-1)
    gap = np.where(world.fruit_valid[rows], dist - world.extent()[rows], np.inf)
    return gap.min(axis=1)


def _check_clearance(
    plan: ApproachPlan, world: World, rows: ArrayLike, min_clearance: float
) -> ApproachPlan:
    gap = path_clearance(plan.start_centre, plan.end_centre, world, rows)
    reason = np.where(gap < min_clearance, plan.reason | FRUIT_CLEARANCE, plan.reason)
    return dataclasses.replace(plan, reason=reason, feasible=reason == 0)


def _store_plan(
    store: dict[str, np.ndarray],
    rows: I64,
    plan: ApproachPlan,
    q_pre: F64,
    view_dir: F64,
    distance: F64,
    source: int,
) -> None:
    for name in _PLAN_FIELDS:
        store[name][rows] = getattr(plan, name)
    store["q_pre"][rows] = q_pre
    store["view_dir_B"][rows] = view_dir
    store["pre_distance"][rows] = distance
    store["source"][rows] = source


def plan_wrist_approaches(
    world: World,
    chain: ChainErrors,
    ledger: Ledger,
    cell: Cell,
    cfg: SimConfig,
    rng: np.random.Generator,
    robot: SO101,
    cam_W: PinholeCamera,
) -> Approach:
    """Pre-pose and approach per episode, aimed at the G estimate (README section 9).

    First candidate: the world's natural wrist view (direction and distance, drawn from the
    reachable set at the true target) re-aimed at the G estimate, solved by warm-started
    look-at IK. The pre-pose must keep the true target inside the W image and depth range
    (README: "with the target inside the W field of view") and the approach must be
    feasible, with the W optical-centre path at least ``min_clearance`` from every fruit
    surface (a collision proxy, SPEC.md). Otherwise up to ``cone_rounds`` rounds of
    ``cone_candidates`` views on the cone of directions at the episode's approach angle
    around the G axis are tried (so the approach angle is kept), with distances from the
    view proposal. Episodes still without
    a feasible approach keep ``feasible = False`` (the caller regenerates them).
    """
    ec = cfg.episode
    view = ec.view
    E, nd, K = world.n_episodes, robot.n_dof, ec.approach.n_knots
    target = world.target_B
    if ec.aim == "g_estimate":
        aim = transform_points(inv_se3(chain.Y_hat), ledger.mu_G[:, TARGET])
    else:
        aim = target.copy()
    store: dict[str, np.ndarray] = {
        "feasible": np.zeros(E, dtype=bool),
        "reason": np.full(E, NO_PREPOSE, dtype=np.int64),
        "q_knots": np.full((E, K, nd), np.nan),
        "dq_ds": np.full((E, K, nd), np.nan),
        "start_centre": np.full((E, 3), np.nan),
        "end_centre": np.full((E, 3), np.nan),
        "look_start": np.full((E, 3), np.nan),
        "length": np.full(E, np.nan),
        "duration": np.full(E, np.nan),
        "max_pos_dev": np.full(E, np.nan),
        "max_ang_dev": np.full(E, np.nan),
        "joint_rate": np.full(E, np.nan),
        "q_pre": np.full((E, nd), np.nan),
        "view_dir_B": np.full((E, 3), np.nan),
        "pre_distance": np.full(E, np.nan),
        "source": np.full(E, -1, dtype=np.int64),
    }
    check = {
        "fov_margin_px": view.fov_margin_px,
        "depth_range": view.depth_range,
        "min_height": view.min_height,
    }

    # natural view, re-aimed at the G estimate
    v, dist = world.view_dir_B, world.view_distance
    res = solve_look_at(robot, aim - dist[:, None] * v, aim, world.view_q, options=ec.warm_ik)
    ok = res.success.copy()
    if ok.any():
        ok[ok] = check_view(robot, res.q[ok], target[ok], cam_W, **check)[0]
    rows = np.flatnonzero(ok)
    if rows.size:
        plan = plan_approach(robot, res.q[rows], aim[rows], cell.speed, config=ec.approach)
        plan = _check_clearance(plan, world, rows, ec.min_clearance)
        _store_plan(store, rows, plan, res.q[rows], v[rows], dist[rows], 0)

    # fallback: views on the approach-angle cone around the G axis
    pan = pan_axis_xy(robot)
    el_lo, el_hi = np.deg2rad(view.elevation_deg)
    rel_lo, rel_hi = np.deg2rad(view.azimuth_rel_deg)
    pending = np.flatnonzero(~store["feasible"])
    for r in range(1, ec.cone_rounds + 1):
        if pending.size == 0:
            break
        rep = np.repeat(pending, ec.cone_candidates)
        phi = rng.uniform(0.0, 2.0 * np.pi, rep.size)
        d = rng.uniform(*view.distance, rep.size)
        vc = cone_directions(world.g_axis_B[rep], world.approach_angle[rep], phi)
        _, rel, el = view_angles(vc, aim[rep], pan)
        keep = (el >= el_lo) & (el <= el_hi) & (rel >= rel_lo) & (rel <= rel_hi)
        rep, vc, d = rep[keep], vc[keep], d[keep]
        if rep.size == 0:
            continue
        ev = evaluate_views(robot, aim[rep], vc, d, targets=target[rep], config=view, camera=cam_W)
        s = np.flatnonzero(ev.success)
        if s.size == 0:
            continue
        plan = plan_approach(robot, ev.q[s], aim[rep[s]], cell.speed, config=ec.approach)
        plan = _check_clearance(plan, world, rep[s], ec.min_clearance)
        f = np.flatnonzero(plan.feasible)
        if f.size == 0:
            continue
        uniq, first = np.unique(rep[s[f]], return_index=True)
        sel = f[first]
        _store_plan(store, uniq, plan.take(sel), ev.q[s[sel]], vc[s[sel]], d[s[sel]], r)
        pending = np.flatnonzero(~store["feasible"])

    return Approach(
        aim_B=aim,
        s_knots=np.linspace(0.0, 1.0, K),
        speed=float(cell.speed),
        **store,
    )


def simulate_frames(
    world: World,
    chain: ChainErrors,
    approach: Approach,
    cfg: SimConfig,
    rng: np.random.Generator,
    robot: SO101,
    cam_W: PinholeCamera,
) -> tuple[I64, I64, Frames]:
    """W frames of every episode at ``fps`` through the true chain (README section 9).

    Returns ``(frame_start, n_frames, frames)``.
    """
    ec, err, wc = cfg.episode, cfg.errors, cfg.world
    E = world.n_episodes
    fps = ec.fps
    dur = approach.duration
    phase = rng.uniform(0.0, 1.0 / fps, E)
    k_act = np.maximum(0, np.ceil((dur - phase) * fps - 1e-9)).astype(np.int64)
    n_frames = k_act + 1 + ec.post_arrival_frames
    start = np.cumsum(n_frames) - n_frames
    F = int(n_frames.sum())
    ep = np.repeat(np.arange(E), n_frames)
    k = np.arange(F) - start[ep]
    t = phase[ep] + k / fps
    jitter = draw_vectors([[err.jitter_std]], F, rng, err)[:, 0]
    delta_true = chain.delta_hat[ep] + chain.delta_offset[ep] + jitter

    plan = approach.plan().take(ep)
    t_hat = (t - chain.delta_hat[ep])[:, None]
    q_hat = plan.q_at(t_hat)[:, 0]
    qdot_hat = plan.qdot_at(t_hat)[:, 0]
    q_true = plan.q_at((t - delta_true)[:, None])[:, 0]

    T_B_E_hat, J_b_hat = robot.fk_and_body_jacobian(q_hat)
    T_G_W_hat = chain.Y_hat[ep] @ T_B_E_hat @ chain.X_hat[ep]
    T_B_W_true = robot.fk(q_true) @ exp_se3(chain.xi_E)[ep] @ chain.X_true[ep]
    T_G_W_true = chain.Y_true[ep] @ T_B_W_true

    Q_B, _ = world.shapes()
    valid = world.fruit_valid[ep]
    centre_B = np.where(world.fruit_valid[..., None], world.centre_B, 0.0)
    cW, QW = fruit_in_camera(inv_se3(T_B_W_true), centre_B[ep], Q_B[ep])
    occl = occluder_mask(world.sep_normal[ep], world.sep_offset[ep], T_B_W_true[:, :3, 3])
    vis = visibility(
        cam_W,
        cW,
        QW,
        valid,
        extent=world.extent()[ep],
        occluders=occl,
        n_samples=wc.n_samples_W,
        z_near=wc.z_near,
        block=1024,
    )
    frames = Frames(
        episode=ep,
        index=k,
        t=t,
        delta_true=delta_true,
        q_hat=q_hat,
        qdot_hat=qdot_hat,
        q_true=q_true,
        T_B_E_hat=T_B_E_hat,
        J_b_hat=J_b_hat,
        T_G_W_hat=T_G_W_hat,
        T_B_W_true=T_B_W_true,
        T_G_W_true=T_G_W_true,
        moving=(t_hat[:, 0] >= 0.0) & (t_hat[:, 0] < dur[ep]),
        is_act=k == k_act[ep],
        vis=vis,
    )
    return start, n_frames, frames


def simulate_detections(
    frames: Frames, cfg: SimConfig, rng: np.random.Generator, cam_W: PinholeCamera
) -> Detections:
    """Oracle wrist detections of every frame (README section 9; SPEC.md "Episode")."""
    det, err = cfg.detection, cfg.errors
    vis = frames.vis
    F, N = vis.nu.shape
    n_clut = det.clutter_max if det.clutter_rate > 0.0 else 0
    M = N + n_clut
    centre = {
        "visible": vis.centre_visible,
        "amodal": vis.centre_amodal,
        "projected": vis.centre_projected,
    }[det.centre]
    ok = np.isfinite(centre).all(-1) & (vis.nu > 0.0)
    hit = (rng.random((F, N)) < det.p_det(vis.nu)) & ok
    noise = rng.standard_normal((F, N, 2)) * err.det_sigma_px
    z_noise = rng.standard_normal((F, N))

    u = np.full((F, M, 2), np.nan)
    z = np.full((F, M), np.nan)
    valid = np.zeros((F, M), dtype=bool)
    fruit = np.full((F, M), -1, dtype=np.int64)
    box = np.full((F, M, 4), np.nan)
    u_true = np.full((F, M, 2), np.nan)
    nu = np.zeros((F, M))
    u[:, :N] = np.where(hit[..., None], centre + noise, np.nan)
    u_true[:, :N] = np.where(hit[..., None], centre, np.nan)
    box[:, :N] = np.where(hit[..., None], vis.box + noise[..., [0, 1, 0, 1]], np.nan)
    zs = vis.z_surface
    zm = zs + z_noise * err.w_depth_noise()(np.nan_to_num(zs, nan=1.0))
    lo, hi = det.w_depth_range
    z[:, :N] = np.where(hit & (zm >= lo) & (zm <= hi), zm, np.nan)
    valid[:, :N] = hit
    fruit[:, :N] = np.where(hit, np.arange(N), -1)
    nu[:, :N] = np.where(hit, vis.nu, 0.0)

    if n_clut:
        n_c = np.minimum(rng.poisson(det.clutter_rate, F), n_clut)
        cu = rng.uniform(0.0, cam_W.width, (F, n_clut))
        cv = rng.uniform(0.0, cam_W.height, (F, n_clut))
        cz = rng.uniform(lo, hi, (F, n_clut))
        on = np.arange(n_clut)[None, :] < n_c[:, None]
        h = 0.5 * det.clutter_box_px
        u[:, N:] = np.where(on[..., None], np.stack([cu, cv], -1), np.nan)
        z[:, N:] = np.where(on, cz, np.nan)
        box[:, N:] = np.where(on[..., None], np.stack([cu - h, cv - h, cu + h, cv + h], -1), np.nan)
        valid[:, N:] = on

    keys = rng.random((F, M)) + 2.0 * ~valid
    order = np.argsort(keys, axis=1, kind="stable")

    def shuf(a: np.ndarray) -> np.ndarray:
        idx = order.reshape(order.shape + (1,) * (a.ndim - 2))
        return np.take_along_axis(a, idx, axis=1)

    return Detections(
        u=shuf(u),
        z=shuf(z),
        valid=shuf(valid),
        fruit=shuf(fruit),
        box=shuf(box),
        u_true=shuf(u_true),
        nu=shuf(nu),
        sigma_px=float(err.det_sigma_px),
    )


def find_events(
    world: World,
    frames: Frames,
    frame_start: I64,
    n_frames: I64,
    cfg: SimConfig,
) -> Events:
    """Handoff ``t_0``, act frame and recorded factors (README sections 8 and 9)."""
    ec = cfg.episode
    E = world.n_episodes
    vis = frames.vis
    big = np.iinfo(np.int64).max
    cond = (vis.nu[:, TARGET] >= ec.t0_nu) & (vis.area_visible[:, TARGET] >= ec.t0_area_px)
    t0 = np.minimum.reduceat(np.where(cond, frames.index, big), frame_start)
    has = t0 != big
    t0 = np.where(has, t0, -1)
    act = n_frames - 1 - ec.post_arrival_frames
    target = world.target_B
    row0 = frame_start + np.maximum(t0, 0)
    c_W = frames.T_B_W_true[row0, :3, 3]
    axis = frames.T_B_W_true[row0, :3, 2]
    nan = np.full(E, np.nan)
    g = world.g_axis_B
    centre_all = frames.T_B_W_true[:, :3, 3]
    dist = np.linalg.norm(
        centre_all[:, None, :] - np.nan_to_num(world.centre_B)[frames.episode], axis=-1
    )
    clear = np.where(
        world.fruit_valid[frames.episode], dist - world.extent()[frames.episode], np.inf
    )
    return Events(
        t0_frame=t0,
        act_frame=act,
        t0_time=np.where(has, frames.t[row0], nan),
        act_time=frames.t[frame_start + act],
        handoff_distance=np.where(has, np.linalg.norm(c_W - target, axis=-1), nan),
        start_distance=np.linalg.norm(frames.T_B_W_true[frame_start, :3, 3] - target, axis=-1),
        approach_angle=world.approach_angle.copy(),
        angle_axis_t0=np.where(has, angle_between(axis, g), nan),
        angle_ray_t0=np.where(has, angle_between(target - c_W, g), nan),
        min_clearance=np.minimum.reduceat(clear.min(axis=1), frame_start),
    )


def generate_episodes(
    cell: Cell,
    n: int,
    cfg: SimConfig | None = None,
    *,
    rng: np.random.Generator | None = None,
    seed: int | None = None,
    robot: SO101 | None = None,
    purpose: str = "test",
    chunk: int = 0,
    unlock_prereg: bool = False,
    timings: dict[str, float] | None = None,
) -> EpisodeBatch:
    """Simulate ``n`` handoff episodes of ``cell`` (README section 9).

    The random stream is ``rng`` if given, else ``np.random.default_rng(seed)`` if ``seed``
    is given, else the chunk stream :func:`sim.g0.config.chunk_seed` of
    ``(cfg, cell, purpose, chunk)``. Episodes without a feasible approach are regenerated
    (up to ``cfg.episode.max_episode_rounds`` rounds). Raises
    :class:`~sim.g0.config.PreregistrationError` for realistic-region cells before
    ``prereg/g0`` (README section 9 discipline). ``timings`` (if given) receives the
    seconds spent per stage.
    """
    cfg = SimConfig() if cfg is None else cfg
    check_prereg(cell, cfg, unlock=unlock_prereg)
    if n < 1:
        raise ValueError("n must be positive")
    if rng is None:
        ss = chunk_seed(cfg, cell, purpose, chunk) if seed is None else seed
        rng = np.random.default_rng(ss)
    robot = default_so101() if robot is None else robot
    cam_W, cam_G = cfg.cam_W.camera(), cfg.cam_G.camera()
    tim = {} if timings is None else timings

    def tick(name: str, t0: float) -> float:
        now = time.perf_counter()
        tim[name] = tim.get(name, 0.0) + now - t0
        return now

    parts: list[tuple[World, ChainErrors, Ledger, Approach, I64]] = []
    need, n_rejected = n, 0
    for attempt in range(cfg.episode.max_episode_rounds):
        if need == 0:
            break
        t = time.perf_counter()
        world = generate_worlds(need, cell, cfg, rng, robot, cam_W, cam_G)
        t = tick("world", t)
        chain = draw_chain_errors(world, cfg, rng, robot.X)
        ledger = measure_ledger(world, chain, cfg, rng, cam_G)
        t = tick("errors_ledger", t)
        appr = plan_wrist_approaches(world, chain, ledger, cell, cfg, rng, robot, cam_W)
        tick("approach", t)
        ok = np.flatnonzero(appr.feasible)
        n_rejected += need - ok.size
        parts.append(
            (
                take_rows(world, ok),
                take_rows(chain, ok),
                take_rows(ledger, ok),
                take_rows(appr, ok),
                np.full(ok.size, attempt, dtype=np.int64),
            )
        )
        need -= ok.size
    if need:
        raise RuntimeError(
            f"{need} of {n} episodes found no feasible approach in "
            f"{cfg.episode.max_episode_rounds} rounds"
        )
    world = concat_rows([p[0] for p in parts])
    chain = concat_rows([p[1] for p in parts])
    ledger = concat_rows([p[2] for p in parts])
    appr = concat_rows([p[3] for p in parts])
    attempt_arr = np.concatenate([p[4] for p in parts])

    t = time.perf_counter()
    frame_start, n_frames, frames = simulate_frames(world, chain, appr, cfg, rng, robot, cam_W)
    t = tick("frames", t)
    dets = simulate_detections(frames, cfg, rng, cam_W)
    events = find_events(world, frames, frame_start, n_frames, cfg)
    tick("detections_events", t)
    return EpisodeBatch(
        cell=cell,
        config=cfg,
        config_hash=cfg.generation_hash(),
        purpose=purpose,
        chunk=int(chunk),
        cam_W=cam_W,
        cam_G=cam_G,
        world=world,
        chain=chain,
        ledger=ledger,
        approach=appr,
        events=events,
        frame_start=frame_start,
        n_frames=n_frames,
        frames=frames,
        detections=dets,
        attempt=attempt_arr,
        n_rejected=int(n_rejected),
    )


def generate_chunk(
    cell: Cell,
    cfg: SimConfig,
    purpose: str,
    chunk: int,
    n_total: int,
    *,
    robot: SO101 | None = None,
    unlock_prereg: bool = False,
) -> EpisodeBatch:
    """Chunk ``chunk`` of the ``n_total`` episodes of ``(cfg, cell, purpose)``.

    Chunks hold ``cfg.seeds.chunk_size`` episodes (the last one the rest) and use
    independent streams, so a grid runner can farm them out to processes.
    """
    sizes = chunk_sizes(n_total, cfg.seeds.chunk_size)
    if not 0 <= chunk < len(sizes):
        raise ValueError(f"chunk must be in 0..{len(sizes) - 1}")
    return generate_episodes(
        cell,
        sizes[chunk],
        cfg,
        robot=robot,
        purpose=purpose,
        chunk=chunk,
        unlock_prereg=unlock_prereg,
    )


# ------------------------------------------------------------------------------- benchmark


def benchmark(
    n: int = 1000,
    *,
    rho: float = 3.0,
    sigma: float = 0.025,
    speeds: tuple[float, ...] = SPEED_LEVELS,
    zero_noise_rho: float | None = 1.0,
    n_cores: int = 4,
    robot: SO101 | None = None,
) -> dict[str, object]:
    """Runtime per episode outside the realistic region and the projected full-grid time.

    Times ``n`` episodes per speed at ``rho`` (>= 3, realistic noise) and, if
    ``zero_noise_rho`` is given, at that spacing with every error zero (allowed before
    ``prereg/g0``; the scene and visibility cost are the same as with noise). The
    projection multiplies the slower per-speed time by the episodes of every distinct
    (configuration, cell) unit of :data:`sim.g0.config.VARIANTS` (``n_eval + n_tune``)
    and divides by ``n_cores`` (one process per core, chunks independent).
    """
    robot = default_so101() if robot is None else robot
    robot.seed_library(cfg_lib_size(), 0.0)  # build the IK seed library outside the timing
    rows: list[dict[str, object]] = []
    per_speed: dict[float, float] = {}
    cases = [(rho, SimConfig(), "realistic noise")]
    if zero_noise_rho is not None:
        cases.append((zero_noise_rho, SimConfig.zero_noise(), "zero noise"))
    for r, cfg, label in cases:
        for v in speeds:
            cell = Cell(r, sigma, v)
            tim: dict[str, float] = {}
            t = time.perf_counter()
            batch = generate_episodes(cell, n, cfg, robot=robot, purpose="bench", timings=tim)
            dt = time.perf_counter() - t
            ms = 1e3 * dt / n
            per_speed[v] = max(per_speed.get(v, 0.0), ms)
            s = batch.summary()
            rows.append(
                {
                    "case": label,
                    "rho": r,
                    "speed": v,
                    "ms_per_episode": ms,
                    "frames_per_episode": s["frames_per_episode"],
                    "rejected_rate": s["rejected_rate"],
                    "cone_fallback_rate": s["cone_fallback_rate"],
                    "t0_rate": s["t0_rate"],
                    **{f"ms_{k}": 1e3 * val / n for k, val in tim.items()},
                }
            )
    units = unique_generation_units(tuple(VARIANTS.values()))
    n_per_unit = {}
    for var in VARIANTS.values():
        cfg_v = var.apply()
        h = cfg_v.generation_hash()
        for cell in var.cells():
            key = (h, cell.generation_key())
            n_per_unit[key] = max(n_per_unit.get(key, 0), var.n_eval + var.n_tune)
    total_s = 0.0
    n_eps = 0
    for key, (_, cell) in units.items():
        ms = per_speed.get(cell.speed, max(per_speed.values()))
        total_s += n_per_unit[key] * ms / 1e3
        n_eps += n_per_unit[key]
    return {
        "rows": rows,
        "units": len(units),
        "episodes": n_eps,
        "cpu_hours": total_s / 3600.0,
        "wall_hours": total_s / 3600.0 / n_cores,
        "n_cores": n_cores,
    }


def cfg_lib_size() -> int:
    """Size of the IK seed library the default view sampling uses."""
    return SimConfig().episode.view.ik.library_size


def main(argv: list[str] | None = None) -> int:
    """``python -m sim.g0.episode --bench``: the WP0.3 runtime benchmark (rho >= 3 only)."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bench", action="store_true", help="run the runtime benchmark")
    ap.add_argument("--n", type=int, default=1000, help="episodes per speed")
    ap.add_argument("--rho", type=float, default=3.0, help="twin spacing (>= 3 with noise)")
    ap.add_argument("--cores", type=int, default=4)
    ap.add_argument("--no-zero-noise", action="store_true", help="skip the zero-noise case")
    args = ap.parse_args(argv)
    if not args.bench:
        ap.print_help()
        return 0
    res = benchmark(
        args.n,
        rho=args.rho,
        zero_noise_rho=None if args.no_zero_noise else 1.0,
        n_cores=args.cores,
    )
    for row in res["rows"]:  # type: ignore[union-attr]
        print(
            "  ".join(
                f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}" for k, v in row.items()
            )
        )
    print(
        f"projected: {res['units']} generation units, {res['episodes']} episodes, "
        f"{res['cpu_hours']:.2f} CPU h, {res['wall_hours']:.2f} h on {res['n_cores']} cores"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
