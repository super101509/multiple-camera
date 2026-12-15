"""Bootstrap covariances of X, Y and Delta q, and the Gauss-Newton cross-check (README section 5).

README section 5, "Covariances by bootstrap": views are resampled with replacement by robot
pose (all views of one pose together; the static G views of the anchor board by corner) and
the BA restarted, giving
``Sigma_X = 1/(n_boot - 1) sum_b (xi^(b) - xi_bar)(xi^(b) - xi_bar)^T`` with
``xi^(b) = Log(X_hat^-1 X_hat^(b))``, ``Sigma_Y`` likewise; the stacked vector
``[xi_X; xi_Y; Delta q]`` comes from the same resamples, so its joint covariance
``Sigma_XYDelta``, X-Y cross block included, is stored in ``calib.json``. Cross-check (README
as edited by ADR-071): the Gauss-Newton covariance scaled by the reduced chi^2 is compared
with the bootstrap per translation and rotation block; if either trace ratio
``tr(Sigma_GN) / tr(Sigma_boot)`` leaves 0.5-2, the bootstrap covariance is multiplied by the
larger ratio, but never by less than 1; then the Gauss-Newton floor and the small-sample factor
below, both on by default. G0-lite uses ``n_boot = 200``, the full calibration
``n_boot >= 500``.

Resampling unit. A W view and a G view taken at one robot pose share that pose's joint (FK)
error, so the unit is the pose with all its views. Pose units are resampled with replacement
within strata (poses with a W view only, a G flag view only, or both), so every replicate keeps
the number of units of each kind. The static G views of the anchor are a handful of frames of
one scene: as units they would be too few to carry their noise (one frame: none at all), so
they are resampled by corner id instead (all frames of one corner form a unit; frames of a
static scene share part of their noise, so frames are not separate units). Each replicate
restarts the BA from the full-data estimate (a warm start; the closed-form initialisation is
not repeated).

Cross-check direction (:func:`gn_cross_check`): the ratio is ``tr(Sigma_GN) / tr(Sigma_boot)``
per block, so "the larger ratio" brings the bootstrap up to the Gauss-Newton level in the worse
block. When both ratios are below the band (the bootstrap is larger, as expected when FK error
is present, which Gauss-Newton ignores) the former README rule would shrink the bootstrap; the
README now says "never by less than 1" (ADR-071), and ``allow_shrink=True`` restores the former
rule for comparison.

Gauss-Newton floor and small-sample factor (README section 5 since ADR-071; on by default:
``gn_floor``, ``small_sample``). Synthetic NEES study behind them (scratch script, not a test; 20
independent re-calibrations per row with new G and board placements, poses and noise;
``n_boot`` = 100; 60 % training poses, about 21 pose units per calibration; mean NEES of the
6-D X and Y errors; the 95 % band for 20 chi2_6 draws is [4.58, 7.61]; all inputs est.):

=========================================  ==================  ======================
setting                                    pose bootstrap      floor + small-sample
=========================================  ==================  ======================
pixel noise only, 3 static G frames        X 8.9, Y 8.5        X 4.9, Y 5.2
joint noise 0.05 deg                       X 10.7, Y 8.9       X 6.7, Y 5.7
joint noise 0.1 deg, 2 % corner outliers   X 11.4, Y 7.7       X 7.1, Y 4.9
joint noise 0.05 deg, 1 static G frame     X 15.0, Y 7.4       X 9.3, Y 5.0 (X fails)
=========================================  ==================  ======================

The Gauss-Newton covariance alone is in the band without joint noise and far outside it with
(mean NEES 60-320), as expected. With the static G views as three units instead of corner
units, the pose bootstrap gave Y 13.3 in the first row. Two causes: (1) leverage: cluster
resampling with about 21 units underestimates the directions few poses determine (a
fixed-design check found single directions at 0.3-0.5 of the Monte Carlo variance), while the
block traces that the README cross-check compares agreed within 10-15 %; (2) a covariance
estimated from about 21 units is itself noisy, which raises the mean NEES by about
``nu / (nu - 7)`` (Hotelling). The floor raises the cross-checked covariance to the
reduced-chi-square Gauss-Newton covariance (pixel noise, many degrees of freedom) in every
direction where the bootstrap is smaller (a Loewner maximum in the Gauss-Newton-whitened
space); the excess of the bootstrap over it (FK error and anything else the pixel model
misses) is multiplied by ``kappa = nu / (nu - 7)``, capped at 4, with ``nu`` the pose units of
the less-sampled calibration minus one (est.; README: ``(n_u - 1) / (n_u - 8)`` with
``n_u = nu + 1``). The same linear map is applied to the bootstrap samples, so percentile
half-widths stay consistent with the final covariance.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray
from scipy import stats

from dpt.core.se3 import inv_se3, log_se3
from dpt.platform.calib.ba import BAOptions, BAResult, solve_ba
from dpt.platform.calib.data import GF, WA, CalibData
from dpt.platform.so101 import ARM_JOINTS, SO101

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]

_AXES = ("rho_x", "rho_y", "rho_z", "theta_x", "theta_y", "theta_z")


def stacked_labels(dq_joints: tuple[int, ...] = ()) -> tuple[str, ...]:
    """Labels of ``[xi_X; xi_Y; Delta q]``: X twists in W, Y twists in B (README section 4)."""
    return tuple(
        [f"X.{a}" for a in _AXES]
        + [f"Y.{a}" for a in _AXES]
        + [f"dq.{ARM_JOINTS[j]}" for j in dq_joints]
    )


@dataclass(frozen=True)
class BootstrapOptions:
    """Bootstrap settings (README section 5: ``n_boot`` = 200 for G0-lite, >= 500 full)."""

    n_boot: int = 200
    seed: int = 0
    min_distinct_views: int = 3  # per kind (W anchor, G flag) in a replicate
    max_redraws: int = 100


@dataclass(frozen=True)
class ResamplingUnits:
    """Pose units (``unit_of_view``, ``-1`` for static views; ``strata`` per pose unit) and
    corner-id units of the static G anchor views (``static_ids``; ``static_index[view]`` maps
    each corner of a static view into ``static_ids``); ``kinds`` is the kind of every view."""

    unit_of_view: I64
    strata: list[tuple[str, ...]]
    static_ids: I64
    static_index: dict[int, I64]
    kinds: tuple[tuple[str, str], ...]

    def n_pose_units(self, kind: tuple[str, str]) -> int:
        """Number of pose units with at least one view of ``kind``."""
        units = {int(u) for u, k in zip(self.unit_of_view, self.kinds, strict=True) if k == kind}
        return len(units)


def resampling_units(data: CalibData) -> ResamplingUnits:
    """The resampling units of a session; see the module docstring."""
    unit_of_view = np.full(len(data.views), -1, dtype=np.int64)
    pose_unit: dict[int, int] = {}
    strata: list[tuple[str, ...]] = []
    kinds = data.pose_kinds()
    for i, v in enumerate(data.views):
        if v.pose < 0:
            continue
        if v.pose not in pose_unit:
            pose_unit[v.pose] = len(strata)
            strata.append(tuple(sorted(f"{c}_{b}" for c, b in kinds[v.pose])))
        unit_of_view[i] = pose_unit[v.pose]
    static = [i for i, v in enumerate(data.views) if v.pose < 0]
    ids = np.unique(np.concatenate([data.views[i].ids for i in static])) if static else []
    static_ids = np.asarray(ids, dtype=np.int64)
    index = {i: np.searchsorted(static_ids, data.views[i].ids) for i in static}
    return ResamplingUnits(
        unit_of_view, strata, static_ids, index, tuple(v.kind for v in data.views)
    )


def draw_weights(
    data: CalibData,
    rng: np.random.Generator,
    units: ResamplingUnits,
    *,
    min_distinct_views: int = 3,
    max_redraws: int = 100,
) -> tuple[F64, dict[int, F64], int]:
    """One stratified resample: ``(view multiplicities, per-corner multiplicities of the
    static views, redraws needed)``."""
    strata = units.strata
    labels = sorted(set(strata))
    members = {s: np.array([u for u, t in enumerate(strata) if t == s]) for s in labels}
    is_w = np.array([v.kind == WA for v in data.views])
    is_g = np.array([v.kind == GF for v in data.views])
    n_static = len(units.static_ids)
    for redraw in range(max_redraws + 1):
        counts = np.zeros(len(strata) + 1)  # the last entry: static views (weight from corners)
        for s in labels:
            m = members[s]
            counts[: len(strata)] += np.bincount(
                rng.choice(m, size=len(m), replace=True), minlength=len(strata)
            )
        w = counts[units.unit_of_view]
        if (w[is_w] > 0).sum() >= min_distinct_views and (w[is_g] > 0).sum() >= min_distinct_views:
            c = np.bincount(rng.integers(0, n_static, n_static), minlength=n_static).astype(float)
            corner = {i: c[idx] for i, idx in units.static_index.items()}
            return w, corner, redraw
    raise RuntimeError("could not draw a bootstrap replicate with enough distinct views")


@dataclass(frozen=True)
class BootstrapResult:
    """Bootstrap replicates of ``[xi_X; xi_Y; Delta q]`` around the full-data estimate.

    ``Sigma`` is the README covariance ``1/(n - 1) sum_b (xi^(b) - mean)(xi^(b) - mean)^T``
    (units m and rad; X in W, Y in B). ``Delta q`` rows exist only when the BA fits them and
    hold ``Delta q^(b) - Delta q_hat``.
    """

    xi: F64 = field(repr=False)
    labels: tuple[str, ...]
    Sigma: F64 = field(repr=False)
    mean: F64 = field(repr=False)
    n_boot: int
    n_failed: int
    n_redrawn: int
    n_units: dict[str, int] = field(default_factory=dict)  # pose units with W / G flag views

    def index(self, prefix: str) -> list[int]:
        return [i for i, lab in enumerate(self.labels) if lab.startswith(prefix)]

    def block(self, prefix: str) -> F64:
        """Covariance of the labels starting with ``prefix`` (e.g. ``"X."``, ``"Y.rho"``)."""
        i = self.index(prefix)
        return self.Sigma[np.ix_(i, i)]

    @property
    def Sigma_X(self) -> F64:
        return self.block("X.")

    @property
    def Sigma_Y(self) -> F64:
        return self.block("Y.")


def principal_half_width(samples: F64, conf: float = 0.95) -> tuple[float, float]:
    """Largest percentile half-width of 3-D samples along their principal axes, and the
    Gaussian equivalent ``z sqrt(lambda_max)``.

    The samples are centred and projected on the eigenvectors of their covariance; the
    half-width along an axis is half the distance between its ``(1 - conf)/2`` and
    ``(1 + conf)/2`` percentiles. The maximum over the three axes does not depend on the
    frame the twists are expressed in.
    """
    s = np.asarray(samples, dtype=np.float64)
    c = s - s.mean(axis=0)
    lam, V = np.linalg.eigh(np.cov(c, rowvar=False))
    proj = c @ V
    a = 100.0 * (1.0 - conf) / 2.0
    hw = 0.5 * (np.percentile(proj, 100.0 - a, axis=0) - np.percentile(proj, a, axis=0))
    z = float(stats.norm.ppf(0.5 + conf / 2.0))
    return float(hw.max()), float(z * np.sqrt(max(lam.max(), 0.0)))


def bootstrap_ba(
    data: CalibData,
    fit: BAResult,
    robot: SO101,
    options: BootstrapOptions | None = None,
    ba_options: BAOptions | None = None,
) -> BootstrapResult:
    """Resample and re-solve the BA ``n_boot`` times (README section 5).

    ``fit`` is the full-data BA on ``data`` (the estimate ``X_hat``, ``Y_hat`` and the warm
    start); ``ba_options`` default to ``fit.options``, so ``Delta q`` is resampled exactly
    when the fit estimated it.
    """
    opt = BootstrapOptions() if options is None else options
    bo = fit.options if ba_options is None else ba_options
    rng = np.random.default_rng(opt.seed)
    units = resampling_units(data)
    X_inv, Y_inv = inv_se3(fit.params.X), inv_se3(fit.params.Y)
    dqj = list(bo.dq_joints)
    rows, failed, redrawn = [], 0, 0
    for _ in range(opt.n_boot):
        w, cw, r = draw_weights(
            data,
            rng,
            units,
            min_distinct_views=opt.min_distinct_views,
            max_redraws=opt.max_redraws,
        )
        redrawn += r
        try:
            res = solve_ba(data, fit.params, robot, bo, view_weights=w, corner_weights=cw)
        except (ValueError, np.linalg.LinAlgError):
            failed += 1
            continue
        xi = np.concatenate(
            [
                log_se3(X_inv @ res.params.X),
                log_se3(Y_inv @ res.params.Y),
                res.params.delta_q[dqj] - fit.params.delta_q[dqj],
            ]
        )
        if not res.success or not np.all(np.isfinite(xi)):
            failed += 1
            continue
        rows.append(xi)
    if len(rows) < 2:
        raise RuntimeError("fewer than two successful bootstrap replicates")
    xi = np.asarray(rows)
    return BootstrapResult(
        xi=xi,
        labels=stacked_labels(bo.dq_joints),
        Sigma=np.cov(xi, rowvar=False, ddof=1),
        mean=xi.mean(axis=0),
        n_boot=opt.n_boot,
        n_failed=failed,
        n_redrawn=redrawn,
        n_units={"X": units.n_pose_units(WA), "Y": units.n_pose_units(GF)},
    )


@dataclass(frozen=True)
class CrossCheck:
    """Gauss-Newton vs bootstrap comparison (README section 5, ADR-071).

    ``ratios[b] = tr(Sigma_GN[b]) / tr(Sigma_boot[b])`` for the blocks ``X.trans``,
    ``X.rot``, ``Y.trans``, ``Y.rot`` (and ``dq`` when fitted, reported only).
    ``literal_scale`` is the former README rule (the larger of the calibration's two ratios
    when either leaves the band, else 1, so it may be below 1); ``scale`` is what was applied:
    the literal scale, but never below 1 (the README rule since ADR-071) unless
    ``allow_shrink``. ``Sigma`` is the final covariance in the layout of
    :attr:`BootstrapResult.labels`: the scaled bootstrap, then, with ``gn_floor``, the floor
    and the small-sample factor (``excess_scale``); ``transform`` maps the bootstrap
    replicates onto it.
    """

    ratios: dict[str, float]
    band: tuple[float, float]
    out_of_band: dict[str, bool]
    literal_scale: dict[str, float]
    scale: dict[str, float]
    allow_shrink: bool
    Sigma: F64 = field(repr=False)
    gn_floor: bool = False
    n_floored: int = 0  # directions raised to the Gauss-Newton level
    min_ratio: float = np.nan  # smallest eigenvalue of Sigma_GN^-1/2 Sigma_scaled Sigma_GN^-T/2
    transform: F64 = field(default_factory=lambda: np.zeros((0, 0)), repr=False)
    excess_scale: float = 1.0  # small-sample factor applied to the excess over Gauss-Newton

    @property
    def applied(self) -> bool:
        return any(abs(s - 1.0) > 0.0 for s in self.scale.values()) or self.n_floored > 0

    def transform_samples(self, xi: F64) -> F64:
        """Bootstrap samples mapped so that their covariance is :attr:`Sigma` (centred on
        their mean; for percentile half-widths)."""
        c = np.asarray(xi, dtype=np.float64) - np.mean(xi, axis=0)
        return c @ self.transform.T


def loewner_floor(
    S: F64, G: F64, excess_scale: float = 1.0, rel_jitter: float = 1e-12
) -> tuple[F64, F64, int, float]:
    """Covariance above both ``S`` and ``G`` along the ``G``-whitened eigenvectors of ``S``:
    ``(S_out, A, n_raised, min_ratio)`` with ``S_out = A S A^T``.

    With ``G = L L^T`` and ``L^-1 S L^-T = U diag(lam) U^T`` the result is
    ``L U diag(lam') U^T L^T`` with ``lam' = 1 + excess_scale * max(lam - 1, 0)``: every linear
    combination has at least its ``G`` variance, and the excess of ``S`` over ``G`` is kept,
    multiplied by ``excess_scale`` (1: the plain Loewner maximum).
    """
    S = 0.5 * (S + S.T)
    G = 0.5 * (G + G.T)
    n = len(S)
    jitter = rel_jitter * max(float(np.trace(G)) / max(n, 1), 1e-300)
    L = np.linalg.cholesky(G + jitter * np.eye(n))
    Li = np.linalg.inv(L)
    lam, U = np.linalg.eigh(Li @ S @ Li.T)
    lam_c = np.maximum(lam, 1e-300)
    lam_new = 1.0 + excess_scale * np.maximum(lam_c - 1.0, 0.0)
    A = L @ (U * np.sqrt(lam_new / lam_c)) @ U.T @ Li
    S_out = L @ (U * lam_new) @ U.T @ L.T
    return 0.5 * (S_out + S_out.T), A, int(np.sum(lam < 1.0)), float(lam.min())


def gn_cross_check(
    boot: BootstrapResult,
    Sigma_GN: F64,
    gn_labels: tuple[str, ...],
    *,
    band: tuple[float, float] = (0.5, 2.0),
    allow_shrink: bool = False,
    gn_floor: bool = True,
    small_sample: bool = True,
    max_excess_scale: float = 4.0,
) -> CrossCheck:
    """Compare the reduced-chi-square-scaled Gauss-Newton covariance with the bootstrap and
    scale the bootstrap per calibration (X, Y) as README section 5 says (by the larger trace
    ratio, never by less than 1 unless ``allow_shrink``); then, with ``gn_floor``, raise it to
    the Gauss-Newton covariance in every direction where it is smaller (:func:`loewner_floor`);
    with ``small_sample`` too, the excess of the bootstrap over Gauss-Newton is multiplied by
    ``kappa = nu / (nu - 7)`` with ``nu`` the number of pose units of the less-sampled
    calibration minus one (capped at ``max_excess_scale``). Both safeguards are in README
    section 5 since ADR-071. See the module docstring."""
    gidx = {lab: i for i, lab in enumerate(gn_labels)}

    def tr_gn(labels: list[str]) -> float:
        i = [gidx[lab] for lab in labels]
        return float(np.trace(Sigma_GN[np.ix_(i, i)]))

    def tr_boot(labels: list[str]) -> float:
        i = [boot.labels.index(lab) for lab in labels]
        return float(np.trace(boot.Sigma[np.ix_(i, i)]))

    blocks = {
        "X.trans": [f"X.{a}" for a in _AXES[:3]],
        "X.rot": [f"X.{a}" for a in _AXES[3:]],
        "Y.trans": [f"Y.{a}" for a in _AXES[:3]],
        "Y.rot": [f"Y.{a}" for a in _AXES[3:]],
    }
    dq = [lab for lab in boot.labels if lab.startswith("dq.")]
    if dq:
        blocks["dq"] = dq
    ratios = {b: tr_gn(labs) / max(tr_boot(labs), 1e-300) for b, labs in blocks.items()}
    lo, hi = band
    out = {b: not (lo <= r <= hi) for b, r in ratios.items()}
    literal, applied = {}, {}
    for cal in ("X", "Y"):
        r_t, r_r = ratios[f"{cal}.trans"], ratios[f"{cal}.rot"]
        s = max(r_t, r_r) if (out[f"{cal}.trans"] or out[f"{cal}.rot"]) else 1.0
        literal[cal] = s
        applied[cal] = s if allow_shrink else max(s, 1.0)
    d = np.ones(len(boot.labels))
    for i, lab in enumerate(boot.labels):
        if lab.startswith("X."):
            d[i] = np.sqrt(applied["X"])
        elif lab.startswith("Y."):
            d[i] = np.sqrt(applied["Y"])
    Sigma = boot.Sigma * np.outer(d, d)
    transform = np.diag(d)
    n_floored, min_ratio, kappa = 0, np.nan, 1.0
    if gn_floor:
        if small_sample:
            kappa = small_sample_factor(boot, cap=max_excess_scale)
        i = [gidx[lab] for lab in boot.labels]
        Sigma, A, n_floored, min_ratio = loewner_floor(Sigma, Sigma_GN[np.ix_(i, i)], kappa)
        transform = A @ transform
    return CrossCheck(
        ratios,
        band,
        out,
        literal,
        applied,
        allow_shrink,
        Sigma,
        gn_floor,
        n_floored,
        min_ratio,
        transform,
        kappa,
    )


def small_sample_factor(boot: BootstrapResult, p: int = 6, cap: float = 4.0) -> float:
    """``nu / (nu - p - 1)`` with ``nu`` = (pose units of the less-sampled calibration) - 1,
    capped at ``cap``; with the defaults, README section 5's ``(n_u - 1) / (n_u - 8)`` capped
    at 4, ``n_u = nu + 1`` (ADR-071).

    The mean of ``e^T S^-1 e`` for a Wishart covariance estimate with ``nu`` degrees of freedom
    is ``p nu / (nu - p - 1)`` (Hotelling), so this factor makes the mean NEES of a 6-D block
    about 6. An approximation (est.): a bootstrap covariance is not exactly Wishart; the
    synthetic NEES study of the module docstring supports it for G0-lite-size sessions.
    """
    if not boot.n_units:
        return 1.0
    nu = min(boot.n_units.values()) - 1
    return float(cap) if nu <= p + 1 else float(min(nu / (nu - p - 1), cap))
