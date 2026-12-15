"""The M0.3 calibration pipeline: one call from views to X, Y and their covariances.

README section 5 ("Calibration" and its details block) and section 9 (days 5-7):

1. split the poses 60 / 40 into training and held-out sets (stratified by view kind);
2. one PnP per view (RANSAC, planar IPPE, LM);
3. closed-form X (Tsai, Park, Horaud, Andreff, Daniilidis, Shah, Li on W views of the anchor)
   and Y (the same methods on G views of the flag); the BA starts from the X and the Y whose
   own views reproject best;
4. the joint Huber BA on the training poses without ``Delta q``; with ``estimate_sigma`` the
   whitening scale of each camera is then set to the robust scale of its residuals and the BA
   is solved again (so the Huber threshold tracks the real residual scale, FK error included);
5. the same BA with the three pitch-joint offsets ``Delta q``, kept only if it cuts the
   held-out error by >= 10 % (README: "kept if they cut held-out error by >= 10 %");
6. the bootstrap over poses (``n_boot`` = 200 for G0-lite) and the Gauss-Newton cross-check,
   which never scales the bootstrap down, then the Gauss-Newton floor and the small-sample
   factor (README section 5, "Covariances by bootstrap", ADR-071; see
   :mod:`dpt.platform.calib.bootstrap`);
7. the acceptance report (provisional thresholds);
8. tier-0 FK residuals from inside-out wrist poses (README "FK chain error", with the
   centred Y term of ADR-071 by default).

The result writes ``calib.json`` (:meth:`CalibrationResult.to_json`), including the
bootstrap replicates mapped to the final covariance (``covariance.bootstrap_samples``, the
input of the simulator's measured-error file, ADR-070 D12). Until recordings exist this
pipeline is exercised on synthetic sessions only (:mod:`dpt.platform.calib.synthetic`).
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dpt.platform.calib.acceptance import (
    AcceptanceReport,
    AcceptanceThresholds,
    evaluate_acceptance,
    loop_closure_px,
)
from dpt.platform.calib.ba import (
    BAOptions,
    BAResult,
    CalibParams,
    ReprojStats,
    reprojection_errors,
    solve_ba,
)
from dpt.platform.calib.boards import PnPResult, solve_pnp
from dpt.platform.calib.bootstrap import (
    BootstrapOptions,
    BootstrapResult,
    CrossCheck,
    bootstrap_ba,
    gn_cross_check,
    principal_half_width,
    stacked_labels,
)
from dpt.platform.calib.calib_json import (
    CalibFileError,
    calib_dict,
    check_bootstrap_samples,
    write_calib_json,
)
from dpt.platform.calib.closed_form import (
    ALL_METHODS,
    ClosedForm,
    closed_form_X,
    closed_form_Y,
    pose_difference,
)
from dpt.platform.calib.data import GF, WA, CalibData, split_poses
from dpt.platform.calib.fk_error import (
    FKTier0,
    fk_tier0_from_measurements,
    inside_out_wrist_poses,
    static_anchor_pose,
)
from dpt.platform.so101 import SO101, default_so101

F64 = NDArray[np.float64]
BoolArray = NDArray[np.bool_]


@dataclass(frozen=True)
class CalibrationOptions:
    """Pipeline settings; README section 5 values unless marked est."""

    train_fraction: float = 0.6
    split_seed: int = 0
    ba: BAOptions = field(default_factory=BAOptions)
    estimate_sigma: bool = True
    try_delta_q: bool = True
    delta_q_min_gain: float = 0.10
    bootstrap: BootstrapOptions = field(default_factory=BootstrapOptions)
    gn_band: tuple[float, float] = (0.5, 2.0)
    allow_shrink: bool = False  # True: the former README rule, which may scale down
    gn_floor: bool = True  # README section 5 (ADR-071); see dpt.platform.calib.bootstrap
    small_sample: bool = True  # README section 5 (ADR-071; the factor is est.)
    pnp_threshold_px: float = 3.0  # RANSAC inlier threshold of the per-view PnP (est.)
    init_X: str = "best"  # a method name from closed_form.ALL_METHODS, or "best"
    init_Y: str = "best"
    thresholds: AcceptanceThresholds = field(default_factory=AcceptanceThresholds)
    fk_y_term: str = "centred"  # README section 5 (ADR-071); "mean": the former README form
    fk_poses: str = "all"  # "all" or "heldout" poses for the tier-0 FK residuals


@dataclass(frozen=True)
class CalibrationResult:
    """Everything the pipeline produced; ``Sigma_XYDelta`` is the final (cross-checked)
    bootstrap covariance in the order of ``labels``. ``bootstrap_samples`` are the bootstrap
    replicates of ``[xi_X; xi_Y; Delta q]`` mapped by the cross-check
    (``CrossCheck.transform_samples``: centred, sample covariance with ``1/(n - 1)`` equal to
    ``Sigma_XYDelta``); None without a bootstrap. ``to_json`` writes them to ``calib.json``
    (ADR-070 D12: the simulator resamples their first 12 columns). Replicates that do not
    reproduce ``Sigma_XYDelta`` (:func:`~dpt.platform.calib.calib_json.check_bootstrap_samples`;
    for example ``n_boot`` at most the number of parameters, whose centred replicates span
    fewer directions than the full-rank final covariance) are not kept:
    ``bootstrap_samples`` is then None and ``bootstrap_samples_omitted`` says why, and
    ``to_json`` writes that reason as ``covariance.bootstrap_samples_omitted``."""

    params: CalibParams
    fit: BAResult
    fit_without_dq: BAResult
    fit_with_dq: BAResult | None
    delta_q_kept: bool
    heldout: dict[str, ReprojStats]
    train_stats: ReprojStats
    train_poses: BoolArray
    heldout_poses: BoolArray
    pnp: dict[int, PnPResult] = field(repr=False)
    closed_form_X: dict[str, ClosedForm] = field(repr=False)
    closed_form_Y: dict[str, ClosedForm] = field(repr=False)
    init_methods: tuple[str, str] = ("", "")
    bootstrap: BootstrapResult | None = None
    cross_check: CrossCheck | None = None
    Sigma_XYDelta: F64 = field(default_factory=lambda: np.zeros((12, 12)), repr=False)
    labels: tuple[str, ...] = ()
    half_widths: dict[str, float] = field(default_factory=dict)
    loop_px: float | None = None
    chain: ReprojStats | None = None
    acceptance: AcceptanceReport | None = None
    fk: FKTier0 | None = None
    counts: dict[str, dict[str, int]] = field(default_factory=dict)
    meta: dict[str, object] = field(default_factory=dict)
    bootstrap_samples: F64 | None = field(default=None, repr=False)
    bootstrap_samples_omitted: str | None = None

    @property
    def X(self) -> F64:
        return self.params.X

    @property
    def Y(self) -> F64:
        return self.params.Y

    @property
    def Sigma_X(self) -> F64:
        return self.Sigma_XYDelta[:6, :6]

    @property
    def Sigma_Y(self) -> F64:
        return self.Sigma_XYDelta[6:12, 6:12]

    def to_json(
        self,
        path: str | Path,
        *,
        code_commit: str | None = None,
        urdf_sha256: str | None = None,
        status: str | None = None,
        extra: dict[str, object] | None = None,
    ) -> Path:
        """Write ``calib.json`` (README section 5)."""
        cams = self.meta.get("cameras", {})
        st = status or ("synthetic" if self.meta.get("synthetic") else "measured")
        cc = self.cross_check
        boot = self.bootstrap
        cov_meta: dict[str, object] = {
            "method": "bootstrap over poses (README section 5)",
            "n_boot": None if boot is None else boot.n_boot,
            "n_failed": None if boot is None else boot.n_failed,
            "bootstrap_mean": None if boot is None else boot.mean.tolist(),
        }
        if self.bootstrap_samples_omitted is not None:  # ADR-070 D12; see the class docstring
            cov_meta["bootstrap_samples_omitted"] = self.bootstrap_samples_omitted
        if cc is not None:
            cov_meta["gn_cross_check"] = {
                "ratios_gn_over_boot": cc.ratios,
                "band": list(cc.band),
                "literal_scale": cc.literal_scale,
                "applied_scale": cc.scale,
                "allow_shrink": cc.allow_shrink,
                "gn_floor": cc.gn_floor,
                "n_floored_directions": cc.n_floored,
                "min_boot_over_gn_eigenvalue": cc.min_ratio,
                "excess_scale": cc.excess_scale,
                "n_units": boot.n_units if boot is not None else None,
            }
        report: dict[str, object] = {
            "acceptance": None if self.acceptance is None else self.acceptance.as_dict(),
            "train": self.train_stats.as_dict(),
            "heldout": {k: v.as_dict() for k, v in self.heldout.items()},
            "chain_heldout_W": None if self.chain is None else self.chain.as_dict(),
            "loop_px": self.loop_px,
            "half_widths_m_rad": self.half_widths,
            "init_methods": list(self.init_methods),
            "closed_form": {
                cal: {
                    m: list(pose_difference(self.params.X if cal == "X" else self.params.Y, c.T))
                    for m, c in cf.items()
                }
                for cal, cf in (("X", self.closed_form_X), ("Y", self.closed_form_Y))
            },
            "sigma_px_used": self.fit.sigma_px,
            "counts": self.counts,
            "delta_q_kept": self.delta_q_kept,
        }
        if self.fk is not None:
            report["fk_tier0"] = {
                "n": self.fk.n,
                "mean_eps": self.fk.mean_eps.tolist(),
                "Sigma_FK": self.fk.Sigma_FK.tolist(),
                "eigvals": self.fk.eigvals.tolist(),
                "eig_se": self.fk.eig_se.tolist(),
                "psd": self.fk.psd,
                "psd_strict": self.fk.psd_strict,
                "y_term": self.fk.y_term_mode,
            }
        doc = calib_dict(
            X=self.params.X,
            Y=self.params.Y,
            Sigma_XYDelta=self.Sigma_XYDelta,
            labels=self.labels,
            T_B_anchor=self.params.T_B_anchor,
            T_E_flag=self.params.T_E_flag,
            delta_q=self.params.delta_q,
            delta_q_fitted=self.delta_q_kept,
            cameras=cams if isinstance(cams, dict) else {},
            urdf_sha256=urdf_sha256 if urdf_sha256 is not None else self.meta.get("urdf_sha256"),
            code_commit=code_commit,
            status=st,
            covariance_meta=cov_meta,
            report=report,
            extra=extra,
            bootstrap_samples=self.bootstrap_samples,
        )
        return write_calib_json(path, doc)


def solve_all_pnp(data: CalibData, threshold_px: float = 3.0) -> dict[int, PnPResult]:
    """One PnP per view, keyed by view index (README section 5 initialisation)."""
    out = {}
    for i, v in enumerate(data.views):
        out[i] = solve_pnp(
            data.board_spec(v.board).corners[v.ids],
            v.uv,
            data.camera(v.camera),
            threshold_px=threshold_px,
            sigma_px=data.sigma_px(v.camera),
        )
    return out


def _closed_forms(
    data: CalibData, pnp: dict[int, PnPResult], robot: SO101
) -> tuple[dict[str, ClosedForm], dict[str, ClosedForm]]:
    iw = [i for i in data.view_indices(WA) if pnp[i].ok]
    ig = [i for i in data.view_indices(GF) if pnp[i].ok]
    if len(iw) < 3 or len(ig) < 3:
        raise ValueError("closed-form initialisation needs >= 3 W anchor and >= 3 G flag views")
    T_BE_w = robot.fk(data.q[[data.views[i].pose for i in iw]])
    T_BE_g = robot.fk(data.q[[data.views[i].pose for i in ig]])
    xs = closed_form_X(T_BE_w, np.stack([pnp[i].T_cam_board for i in iw]), ALL_METHODS)
    ys = closed_form_Y(T_BE_g, np.stack([pnp[i].T_cam_board for i in ig]), ALL_METHODS)
    if not xs or not ys:
        raise RuntimeError("every closed-form method failed")
    return xs, ys


def _pick(
    data: CalibData,
    robot: SO101,
    cands: dict[str, ClosedForm],
    other: ClosedForm,
    side: str,
    choice: str,
) -> str:
    if choice != "best":
        if choice not in cands:
            raise ValueError(f"closed-form method {choice!r} unavailable; have {sorted(cands)}")
        return choice
    scores = {}
    for m, c in cands.items():
        if side == "X":
            p = CalibParams(c.T, other.T, c.board, other.board)
            e = reprojection_errors(data, p, robot, use_g_anchor=False).get("W_anchor")
        else:
            p = CalibParams(other.T, c.T, other.board, c.board)
            e = reprojection_errors(data, p, robot, use_g_anchor=False).get("G_flag")
        scores[m] = np.inf if e is None else ReprojStats.of(e[0]).robust_rms
    return min(scores, key=lambda m: scores[m])


def _heldout_stats(data: CalibData, params: CalibParams, robot: SO101) -> ReprojStats:
    errs = reprojection_errors(data, params, robot, use_g_anchor=False)
    e = [errs[k][0] for k in ("W_anchor", "G_flag") if k in errs]
    return ReprojStats.of(np.concatenate(e) if e else np.zeros((0, 2)))


def calibrate(
    data: CalibData,
    robot: SO101 | None = None,
    options: CalibrationOptions | None = None,
    *,
    run_bootstrap: bool = True,
) -> CalibrationResult:
    """Run the M0.3 pipeline on one session (see the module docstring)."""
    robot = default_so101() if robot is None else robot
    opt = CalibrationOptions() if options is None else options
    train, held = split_poses(data, opt.train_fraction, opt.split_seed)
    d_train = data.select_poses(train)
    d_held = data.select_poses(held, keep_static=False)
    pnp = solve_all_pnp(data, opt.pnp_threshold_px)
    pnp_train = {
        j: pnp[i]
        for j, i in enumerate(i for i, v in enumerate(data.views) if v.pose < 0 or train[v.pose])
    }
    xs, ys = _closed_forms(d_train, pnp_train, robot)
    # X is ranked with any Y (W views do not depend on Y), then Y with the chosen X.
    mx = _pick(d_train, robot, xs, next(iter(ys.values())), "X", opt.init_X)
    my = _pick(d_train, robot, ys, xs[mx], "Y", opt.init_Y)
    init = CalibParams(xs[mx].T, ys[my].T, xs[mx].board, ys[my].board)

    base = replace(opt.ba, fit_delta_q=False)
    fit0 = solve_ba(d_train, init, robot, base)
    if opt.estimate_sigma:
        rs = fit0.robust_sigma()
        base = replace(base, sigma_W_px=rs.get("W"), sigma_G_px=rs.get("G"))
        fit0 = solve_ba(d_train, fit0.params, robot, base)
    held0 = _heldout_stats(d_held, fit0.params, robot)
    heldout = {"without_dq": held0}
    fit1, keep = None, False
    if opt.try_delta_q:
        fit1 = solve_ba(d_train, fit0.params, robot, replace(base, fit_delta_q=True))
        held1 = _heldout_stats(d_held, fit1.params, robot)
        heldout["with_dq"] = held1
        keep = bool(held1.robust_rms <= (1.0 - opt.delta_q_min_gain) * held0.robust_rms)
    fit = fit1 if (keep and fit1 is not None) else fit0
    train_stats = _heldout_stats(d_train, fit.params, robot)
    held_sel = heldout["with_dq" if keep else "without_dq"]

    errs = reprojection_errors(d_held, fit.params, robot, use_g_anchor=False)
    chain = ReprojStats.of(errs["W_anchor"][0]) if "W_anchor" in errs else None
    ga = static_anchor_pose(data, sigma_px=fit.sigma_px.get("G"))
    loop = (
        None
        if ga is None
        else loop_closure_px(
            ga[0], fit.params.Y @ fit.params.T_B_anchor, data.anchor, data.camera_G
        )
    )

    boot = cc = None
    labels = stacked_labels(fit.options.dq_joints)
    Sigma = np.full((len(labels), len(labels)), np.nan)  # no bootstrap: unknown
    xi_final: F64 | None = None
    omitted: str | None = None
    half: dict[str, float] = {}
    if run_bootstrap:
        boot = bootstrap_ba(d_train, fit, robot, opt.bootstrap)
        cc = gn_cross_check(
            boot,
            fit.Sigma_GN,
            fit.labels,
            band=opt.gn_band,
            allow_shrink=opt.allow_shrink,
            gn_floor=opt.gn_floor,
            small_sample=opt.small_sample,
        )
        Sigma, labels = cc.Sigma, boot.labels
        conf = opt.thresholds.conf
        xi_final = cc.transform_samples(boot.xi)  # covariance = cc.Sigma
        for cal, off in (("X", 0), ("Y", 6)):
            half[f"{cal}.trans"] = principal_half_width(xi_final[:, off : off + 3], conf)[0]
            half[f"{cal}.rot"] = principal_half_width(xi_final[:, off + 3 : off + 6], conf)[0]
        try:  # calib.json keeps only replicates that reproduce Sigma (ADR-070 D12)
            check_bootstrap_samples(xi_final, Sigma)
        except CalibFileError as exc:
            n, d = xi_final.shape
            omitted = (
                f"{exc}: {n} replicates for {d} parameters span at most {min(max(n - 1, 0), d)} "
                "directions"
            )
            xi_final = None

    acceptance = None
    if run_bootstrap:
        cf = {
            "X": {m: pose_difference(fit.params.X, c.T) for m, c in xs.items()},
            "Y": {m: pose_difference(fit.params.Y, c.T) for m, c in ys.items()},
        }
        acceptance = evaluate_acceptance(
            heldout_rms_px=held_sel.robust_rms,
            train_rms_px=train_stats.robust_rms,
            closed_form=cf,
            half_widths=half,
            loop_px=loop,
            chain_median_px=np.nan if chain is None else chain.median,
            chain_p95_px=np.nan if chain is None else chain.p95,
            thresholds=opt.thresholds,
        )

    fk = None
    if run_bootstrap and ga is not None:
        sel = data if opt.fk_poses == "all" else d_held
        pnp_sel = pnp if opt.fk_poses == "all" else None
        meas = inside_out_wrist_poses(sel, pnp_sel, T_G_anchor=ga)
        if len(meas.pose) >= 2:
            fk, _ = fk_tier0_from_measurements(
                robot,
                data,
                meas,
                fit.params.X,
                fit.params.Y,
                Sigma[6:12, 6:12],
                fit.params.delta_q,
                y_term=opt.fk_y_term,
            )

    meta = dict(data.meta)
    meta["cameras"] = {"W": data.camera_W, "G": data.camera_G}
    meta["urdf_sha256"] = robot.urdf_sha256
    return CalibrationResult(
        params=fit.params,
        fit=fit,
        fit_without_dq=fit0,
        fit_with_dq=fit1,
        delta_q_kept=keep,
        heldout=heldout,
        train_stats=train_stats,
        train_poses=train,
        heldout_poses=held,
        pnp=pnp,
        closed_form_X=xs,
        closed_form_Y=ys,
        init_methods=(mx, my),
        bootstrap=boot,
        cross_check=cc,
        Sigma_XYDelta=Sigma,
        labels=labels,
        half_widths=half,
        loop_px=loop,
        chain=chain,
        acceptance=acceptance,
        fk=fk,
        counts={"train": d_train.counts(), "heldout": d_held.counts()},
        meta=meta,
        bootstrap_samples=xi_final,
        bootstrap_samples_omitted=omitted,
    )
