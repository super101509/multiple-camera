"""Acceptance checks of the joint calibration (README section 5, provisional thresholds).

README section 5, "Joint BA objective, acceptance and per-session checks": "Acceptance
(provisional): intrinsics held-out reprojection RMS <= 0.5 px (D405, D435i, Gemini) or <= 0.7 px
(UVC); FK-free loop through the G anchor board <= 0.5 px; held-out / training RMS <= 1.2;
Tsai, Park, Daniilidis, Shah, Li and BA agree within 0.5 deg and 3 mm; bootstrap 95 %
half-width X <= 2 mm and 0.3 deg, Y <= 3 mm and 0.2 deg; chain prediction of held-out anchor
corners in W reported (median, P95; FK error dominates it)." Intrinsics are fixed here (M0.2
checks them), so that line is not part of this report.

Definitions chosen where the README leaves room (each one is also in the check's note):

* RMS ratio: robust RMS (``sqrt(median(|e|^2) / ln 2)``, equal to the RMS for Gaussian
  errors) of held-out over training corner errors, W anchor and G flag views together, so
  that a few gross outliers cannot decide the check.
* Closed-form agreement: translation of ``T_BA^-1 T_cf`` (for X the distance between the two
  W centres) and its rotation angle, for the README's five methods; Horaud and Andreff are
  reported without a gate.
* Bootstrap half-width: the largest percentile half-width along the principal axes of each
  3-D block (translation, rotation) of the bootstrap twists, after the Gauss-Newton scaling;
  frame independent.
* FK-free loop: the anchor pose from a PnP on the static G views (no FK) against the BA's
  ``Y T_B_anchor``, as the RMS pixel distance of all anchor corners projected into G by the
  two poses. This measures the loop misclosure, not corner noise.
* Chain prediction: pixel errors of held-out W anchor corners predicted through
  ``X^-1 fk(q + Delta q)^-1 T_B_anchor`` (median and P95; reported, no gate).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import transform_points
from dpt.platform.calib.boards import BoardSpec
from dpt.platform.calib.closed_form import README_METHODS

F64 = NDArray[np.float64]


@dataclass(frozen=True)
class AcceptanceThresholds:
    """README section 5 provisional thresholds (SI except where named)."""

    heldout_train_ratio: float = 1.2
    closed_form_deg: float = 0.5
    closed_form_mm: float = 3.0
    closed_form_methods: tuple[str, ...] = README_METHODS
    hw_X_mm: float = 2.0
    hw_X_deg: float = 0.3
    hw_Y_mm: float = 3.0
    hw_Y_deg: float = 0.2
    loop_px: float = 0.5
    conf: float = 0.95


@dataclass(frozen=True)
class Check:
    """One line of the report; ``passed`` is None for reported-only quantities."""

    name: str
    value: float
    threshold: float | None
    passed: bool | None
    unit: str
    note: str = ""


@dataclass(frozen=True)
class AcceptanceReport:
    checks: tuple[Check, ...]

    @property
    def passed(self) -> bool:
        """True when every gated check passes."""
        return all(c.passed for c in self.checks if c.passed is not None)

    def failed(self) -> list[Check]:
        return [c for c in self.checks if c.passed is False]

    def get(self, name: str) -> Check:
        for c in self.checks:
            if c.name == name:
                return c
        raise KeyError(name)

    def as_dict(self) -> dict[str, object]:
        return {"passed": self.passed, "checks": [asdict(c) for c in self.checks]}

    def summary(self) -> str:
        """Human-readable lines (mm and deg appear only in reports, README section 4)."""
        lines = []
        for c in self.checks:
            mark = "report" if c.passed is None else ("PASS" if c.passed else "FAIL")
            thr = "" if c.threshold is None else f" (<= {c.threshold:g} {c.unit})"
            lines.append(f"[{mark:6s}] {c.name}: {c.value:.4g} {c.unit}{thr}")
        lines.append(f"overall: {'PASS' if self.passed else 'FAIL'} (provisional thresholds)")
        return "\n".join(lines)


def loop_closure_px(
    T_G_anchor_pnp: ArrayLike, T_G_anchor_chain: ArrayLike, board: BoardSpec, camera: PinholeCamera
) -> float:
    """RMS pixel distance between all board corners projected by two anchor poses in G."""
    p1 = transform_points(np.asarray(T_G_anchor_pnp, dtype=np.float64), board.corners)
    p2 = transform_points(np.asarray(T_G_anchor_chain, dtype=np.float64), board.corners)
    d = camera.project(p1) - camera.project(p2)
    return float(np.sqrt(np.mean(np.sum(d**2, axis=1))))


def evaluate_acceptance(
    *,
    heldout_rms_px: float,
    train_rms_px: float,
    closed_form: dict[str, dict[str, tuple[float, float]]],
    half_widths: dict[str, float],
    loop_px: float | None,
    chain_median_px: float,
    chain_p95_px: float,
    thresholds: AcceptanceThresholds | None = None,
) -> AcceptanceReport:
    """Build the report.

    ``closed_form[cal][method] = (translation m, rotation rad)`` against the BA for
    ``cal`` in ``("X", "Y")``; ``half_widths`` has keys ``X.trans`` (m), ``X.rot`` (rad),
    ``Y.trans``, ``Y.rot``.
    """
    th = AcceptanceThresholds() if thresholds is None else thresholds
    checks: list[Check] = []
    ratio = heldout_rms_px / train_rms_px if train_rms_px > 0 else np.inf
    checks.append(
        Check(
            "heldout_over_train_rms",
            float(ratio),
            th.heldout_train_ratio,
            bool(ratio <= th.heldout_train_ratio),
            "",
            f"robust RMS {heldout_rms_px:.3f} / {train_rms_px:.3f} px (W anchor + G flag)",
        )
    )
    for cal in ("X", "Y"):
        for m, (dt, dr) in sorted(closed_form.get(cal, {}).items()):
            gated = m in th.closed_form_methods
            ok_t = dt * 1e3 <= th.closed_form_mm
            ok_r = np.rad2deg(dr) <= th.closed_form_deg
            checks.append(
                Check(
                    f"closed_form_{cal}_{m}_mm",
                    dt * 1e3,
                    th.closed_form_mm if gated else None,
                    bool(ok_t) if gated else None,
                    "mm",
                    "translation of T_BA^-1 T_cf" + ("" if gated else "; not in the README list"),
                )
            )
            checks.append(
                Check(
                    f"closed_form_{cal}_{m}_deg",
                    float(np.rad2deg(dr)),
                    th.closed_form_deg if gated else None,
                    bool(ok_r) if gated else None,
                    "deg",
                    "rotation of T_BA^-1 T_cf" + ("" if gated else "; not in the README list"),
                )
            )
    limits = {
        "X.trans": (th.hw_X_mm, 1e3, "mm"),
        "X.rot": (th.hw_X_deg, float(np.rad2deg(1.0)), "deg"),
        "Y.trans": (th.hw_Y_mm, 1e3, "mm"),
        "Y.rot": (th.hw_Y_deg, float(np.rad2deg(1.0)), "deg"),
    }
    for key, (lim, factor, unit) in limits.items():
        v = half_widths[key] * factor
        checks.append(
            Check(
                f"bootstrap_halfwidth_{key}",
                float(v),
                lim,
                bool(v <= lim),
                unit,
                f"{int(round(100 * th.conf))} % percentile half-width, worst principal axis",
            )
        )
    if loop_px is not None:
        checks.append(
            Check(
                "fk_free_loop_G_anchor",
                float(loop_px),
                th.loop_px,
                bool(loop_px <= th.loop_px),
                "px",
                "static G PnP of the anchor vs Y T_B_anchor, RMS over all corners",
            )
        )
    checks.append(
        Check("chain_heldout_W_median", float(chain_median_px), None, None, "px", "reported")
    )
    checks.append(Check("chain_heldout_W_p95", float(chain_p95_px), None, None, "px", "reported"))
    return AcceptanceReport(tuple(checks))
