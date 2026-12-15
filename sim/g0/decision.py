"""The G0 decision table of README section 9 as code.

README section 2 ("G0 rule") and section 9: GO for the learned-association branch (M4b)
iff ``W* = min_{B in {B3, B5}} WTR_R(B) >= tau`` with ``tau = 2.5 %`` and a sensitivity
band of 2.0-3.0 %. The table (README section 9, last table):

====================  =================================================================
Outcome               Condition
====================  =================================================================
GO                    ``W* >= 3.0 %``, or ``>= 2.5 %`` and robust
GO-marginal           ``2.5 % <= W* < 3.0 %`` and not robust, or the override fires
NO-GO-marginal        ``2.0 % <= W* < 2.5 %``
NO-GO                 ``W* < 2.0 %``
Hardware branch       README section 5 Lite 6 trigger (A) or (B) on the G0 measurements
(independent)
Provisional           SO-101 errors not measured by day 8
(independent)
====================  =================================================================

* **Robust** (README section 9): every robustness variant lands on the same side of tau
  (errors x0.75 and x1.25; rho ranges 1.0-1.5 and 1.0-2.5; sigma range 15-35 mm; approach
  angle 0-90 deg; Student-t errors; RGB-only wrist).
* **Override** (README section 9, "Real-data checks"): if the best of B3/B5 makes >= 3
  wrong-twin errors among the 16 real approaches in R, the outcome is at least GO-marginal
  whatever the simulator says; it can only upgrade (at a true WTR of 2.5 %,
  ``P(>= 3 of 16) = 0.0069``). "Best of B3/B5" is read as the smaller of the two real
  wrong-twin counts, matching ``W* = min``. *Zero errors prove little*: 0 of 16 has
  probability 0.67 at 2.5 %, so the simulator carries that case (no downgrade).
* **Controls**: any wrong twin among the 4 controls points to a pipeline bug and is
  investigated first; the decision is flagged as on hold, not changed.
* **Inflation screen**: the mean NIS of the 20 real residuals (2 dof) against the
  simulator's ``S`` is screened with the 95 % chi-square interval of the mean,
  ``[1.22, 2.97]``; outside it, the README's inflation procedure re-runs the maps (that
  procedure is not automated here).
* ``W*_prop = WTR_R(B5p)`` is reported next to ``W*``; whether ``W*_prop < 2.0 %`` should cap
  the outcome at GO-marginal is an open charter question (README section 19), so the cap
  is off by default (``cap_on_w_prop``) and only flagged.

Nothing here has been evaluated on real data or on the realistic region: the G0 grid is
not pre-registered yet (README section 9).
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from enum import StrEnum

from scipy import stats

from dpt.core.stats import chi2_mean_band

#: README sections 2 and 9: G0 threshold on W*.
TAU = 0.025
#: README section 9: sensitivity band of tau.
BAND: tuple[float, float] = (0.020, 0.030)
#: README section 9 override: wrong twins of the best of B3/B5 among the real approaches in R.
OVERRIDE_MIN_WRONG = 3
N_REAL_IN_R = 16
N_CONTROLS = 4
#: README section 9: the 20 real NIS samples have 2 dof.
N_NIS = 20
NIS_DOF = 2
#: README section 9 robustness variants (names of ``sim.g0.config.VARIANTS``).
ROBUSTNESS_VARIANTS: tuple[str, ...] = (
    "errors_x0.75",
    "errors_x1.25",
    "rho_1.0-1.5",
    "rho_1.0-2.5",
    "sigma_15-35mm",
    "angle_0-90deg",
    "student_t4",
    "rgb_only",
)


class Outcome(StrEnum):
    """README section 9 outcomes, ordered from NO-GO to GO."""

    NO_GO = "NO-GO"
    NO_GO_MARGINAL = "NO-GO-marginal"
    GO_MARGINAL = "GO-marginal"
    GO = "GO"

    @property
    def rank(self) -> int:
        return _RANK[self]


_RANK = {
    Outcome.NO_GO: 0,
    Outcome.NO_GO_MARGINAL: 1,
    Outcome.GO_MARGINAL: 2,
    Outcome.GO: 3,
}

#: README section 9 consequences (abridged; the README is canonical).
CONSEQUENCE: dict[Outcome, str] = {
    Outcome.GO: (
        "build M4b; RQ3 includes embeddings; second testbed unlocked after PUB1 is submitted"
    ),
    Outcome.GO_MARGINAL: (
        "M4b time-boxed to <= 4 weeks; second testbed as for GO; kill rule at G2 (keep M4b "
        "only if it cuts WTR in F by >= 25 % relative to the version without embeddings, "
        "CI excluding 0)"
    ),
    Outcome.NO_GO_MARGINAL: (
        "no embeddings now; one re-decision at G1 with the simulator recalibrated on lab_v0 "
        "and its real counts as a check"
    ),
    Outcome.NO_GO: (
        "the project becomes benchmark + failure-region map + ILP births, deaths and "
        "write-back + verify-before-act + W2G; M4a stays; no second testbed unless the "
        "charter is changed to make it primary"
    ),
}


def simulator_outcome(
    w_star: float, robust: bool, *, tau: float = TAU, band: tuple[float, float] = BAND
) -> Outcome:
    """Outcome from the simulator alone (README section 9 table, override not applied)."""
    if not math.isfinite(w_star):
        raise ValueError("W* must be finite")
    lo, hi = band
    if not lo <= tau <= hi:
        raise ValueError("tau must lie inside the sensitivity band")
    if w_star >= hi or (w_star >= tau and robust):
        return Outcome.GO
    if w_star >= tau:
        return Outcome.GO_MARGINAL
    if w_star >= lo:
        return Outcome.NO_GO_MARGINAL
    return Outcome.NO_GO


def is_robust(w_star: float, w_star_by_variant: Mapping[str, float], *, tau: float = TAU) -> bool:
    """README section 9: every variant lands on the same side of tau as the base ``W*``."""
    side = w_star >= tau
    return all((w >= tau) == side for w in w_star_by_variant.values())


def missing_variants(
    w_star_by_variant: Mapping[str, float], required: Sequence[str] = ROBUSTNESS_VARIANTS
) -> list[str]:
    """Robustness variants of README section 9 that have no ``W*`` yet."""
    return [v for v in required if v not in w_star_by_variant]


def override_fires(
    wrong_b3: int, wrong_b5: int, *, threshold: int = OVERRIDE_MIN_WRONG, n: int = N_REAL_IN_R
) -> bool:
    """README section 9 override: the best of B3/B5 makes >= 3 wrong twins in the 16."""
    for k in (wrong_b3, wrong_b5):
        if not 0 <= k <= n:
            raise ValueError(f"wrong-twin counts must lie in 0..{n}")
    return min(wrong_b3, wrong_b5) >= threshold


def apply_override(outcome: Outcome, fired: bool) -> Outcome:
    """The override can only upgrade, to at least GO-marginal (README section 9)."""
    if fired and outcome.rank < Outcome.GO_MARGINAL.rank:
        return Outcome.GO_MARGINAL
    return outcome


def binomial_tail(k: int, n: int, p: float) -> float:
    """``P(X >= k)`` for ``X ~ Binomial(n, p)`` (README: P(>= 3 of 16) = 0.0069 at 2.5 %)."""
    return float(stats.binom.sf(k - 1, n, p))


def prob_zero(n: int, p: float) -> float:
    """``P(X = 0)`` for ``X ~ Binomial(n, p)`` (README: 0 of 16 has probability 0.67)."""
    return float((1.0 - p) ** n)


def nis_screen_band(n: int = N_NIS, dof: int = NIS_DOF, conf: float = 0.95) -> tuple[float, float]:
    """95 % chi-square interval of the mean of ``n`` NIS values (README: [1.22, 2.97])."""
    return chi2_mean_band(dof, n, conf)


def nis_screen(nis: Sequence[float], *, dof: int = NIS_DOF, conf: float = 0.95) -> bool:
    """True if the mean NIS lies inside its chi-square band; False triggers the README's
    inflation procedure (rescale ``sigma_z(D)`` first, then one robot-error factor)."""
    if len(nis) == 0:
        raise ValueError("need at least one NIS value")
    lo, hi = chi2_mean_band(dof, len(nis), conf)
    mean = float(sum(nis)) / len(nis)
    return lo <= mean <= hi


@dataclass(frozen=True)
class RealChecks:
    """Real-data inputs of README section 9 (``v0_pilot``, days 10-12).

    Attributes:
        wrong_b3, wrong_b5: wrong-twin errors of B3 and B5 among the real approaches in R.
        n_in_R: real approaches in R (16 planned).
        control_wrong: wrong twins (any of B3, B5, B5p) among the 4 near-range controls.
    """

    wrong_b3: int
    wrong_b5: int
    n_in_R: int = N_REAL_IN_R
    control_wrong: int = 0


@dataclass(frozen=True)
class HardwareChecks:
    """README section 5 Lite 6 trigger inputs (G0 measurements; None = not measured).

    (A) ``eta_FK >= 0.5`` and the FK r95 at W is ``>= 0.4 d_min``; (B) the median 3D error
    at contact exceeds 10 mm in a pilot with oracle identities.
    """

    eta_fk: float | None = None
    fk_r95_m: float | None = None
    d_min_m: float | None = None
    contact_error_median_m: float | None = None
    eta_fk_min: float = 0.5
    r95_factor: float = 0.4
    contact_error_max_m: float = 0.010

    def trigger_a(self) -> bool:
        if self.eta_fk is None or self.fk_r95_m is None or self.d_min_m is None:
            return False
        return self.eta_fk >= self.eta_fk_min and self.fk_r95_m >= self.r95_factor * self.d_min_m

    def trigger_b(self) -> bool:
        m = self.contact_error_median_m
        return m is not None and m > self.contact_error_max_m

    def fires(self) -> bool:
        return self.trigger_a() or self.trigger_b()


@dataclass(frozen=True)
class DecisionInputs:
    """Everything the README section 9 decision table reads.

    Attributes:
        w_star: ``min(WTR_R(B3), WTR_R(B5))`` of the base grid.
        w_star_by_variant: ``W*`` of every robustness variant (README section 9).
        w_star_prop: ``WTR_R(B5p)`` (secondary statistic), or None.
        real: real-data checks, or None before days 10-12.
        errors_measured_by_day8: SO-101 errors measured by day 8; False = prior error model.
        hardware: Lite 6 trigger inputs, or None.
        cap_on_w_prop: apply the open charter question's cap (default off; README section 19).
        tau, band: threshold and sensitivity band.
    """

    w_star: float
    w_star_by_variant: Mapping[str, float] = field(default_factory=dict)
    w_star_prop: float | None = None
    real: RealChecks | None = None
    errors_measured_by_day8: bool = False
    hardware: HardwareChecks | None = None
    cap_on_w_prop: bool = False
    tau: float = TAU
    band: tuple[float, float] = BAND


@dataclass(frozen=True)
class Decision:
    """Result of :func:`decide` (README section 9 table)."""

    outcome: Outcome
    simulator_outcome: Outcome
    robust: bool
    robustness_complete: bool
    missing_variants: tuple[str, ...]
    override_fired: bool
    provisional: bool
    controls_alarm: bool
    hardware_branch: bool
    w_prop_cap_would_apply: bool
    w_prop_cap_applied: bool
    consequence: str
    notes: tuple[str, ...]

    def as_dict(self) -> dict[str, object]:
        return {
            "outcome": str(self.outcome),
            "simulator_outcome": str(self.simulator_outcome),
            "robust": self.robust,
            "robustness_complete": self.robustness_complete,
            "missing_variants": list(self.missing_variants),
            "override_fired": self.override_fired,
            "provisional": self.provisional,
            "controls_alarm": self.controls_alarm,
            "hardware_branch": self.hardware_branch,
            "w_prop_cap_would_apply": self.w_prop_cap_would_apply,
            "w_prop_cap_applied": self.w_prop_cap_applied,
            "consequence": self.consequence,
            "notes": list(self.notes),
        }


def decide(inp: DecisionInputs) -> Decision:
    """Apply the README section 9 decision table.

    Order: simulator outcome from ``W*`` and robustness; the real-data override (upgrade
    only); the optional ``W*_prop`` cap (open charter question, off by default); then the
    independent flags (provisional, controls, hardware branch).
    """
    notes: list[str] = []
    missing = tuple(missing_variants(inp.w_star_by_variant))
    robust = is_robust(inp.w_star, inp.w_star_by_variant, tau=inp.tau)
    if missing:
        notes.append(
            "robustness incomplete: no W* for " + ", ".join(missing) + " (treated as not robust)"
        )
        robust = False
    sim = simulator_outcome(inp.w_star, robust, tau=inp.tau, band=inp.band)
    outcome = sim
    fired = False
    controls_alarm = False
    if inp.real is not None:
        fired = override_fires(inp.real.wrong_b3, inp.real.wrong_b5, n=inp.real.n_in_R)
        outcome = apply_override(outcome, fired)
        if fired:
            notes.append("override: the best of B3/B5 made >= 3 wrong twins among the real R")
        if min(inp.real.wrong_b3, inp.real.wrong_b5) == 0:
            notes.append("0 real wrong twins prove little (P = 0.67 at 2.5 %); simulator carries")
        controls_alarm = inp.real.control_wrong > 0
        if controls_alarm:
            notes.append("wrong twin among the controls: pipeline bug, investigate first")
    else:
        notes.append("no real-data checks yet (override and controls not evaluated)")
    lo = inp.band[0]
    cap_would = inp.w_star_prop is not None and inp.w_star_prop < lo and outcome == Outcome.GO
    cap_applied = bool(cap_would and inp.cap_on_w_prop)
    if cap_applied:
        outcome = Outcome.GO_MARGINAL
    if cap_would:
        notes.append(
            "W*_prop < 2.0 %: the open charter question (README section 19) would cap at "
            f"GO-marginal ({'applied' if cap_applied else 'not applied'})"
        )
    provisional = not inp.errors_measured_by_day8
    if provisional:
        notes.append("provisional: decided on the prior error model; re-decide once measured")
    hw = inp.hardware.fires() if inp.hardware is not None else False
    if hw:
        notes.append("hardware branch: evaluate the Lite 6 upgrade (README section 5)")
    return Decision(
        outcome=outcome,
        simulator_outcome=sim,
        robust=robust,
        robustness_complete=not missing,
        missing_variants=missing,
        override_fired=fired,
        provisional=provisional,
        controls_alarm=controls_alarm,
        hardware_branch=hw,
        w_prop_cap_would_apply=bool(cap_would),
        w_prop_cap_applied=cap_applied,
        consequence=CONSEQUENCE[outcome],
        notes=tuple(notes),
    )
