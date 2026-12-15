# G0 pre-registration: draft

> **Draft, not frozen; no tag exists.** This file collects what the annotated git tag
> `prereg/g0` must freeze (README section 9, day 0; README section 8, "Statistics and
> pre-registration"). It binds nothing until the owner has reviewed it, settled the open
> items below and created the tag. From the tag on, every change goes into
> [`DEVIATIONS.md`](../../DEVIATIONS.md) (a template with no entries yet) with a date and a
> reason.

Status on 2026-12-15: the simulator, the baselines, the scoring, the runner and the
decision table are implemented and unit-tested (not yet committed when this draft was
written). Nothing has been simulated on the realistic region R, and no wrong-twin rate
exists for any cell in R (README section 9 discipline). Every number below that was not
measured on this robot is an estimate (est.); vendor facts are UNVERIFIED.

## 1. What the tag freezes

README section 9 (day 0) and section 8: tau, R, the simulator specification, the decision
table, the override rule, the secondary statistic `W*_prop` and the analysis-script hash.
This draft adds the Monte Carlo sizes, the prior error model, the baseline definitions,
the scoring and the output list, because each of them changes `W*`.

## 2. Question and rule

* GO for the learned-association branch (M4b) iff
  `W* = min_{B in {B3, B5}} WTR_R(B) >= tau`, with **tau = 2.5 %** and a **sensitivity
  band of 2.0-3.0 %** (README sections 2 and 9; ADR-010).
* `WTR_R(B)` is the unweighted mean of the per-cell WTR over the grid C (README section 9
  formula).
* Misses (`g_e` empty) are reported as MR and are not wrong twins (README section 8,
  ADR-059); `W*` uses WTR only.
* README section 9: "Harmful and benign swaps are reported separately; at G0 the harmful
  share comes only from the planted real approaches, and the simulator reports total WTR and
  the miss rate MR."
* Secondary statistic, reported next to `W*`: `W*_prop = WTR_R(B5p)` (ADR-067). Whether
  `W*_prop < 2.0 %` caps the outcome at GO-marginal is open (section 10, item 1).

## 3. Realistic region R and grid

| Factor | Definition (README section 9, quoted; maths in ASCII) |
|---|---|
| Twin spacing rho | 1.0-2.0 (edge gap at most one diameter) |
| Global depth sigma_z^G | 20-30 mm |
| FK, hand-eye and latency errors | measured on the SO-101 (days 5-8), bootstrap-resampled |
| Approach speed; wrist sensor | 0.05, 0.10, 0.20 m/s; RGB-D (primary); RGB-only as a separate map and robustness variant |
| Approach angle; target visibility in G | uniform 40-80 deg between the W viewing ray at handoff and the G optical axis (matching §5; measured on the rig at G0); >= 50 % |

Grid C = {1.0, 1.25, 1.5, 1.75, 2.0} rho x {20, 25, 30} mm x {0.05, 0.10, 0.20} m/s, 45
cells, RGB-D wrist.

Note (this draft, not README text): until the day 5-8 measurements exist, the robot errors
come from the prior model of section 6 (est.).

## 4. Monte Carlo sizes and random streams

| Item | Value | Source |
|---|---|---|
| Evaluation handoffs per cell | 20,000 (Wilson half-width about +-0.22 points at 2.5 %) | README section 9 |
| Monte Carlo interval of WTR_R | about +-0.03 points (45 cells x 20,000 at 2.5 %); covers Monte Carlo noise only, not the error model | computed |
| B5 tuning episodes per cell and wrist sensor | 2,000 held-out episodes (purpose `tune`, own random streams), used before any evaluation episode is scored | est. budget |
| Random streams | `SeedSequence(entropy=20261215, spawn_key=(configuration hash, cell key, purpose, chunk))`, chunks of 1,000 episodes | `sim/g0/SPEC.md` E16 |
| Variants | errors x0.75 (45 cells), x1.25 (45), rho 1.0-1.5 (27, base episodes), rho 1.0-2.5 (63, 18 new), sigma 15-35 mm (75, 30 new), approach angle 0-90 deg (45), Student-t with 4 dof (45), RGB-only wrist (45, base episodes) | README section 9 |
| Total | 273 generation units, 318 cell evaluations, 6.0 M episodes | `sim/g0/SPEC.md` R1 |
| Runtime | projected 10.5-12.9 CPU hours, about 2.3-3.5 hours on 4 worker processes (est. from cells outside R; cost inside R may differ) | `sim/g0/SPEC.md` "Runtime" |

## 5. Simulator specification

The specification is [`sim/g0/SPEC.md`](../../sim/g0/SPEC.md): sections "World" (W1-W15),
"Episode" (E1-E18) and "Baselines, scoring and outputs" (S1-R3), plus its known
limitations. At freeze, record:

* the sha256 of `sim/g0/SPEC.md` (to fill in at freeze);
* the base configuration hash `SimConfig().generation_hash()` (to fill in at freeze from the
  committed tree; the uncommitted working tree gave
  `a8339f3072e8a064a773526ae4969a3bc816811b6d9bd8c10c8bf7cff5b2fddb` on 2026-12-15, and any
  edit of the configuration changes it and every random stream);
* the analysis-code hash, `python -m sim.g0.run --code-hash` (sha256 over
  `sim/g0/*.py`, `sim/g0/conf/*.yaml` and `dpt/**/*.py`; to fill in at freeze).

## 6. Prior error model (est.; replaced by the measured errors of days 5-8)

| Term | Prior | Source |
|---|---|---|
| Hand-eye X = T_E_W | 1.0 mm and 0.15 deg per axis | README section 5 acceptance (2 mm, 0.3 deg) / 1.96, est. |
| Robot-world Y = T_G_B | 1.5 mm and 0.10 deg per axis; X-Y cross block 0 | README section 5 acceptance (3 mm, 0.2 deg) / 1.96, est. |
| FK residual (tier 0, flange twist) | 2.0 mm and 0.3 deg per axis, one draw per episode | README section 5, est. |
| Latency | offset 1 ms per episode, jitter 2 ms per frame | README section 5 thresholds, est. |
| G depth scale s_G | 0 | not listed in README section 9 |
| G fruit-centre depth | sigma_z(D) = 2.2 + 10.0 D^2 mm (D in m) | README section 9 fit, est. |
| G lateral | 2 px of mask-centroid noise | README section 9, est. |
| Ledger radius | 1.5 mm | est. |
| W detection | visible centre + 2 px; detected with p = clip((nu - 0.1) / 0.4, 0, 1) | README section 9, est. |
| W depth (RGB-D) | 0.5 + 20 Z^2 mm, valid 0.07-0.5 m (D405 range UNVERIFIED); kappa_W = 1 | est. |
| Fruit | d_bar ~ U(25, 35) mm, c/a ~ U(1.0, 1.2), 0-3 extra fruit | README section 9, est. |
| Cameras | W D405 848 x 480 at 30 Hz, G D435i 1920 x 1080 (fields of view UNVERIFIED) | README section 5 |

The measured run (days 13-14) replaces the robot rows by the bootstrap of the day 5-8
measurements (README section 9: X and Y jointly, the FK residual net of X, Y and
measurement noise, the latency offset and jitter) and the G depth row by the measured G
fruit-centroid depth sigma. **Not implemented yet:** a loader for the measured errors;
the procedure must be fixed in code before the final maps (section 10, item 6).

## 7. Baselines (details: `sim/g0/SPEC.md` S1, B3-1 to A1)

All three read the same oracle W detections, ledger and method chain (README section 8,
"Fairness").

* **B3** (README section 9: lowest image-plane error at the first W frame, held by 2D IoU
  tracking): lock at the first frame of the approach with at least one W detection, on the
  detection nearest to the projected G estimate of the target; then a SORT-style IoU
  tracker (IoU >= 0.3, coasting <= 5 frames, no re-acquisition). No depth.
* **B5** (README sections 8 and 9): per frame, every ledger entry, S = sigma_iso^2 I,
  chi-square gate (alpha = 0.003; gamma_2 = 11.62, gamma_3 = 13.93 with wrist depth),
  likelihood-ratio costs, dustbins, Hungarian; 3D gate isotropic at the 0.15 m standoff.
  sigma_iso tuned per cell and wrist sensor over 2^(k/2) px, k = 2..16 (15 values,
  2-256 px): the lowest WTR among values whose MR is within 1 point of the lowest MR,
  then the lowest MR, then the smallest sigma.
* **B5p** (README section 8): M5 stage 1 alone with the propagated S_ij and the common
  correction (3 iterations), carried across frames for the static error terms (latency
  reset every frame); window, births, gaps and deaths off.
* Shared stage-1 inputs: lambda_clut = 1 / (848 x 480) px^-2, p_vis P_D = 0.9 (est.).

## 8. Scoring and outputs

* Scoring (README section 8, approach-only mode): every event acts at the terminal frame;
  `g_e` = GT fruit of the detection carrying the committed ID at the act frame, or at its
  last attached frame within 0.5 s, else a miss; WTR + MR + correct = 1; HS@1 as defined
  in README section 8 (N_h counts every event with a GT handoff); Wilson 95 % intervals per
  cell.
* Outputs (README section 9): per cell n, wrong-twin count, miss count, HS@1 with its
  Wilson CI; `WTR_R` per baseline; `W*`; `W*_prop`; each error term's share of tr S (target
  entry, pixel block, at t_0); `W*` by approach-angle band (10 deg bands of the drawn
  angle); every robustness variant and the robust flag; B3 and B5 (and B5p) failure-region
  maps per speed and wrist sensor; miss counts.

## 9. Decision table (README section 9)

| Outcome | Condition | Consequence (README section 9, quoted; maths in ASCII) |
|---|---|---|
| GO | W* >= 3.0 %, or >= 2.5 % and robust | build M4b; RQ3 includes embeddings; second testbed unlocked after PUB1 is submitted |
| GO-marginal | 2.5 % <= W* < 3.0 % and not robust, or the override fires | M4b time-boxed to <= 4 weeks; second testbed as for GO. **Kill rule at G2:** keep M4b only if it cuts WTR in F by >= 25 % relative to the version without embeddings, CI excluding 0; on real events if the comparator's WTR in F is >= 8 %, otherwise on `synthetic_v1` with a real point estimate > 0 |
| NO-GO-marginal | 2.0 % <= W* < 2.5 % | no embeddings now; one re-decision at G1 with the simulator recalibrated on `lab_v0` and its real counts as a check |
| NO-GO | W* < 2.0 % | the project becomes benchmark + failure-region map + ILP births, deaths and write-back + verify-before-act + W2G; M4a stays; no second testbed unless the charter is changed to make it primary |
| Hardware branch (independent) | §5 Lite 6 trigger (A) or (B), evaluated on the G0 measurements | evaluate the Lite 6 upgrade (§5) |
| Provisional (independent) | SO-101 errors not measured by day 8 | decide on the prior error model, label it provisional, re-decide once measured |

The §5 Lite 6 trigger (README section 5, quoted): "(A) eta_FK >= 0.5 and the FK r95 at W is
>= 0.4 d_min (8 mm for 20 mm fruit), or (B) the median 3D error at contact exceeds 10 mm in a
pilot with oracle identities".

Real-data checks and robustness (README section 9, quoted; maths in ASCII):

* **Robust**: "The decision is *robust* if every variant lands on the same side of tau:
  errors x0.75 and x1.25; rho ranges 1.0-1.5 and 1.0-2.5; sigma range 15-35 mm; approach
  angle uniform 0-90 deg; Gaussian vs Student-t (4 degrees of freedom) errors; RGB-only
  wrist. W* is also reported by approach-angle band."
* **Override**: "if the best of B3/B5 makes >= 3 wrong-twin errors among the 16 real
  approaches in R, the outcome is at least GO-marginal whatever the simulator says (at a
  true WTR of 2.5 %, P(>= 3 of 16) = 0.0069); the override can only upgrade."
* **Zero errors prove little**: "0 of 16 has probability 0.67 at 2.5 %, so the simulator
  carries that case."
* **Controls**: "any wrong twin among the 4 controls points to a pipeline bug and is
  investigated first." (The controls are G at 0.6 m, rho >= 3; README section 9, days
  10-11.)
* **Inflation**: "the 20 NIS samples (2 dof) share one calibration, so the 95 % chi-square
  interval of their mean, [1.22, 2.97], is only a screen (§6, M2). Outside it, sigma_z(D) is
  first rescaled from the along-ray component of the real ledger residuals (mu - x^gt from
  the day-9 V1 survey), then the robot-error covariances are rescaled by one common factor
  taken only from the 4 near-range controls and static-arm frames where the ledger term is
  <= 20 % of tr S; the maps are re-run, and both factors and both map versions are
  reported."

Readings in this draft (not README text; the owner confirms or changes them before the tag):
"the same side of tau" is taken as the side of the base `W*`, with a missing variant
treated as not robust; "the best of B3/B5" is the smaller of the two real wrong-twin counts;
the variants and their cell counts are those of section 4.

Implementation: `sim/g0/decision.py` (`decide`, `is_robust`, `override_fires`), tested on
every branch; the numbers 0.0069, 0.67 and [1.22, 2.97] are reproduced in
`tests/sim/test_decision.py`.

## 10. Open items the owner must settle before tagging

1. **W*_prop cap** (README section 19, charter confirmation): does `W*_prop < 2.0 %` cap
   the outcome at GO-marginal? The code reports the case and applies the cap only if
   `cap_on_w_prop` is set (default off, matching "the rule itself is unchanged").
2. **Joint-compatibility variant of B5** (README section 19, before day 0): does it enter
   G0? Not implemented.
3. **B3 lock frame**: "first W frame" read as the first frame with a W detection
   (`sim/g0/SPEC.md` B3-1). Consequence: B3 commits at the pre-pose, 0.17-0.24 m from the
   fruit; at zero noise it already errs in 5.3 % (rho 1.0) and 1.5 % (rho 1.5) of 1,000
   episodes each, every time with the target undetected or partly occluded at its lock frame
   (`sim/g0/SPEC.md` "Measured outside R"), so README's zero-noise sanity statement holds
   for B5 and B5p but not for B3.
4. **B5 tuning criterion**: the 1-point MR guard (`sim/g0/SPEC.md` B5-3) is not in the
   README. Without it, "lowest WTR, then lowest MR" can pick a gate so tight that B5
   rarely attaches (WTR near 0, MR near 1), which would lower `W*` toward NO-GO; setting
   `mr_tolerance: 1.0` in `sim/g0/conf/baselines.yaml` restores the plain rule.
5. **Stage-1 inputs** lambda_clut and p_vis P_D (A1), the B5p carried correction (B5p-2)
   and the 10 deg angle bands (O3).
6. **Measured errors**: the loader and resampling procedure for the day 5-8 measurements
   (section 6) and the handling of a provisional decision (re-run once measured).
7. **Freeze identifiers**: fill in the sha256 of `sim/g0/SPEC.md`, the configuration
   hash and the code hash (section 5) from the committed tree.

## 11. Owner checklist before `prereg/g0`

- [ ] Read `sim/g0/SPEC.md` (World, Episode, Baselines, scoring and outputs) and accept or
      change every "est." and "choice" row.
- [ ] Settle items 10.1-10.6; record each answer here.
- [ ] Commit the code, run the tests (`.venv/bin/python -m pytest tests/sim`), then fill in
      section 5 from the committed tree.
- [ ] Commit `DEVIATIONS.md` (created on 2026-12-15 as a template with no entries; columns
      #, date, rule, change, reason, impact, link).
- [ ] Change the status line of this file from draft to frozen in the same commit.
- [ ] Create the annotated tag (signed if a key is set up) on that commit and push it.
      Only then may the grid in R run: `python -m sim.g0.run --variant all --png
      --confirm-prereg` (the runner refuses R without the tag).

## 12. Deliverables (README section 9)

Tags `prereg/g0` and `g0/decision`; simulator code and configuration; a measured SO-101
error report; B3 and B5 failure-region maps per speed and wrist sensor with all variants,
`W*` by approach-angle band, `W*_prop`, miss counts and the error-term shares of tr S; the
measured G fruit-centroid depth sigma; `v0_pilot` with raw, harmful, benign and miss
counts; the video, slides and memo.

## 13. Deviation policy

After the tag, any change to a frozen item (section 1), to `sim/g0/SPEC.md`, to the
configuration (which changes `SimConfig.generation_hash()` and every random stream) or to
the analysis code (which changes the code hash) is logged in `DEVIATIONS.md` with the date,
the change, the reason and its effect on `W*`, and both results are reported where the
change affects a reported number (README section 8).
