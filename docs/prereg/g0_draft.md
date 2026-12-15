# G0 pre-registration: draft

> **Draft, not frozen; no tag exists.** This file collects what the annotated git tag
> `prereg/g0` must freeze (README section 9, day 0; README section 8, "Statistics and
> pre-registration"). It binds nothing until the owner has accepted ADR-070 together with it,
> settled the open items of section 10.2 and created the tag. From the tag on, every change
> goes into [`DEVIATIONS.md`](../../DEVIATIONS.md) (a template with no entries yet) with a
> date and a reason.

Status on 2026-12-15: the simulator, the baselines, the scoring, the runner, the decision
table and the measured-error input are implemented and unit-tested on synthetic data only.
The first version is in commit b7ff6c0; the changes for ADR-070 and ADR-071 were not yet
committed when this draft was updated. ADR-070 (README section 19) is *proposed*: it records
the G0 definitions that README section 9 leaves open and is accepted together with this
draft (section 10.1); ADR-071 (estimator corrections) is accepted. Nothing has been
simulated on the realistic region R, and no wrong-twin rate exists for any cell in R
(README section 9 discipline). Every number below that was not measured on this robot is an
estimate (est.); vendor facts are UNVERIFIED.

## 1. What the tag freezes

README section 9 (day 0) and section 8: tau, R, the simulator specification, the decision
table, the override rule, the secondary statistic `W*_prop` and the analysis-script hash.
This draft adds the Monte Carlo sizes, the prior error model, the procedure that turns the
day 5-8 measurements into simulator input, the baseline definitions, the scoring and the
output list, because each of them changes `W*`. The definitions README section 9 leaves open
are ADR-070's items D1-D12 (section 10.1); README section 9: "The implementation choices
this specification leaves open are fixed in `sim/g0/SPEC.md` and ADR-070."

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
* Secondary statistic, reported next to `W*`: `W*_prop = WTR_R(B5p)` (ADR-067), a
  first-order statistic at G0 (ADR-070 D5). Whether `W*_prop < 2.0 %` caps the outcome at
  GO-marginal is open (section 10.2, item 1).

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
come from the prior model of section 6.1 (est.); the measured run of days 13-14 replaces
them with a `measured_errors.json` file (section 6.2).

## 4. Monte Carlo sizes and random streams

| Item | Value | Source |
|---|---|---|
| Evaluation handoffs per cell | 20,000 (Wilson half-width about +-0.22 points at 2.5 %) | README section 9 |
| Monte Carlo interval of WTR_R | about +-0.03 points (45 cells x 20,000 at 2.5 %); covers Monte Carlo noise only, not the error model | computed |
| B5 tuning episodes | 2,000 held-out episodes per cell (purpose `tune`, own random streams), pooled per (variant, sigma_z^G level, speed, wrist sensor) over the variant's rho levels: 10,000 per group on the base grid (6,000 for rho 1.0-1.5, 14,000 for rho 1.0-2.5); fixed before any evaluation episode is scored | est. budget; ADR-070 D3 |
| Random streams | `SeedSequence(entropy=20261215, spawn_key=(configuration hash, cell key, purpose, chunk))`, chunks of 1,000 episodes | `sim/g0/SPEC.md` E16 |
| Variants | robot-side errors x0.75 (45 cells) and x1.25 (45), rho 1.0-1.5 (27, base episodes), rho 1.0-2.5 (63, 18 new), sigma 15-35 mm (75, 30 new), approach angle 0-90 deg (45), Student-t with 4 dof (45), RGB-only wrist (45, base episodes) | README section 9; ADR-070 D7 |
| Total | 273 generation units, 318 unit-wrist evaluations, 435 (variant, cell) results, 87 B5 tuning groups, 6.0 M episodes | `sim/g0/SPEC.md` R1 |
| Runtime | projected 10.5-12.9 CPU hours (10.7 with B5 at up to 753 sigma_iso values per evaluation chunk index), about 2.3-3.5 hours on 4 worker processes (est. from cells outside R on the 4-core development container; cost inside R may differ) | `sim/g0/SPEC.md` "Runtime" |

## 5. Simulator specification

The specification is [`sim/g0/SPEC.md`](../../sim/g0/SPEC.md): sections "World" (W1-W15),
"Episode" (E1-E19) and "Baselines, scoring and outputs" (S1-R4), plus its known
limitations. At freeze, record:

* the sha256 of `sim/g0/SPEC.md` (to fill in at freeze; ADR-070 D11 freezes the file by its
  own sha256, not by the code hash);
* the base configuration hash `SimConfig().generation_hash()` (to fill in at freeze from the
  committed tree; the uncommitted working tree gave
  `a8339f3072e8a064a773526ae4969a3bc816811b6d9bd8c10c8bf7cff5b2fddb` on 2026-12-15, before
  and after the measured-error input was added: the optional field `ErrorConfig.measured` is
  left out of the hash while it is unset, so the prior model's hash and random streams are
  unchanged; any edit of the configuration changes the hash and every random stream);
* the analysis-code hash, `python -m sim.g0.run --code-hash`: sha256 over the
  repository-relative paths and bytes of the simulator's import closure inside the
  repository (`sim/__init__.py`, `sim/g0/*.py`, `dpt/__init__.py`, `dpt/core/*.py`,
  `dpt/prior/*.py`, `dpt/assoc/*.py`, `dpt/platform/__init__.py`, `dpt/platform/so101.py`,
  `dpt/platform/reach.py`) and of the data files it reads
  (`hardware/so101/so101_new_calib.urdf`, `hardware/so101/mount_d405.yaml`,
  `hardware/so101/README.md` with the URDF pin, `sim/g0/conf/*.yaml`).
  `dpt/platform/calib`, `capture`, `recorder` and `dpt/cli` are outside it (ADR-070 D11), so
  bring-up fixes there do not change it. Planned arm-control and safety code goes into new
  modules the simulator never imports (`dpt.platform.safety`, `dpt.platform.arm`), never
  into `so101.py`, `reach.py` or `dpt/platform/__init__.py`, so writing it after the tag
  changes no hashed file. `tests/sim/test_run.py` fails if a run imports or
  reads a repository file outside these globs. To fill in at freeze. Each run also records
  its Python, numpy, scipy and PyYAML versions.

A run with a measured-error file has its own configuration hash per file: the sha256 of the
file's bytes and a content sha256 enter `SimConfig.generation_hash`, so every random stream
changes with the file, and re-formatting the file changes them too. The file does not exist
at freeze; the memo records its sha256 next to the configuration and code hashes of the
decision run (section 6.2). `sim/g0/measured.py`, `sim/g0/config.py`, `sim/g0/episode.py`
and `dpt/prior/errors.py` are inside the code hash; the glue that writes the file is not
(ADR-070 D12).

## 6. Error model

### 6.1 Prior error model (est.; ADR-070 D8; replaced by the measured errors of days 5-8)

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
| Cameras | W D405 848 x 480 at 30 Hz, field of view about 87 x 58 deg; G D435i 1920 x 1080, about 69 x 42 deg (fields of view UNVERIFIED) | README section 5 |

### 6.2 Measured errors (ADR-070 D12; implemented, tested on synthetic files only)

README section 9 asks for "final maps under measured errors" (days 13-14), with the robot
errors "drawn per episode for X and Y jointly from the measured bootstrap and for the FK
residual net of X, Y and measurement noise (M0.5)" and the latency offset per episode and
the jitter per frame. The measured run replaces the robot rows and the G depth row of 6.1
by a file `measured_errors.json`, read by `sim/g0/measured.py` (`load_measured`) and put on
the prior configuration by the runner: `python -m sim.g0.run --errors <path>`, the
robustness variants on top. `--errors` is refused together with `--config zero_noise`,
`--config huge_axial` or `--bench`, and a missing or malformed file stops the run before
any planning. A file whose G depth floor a is not below every planned sigma_z^G level stops
the run before any process starts, because README section 9 places G where sigma_z(D)
equals the cell's sigma_z^G (`unreachable_cells` in `sim/g0/run.py`).

File (schema `dpt.g0.measured`, `schema_version` 1; JSON with SI units; twists
`[rho; theta]`, translation first, right perturbations `T = T_hat Exp(xi)`, README
section 4):

| Key | Content |
|---|---|
| `status` | `"measured"` (rig data) or `"synthetic"` (examples and tests) |
| `xy` | either `bootstrap`, an n x 12 array of replicates of [xi_X; xi_Y] (n >= 50; xi_X in W, xi_Y in B), already mapped so that their covariance is the calibration's final covariance (the first 12 columns of `covariance.bootstrap_samples` in `calib.json`, which holds `CrossCheck.transform_samples` of the bootstrap replicates), or `covariance`, the 12 x 12 covariance with its X-Y cross block; optional `labels` `X.rho_x` ... `Y.theta_z` |
| `fk` | `covariance`, the tier-0 6 x 6 FK covariance (centred Y term, ADR-071 E4), and `frame`: `"E"` for a flange twist, or `"W"` for the wrist-frame residual twist of `dpt.platform.calib.fk_error`, which then needs `T_E_W` (the X the residuals were computed with) and is mapped into E as Ad(X) Sigma_W Ad(X)^T |
| `latency` | `offset_sigma_s` (the standard error of the delta_W estimate) and `jitter_sigma_s` (sigma_delta), both > 0 |
| `g_depth` | either `a_m` and `b_per_m` of sigma_z(D) = a + b D^2, or `points`, two or more measured [D_m, sigma_m] rows with at least two distinct D, fitted by least squares; a >= 0 and b > 0 |
| `source`, `created_utc`, `conventions` | optional; `source` holds free-text ids and the sha256 of the inputs, no names |

Unknown or duplicate keys, NaN or Infinity, wrong shapes, fewer than 50 replicates,
non-positive latency stds and covariances that are not symmetric positive semi-definite
(relative tolerance 1e-9, round-off only) are refused.

Sampling (ADR-070 D12; `sim.g0.episode.draw_robot_errors`):

* X-Y: per episode, one row resampled with replacement from the centred replicates,
  multiplied by sqrt(n / (n - 1)), so that the resampling covariance equals README
  section 5's bootstrap covariance 1/(n - 1) sum (xi - xi_bar)(xi - xi_bar)^T, which is
  also the methods' Sigma_XY; with the covariance form, a Gaussian draw.
* FK: the flange twist per episode, Gaussian from Sigma_EE.
* Latency: the offset Gaussian per episode, the jitter Gaussian per frame.
* G depth: the refitted sigma_z(D); each cell's sigma_z^G level picks its own distance
  D = sqrt((sigma - a) / b), as with the prior (`sim/g0/SPEC.md` W9). The fit is
  extrapolated for levels whose D lies outside the measured distances (planned at about 0.6
  and 1.5 m).
* Variants (ADR-070 D7): robot-side errors x0.75 and x1.25 multiply the robot-side draws
  (covariances by the factor squared); the Student-t variant multiplies each centred draw by
  sqrt((nu - 2) / g), g ~ chi2_nu with nu = 4, so the covariances stay unchanged.
* Methods: B5p's Sigma_c, R and depth row use the same covariances (the bootstrap
  covariance for X-Y), through `dpt.prior.errors.error_model_from_covariances`.
* Terms the file does not hold stay prior (est., section 6.1): s_G = 0, G lateral 2 px,
  ledger radius 1.5 mm, wrist detection and depth noise, kappa_W.

Identity and guard: the file's byte sha256 and a content sha256 enter the configuration
hash (section 5), and the run metadata records the file's status, sha256 and summary. A
measured configuration is realistic noise (its latency stds are positive), so R stays
refused without the tag. Only a file of status `measured` can give a decision; a
`synthetic` file is labelled "not measured on the robot" and gives none (`sim/g0/SPEC.md`
O5, R4).

Building the file (days 13-14) from `calib.json`, the FK tier-0 result, the latency
estimate and the G depth points is glue written during G0, outside the code hash; it uses
`sim.g0.measured.measured_dict` and `write_measured` (runbook
[§11](../gates/G0_runbook.md#days-13-14)). The exact file used for the decision is archived,
because its bytes fix every random stream.

## 7. Baselines (details: `sim/g0/SPEC.md` S1, B3-1 to A1)

All three read the same oracle W detections, ledger and method chain (README section 8,
"Fairness").

* **B3** (README section 9, quoted; maths in ASCII): "B3 commits, at the first frame of the
  episode with at least one valid W detection, to the detection with the lowest image-plane
  error to the projected G estimate of the target (no gate, no depth) and holds it by 2D IoU
  tracking (SORT-style: IoU >= 0.3, coasting <= 5 frames, no re-acquisition)". ADR-070 D1;
  the tracker matches every W detection per frame (`sim/g0/SPEC.md` B3-3).
* **B5** (README section 9, quoted; maths in ASCII): "B5 is per-frame chi^2-gated Hungarian
  with a fixed isotropic covariance, a dustbin and a 3D gate when W depth exists, and its
  sigma is tuned on held-out simulated episodes once per sigma_z^G level, speed and wrist
  sensor, pooled over rho, because a deployed B5 knows its G distance and speed but not the
  local twin spacing (a per-cell choice would be optimistic and bias W* toward NO-GO, so it
  is reported only as a diagnostic)". Details: per frame, every ledger entry,
  S = sigma_iso^2 I, chi-square gate (alpha = 0.003; gamma_2 = 11.62, gamma_3 = 13.93 with
  wrist depth), likelihood-ratio costs, dustbins, Hungarian; 3D gate isotropic at the
  0.15 m standoff. One sigma_iso per (variant, sigma_z^G level, speed, wrist sensor), tuned
  on the held-out counts summed over the variant's rho levels (ADR-070 D3). Grid
  2^(k/2) px, k = 2..16 (15 values, 2-256 px); criterion on the pooled counts: the lowest
  WTR among the values whose MR is within 1 point of the lowest MR, then the lowest MR, then
  the smallest sigma (ADR-070 D4). The rho 1.0-1.5 and 1.0-2.5 variants pool over their own
  rho levels, so a cell they share with the base grid can get another sigma_iso there. The
  per-cell choice is evaluated as the diagnostic `B5_cell` and never enters W*, the
  decision, the robust flag, the override or the W*_prop cap.
* **B5p** (README section 9, quoted; maths in ASCII): "B5p is M5 stage 1 alone, with the
  propagated S_ij and the common correction (§8; for W*_prop), at G0 with first-order M2
  (the UT switch is WP2.8, so W*_prop is first order) and 3 iterations of the common
  correction, carried across frames for the static shared terms (X, Y, flange twist, s_G)
  with the latency entry reset every frame". ADR-070 D5; window, births, gaps and deaths
  off. The common correction weights each matched pair by E_k^-1 and starts from the carried
  prior (ADR-071 E1); scoring with S^ind from the second iteration on is a known limitation
  kept for G0 (ADR-071 E2).
* Shared stage-1 inputs: lambda_clut = 1 / (848 x 480) px^-2, p_vis P_D = 0.9 (est.,
  `sim/g0/SPEC.md` A1).

## 8. Scoring, outputs and sanity tests

* Scoring (README section 8, approach-only mode): every event acts at the terminal frame;
  `g_e` = GT fruit of the detection carrying the committed ID at the act frame, or at its
  last attached frame within 0.5 s, else a miss; WTR + MR + correct = 1; HS@1 as defined
  in README section 8 (N_h counts every event with a GT handoff); Wilson 95 % intervals per
  cell.
* Outputs (README section 9): per cell n, wrong-twin count, miss count, HS@1 with its
  Wilson CI; `WTR_R` per baseline; `W*`; `W*_prop`; each error term's share of tr S (target
  entry, pixel block, at t_0); `W*` by approach-angle band (10 deg bands of the drawn
  angle); every robustness variant and the robust flag; B3 and B5 (and B5p) failure-region
  maps per speed and wrist sensor; miss counts. Added by ADR-070 D3: the pooled B5 tuning
  curves per group and the diagnostic `B5_cell` (B5 at the per-cell sigma_iso), reported on
  its own line and never used for `W*` or the decision (`sim/g0/SPEC.md` O1, O1b).
* Sanity tests (README section 9 as edited for ADR-070 D2, quoted; maths in ASCII): "zero
  noise gives WTR = 0 for B5 and B5p; B3, which has no gate, errs at zero noise only when
  the target is undetected or partly occluded at its lock frame (measured in the simulator
  at zero noise, i.e. outside R, 1,000 episodes each: 5.3 % at rho = 1.0 and 1.5 % at
  rho = 1.5, never with a fully visible target and never by a later track switch), and a
  weak B3 cannot raise W*, the minimum of B3 and B5; huge axial noise with twins separated
  in depth drives WTR toward 50 %." Implemented in `tests/sim/test_sanity.py`.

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
  robot-side errors x0.75 and x1.25; rho ranges 1.0-1.5 and 1.0-2.5; sigma range 15-35 mm;
  approach angle uniform 0-90 deg; Gaussian vs Student-t (4 degrees of freedom) errors;
  RGB-only wrist. W* is also reported by approach-angle band."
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

Readings fixed by ADR-070 D10 (not README text): "the same side of tau" is the side of the
base `W*`, and every variant must be computed (a missing variant means not robust); "the
best of B3/B5" in the override is the smaller of the two real wrong-twin counts; `W*` by
approach-angle band uses 10-deg bands of the drawn angle; the variants and their cell counts
are those of section 4.

Implementation: `sim/g0/decision.py` (`decide`, `is_robust`, `override_fires`), tested on
every branch; the numbers 0.0069, 0.67 and [1.22, 2.97] are reproduced in
`tests/sim/test_decision.py`.

## 10. Decisions and open items

### 10.1 Recorded decisions

ADR-070 (README section 19, status *proposed*; it becomes accepted with this draft, before
the tag) fixes the G0 definitions D1-D12 below. ADR-071 (accepted) fixes the estimator
corrections E1-E4. Code, docstrings and `sim/g0/SPEC.md` cite these item labels. The last
column names the open item of earlier versions of this draft that the decision settles.

| Item | Decision | Where | Former open item |
|---|---|---|---|
| ADR-070 D1 | B3 lock frame (README's former "first W frame"): the first frame of the episode (time order from the start of the approach) with at least one valid W detection; B3 commits there to the detection with the lowest image-plane error to the projected G estimate of the target (no gate, no depth) and holds it with a SORT-style IoU tracker (IoU >= 0.3, coasting <= 5 frames, no re-acquisition) | README section 9; `sim/g0/SPEC.md` B3-1 to B3-3 | B3 lock frame |
| ADR-070 D2 | Zero-noise sanity test reworded (section 8): WTR = 0 for B5 and B5p; B3 errs at zero noise only when the target is undetected or partly occluded at its lock frame; a weak B3 cannot raise W* = min(B3, B5) | README section 9; SPEC SC6; `tests/sim/test_sanity.py` | B3 lock frame |
| ADR-070 D3 | B5 tuning scope: one sigma_iso per (variant, sigma_z^G level, speed, wrist sensor), chosen on the tuning counts summed over the variant's rho levels (2,000 held-out episodes per cell; 10,000 per group on the base grid); the per-cell choice is the diagnostic `B5_cell` (per-cell sigma_iso, WTR, MR and its WTR_R), never in W*, the decision, the robust flag or the override | README section 9; SPEC B5-3, O1b | B5 tuning criterion |
| ADR-070 D4 | B5 criterion: grid 2^(k/2) px, k = 2..16; among the values whose pooled MR is within 1 point of the lowest pooled MR, the lowest pooled WTR, then the lowest MR, then the smallest sigma_iso (guards against a gate that never attaches; `mr_tolerance: 1.0` in `sim/g0/conf/baselines.yaml` would restore the plain rule) | SPEC B5-3 | B5 tuning criterion |
| ADR-070 D5 | B5p at G0: M5 stage 1 alone, first-order M2 (the unscented-transform switch is WP2.8, so W*_prop is first order), 3 iterations of the common correction, carried across frames for the static terms (X, Y, flange twist, s_G) with the latency entry reset to its prior every frame; window, births, gaps and deaths off; W*_prop reported with the cap off | README section 9; SPEC B5p-1, B5p-2, O5 | stage-1 inputs and carried correction |
| ADR-070 D6 | No joint-compatibility variant of B5 in G0: shared-error-aware matching is covered by B5p and W*_prop; the question is removed from README section 19 | README section 19 | joint-compatibility variant |
| ADR-070 D7 | Error variants: "robot-side errors x0.75 and x1.25" scale X, Y, FK, latency offset and jitter and the depth scale only; sigma_z^G has its own grid axis and variant; the Student-t (4 dof) variant applies to every error vector, robot and G, with the covariance unchanged; wrist detection and depth noise stay Gaussian and unscaled | README section 9; SPEC E3 | none (was an owner-review row of SPEC E3) |
| ADR-070 D8 | Prior error model of the days 1-4 maps: section 6.1 (all est.; replaced by the days 5-8 measurements) | SPEC E1, E4, E13 | none |
| ADR-070 D9 | Scene and approach as implemented: target centre x ~ U(0.25, 0.30) m, abs(y) <= 0.05 m, z ~ U(0.08, 0.16) m; theta ~ U(40, 80) deg drawn first and exact; G pitch 20-35 deg, G on the target's axis at the distance where sigma_z(D) equals the cell's sigma_z^G; twin at exactly rho d_bar with the target >= 50 % visible in G; extra fruit in the shell rho d_bar to (rho + 2) d_bar above the table plane; pre-poses from the reachable set of the pinned URDF with the nominal mount, 0.15 m standoff, aimed at the G estimate; 25 mm path clearance; infeasible episodes regenerated and counted; handoff distance in bands 0-0.15, 0.15-0.20, 0.20-0.25, 0.25-0.30 and >= 0.30 m | SPEC W1-W15, E1-E18 | none |
| ADR-070 D10 | Decision readings (section 9): robust needs every variant computed and on the side of tau of the base W*; "the best of B3/B5" is the smaller real wrong-twin count; W* by 10-deg bands of the drawn angle | SPEC O3, O4; `sim/g0/decision.py` | angle bands; readings of section 9 |
| ADR-070 D11 | Freeze mechanics: only an annotated `prereg/g0` tag plus `--confirm-prereg` unlocks R; the code hash covers the simulator's import closure and the data files it reads (section 5), not `dpt/platform/calib`, `capture`, `recorder` or `dpt/cli`; a test keeps the closure and the globs in sync; the run metadata records the numpy, scipy and PyYAML versions; `sim/g0/SPEC.md` is frozen by its own sha256 | SPEC O7, R3; `sim/g0/run.py` | runbook O12 (code-hash scope) |
| ADR-070 D12 | Measured-error input written before the tag, so it is inside the code hash (section 6.2); `calib.json` gains the optional field `covariance.bootstrap_samples` for the glue | `sim/g0/measured.py`; SPEC E19, R4 | measured-error loader |
| ADR-071 E1 | GLS weights of the M5 common correction: each matched pair k by E_k^-1, with E_k = J_mu,k Sigma_k J_mu,k^T + R_k (plus the depth-row terms with wrist depth), not by (S^ind_k)^-1; the update carries the propagated prior (c_bar_t, P_t), (0, Sigma_c) at the first frame | README section 6, M5; `dpt/assoc/per_frame.py` | none |
| ADR-071 E2 | Known limitation kept for G0: from the second iteration on, scoring a matched pair with S^ind overstates its covariance (the right one is E_k - A_k Sigma_c,t A_k^T); a leave-one-out update is a WP5 ablation | README section 6, M5 | none |
| ADR-071 E3 | Bootstrap safeguards: the trace cross-check never scales the bootstrap down; then a Gauss-Newton floor and a small-sample factor (n_u - 1) / (n_u - 8), capped at 4, both on by default (`gn_floor`, `small_sample`) | README section 5; `dpt/platform/calib/bootstrap.py` | none |
| ADR-071 E4 | Centred shared-error term in Sigma_FK: Sigma_FK = Cov(eps) - 1/(n - 1) sum_i (Ad_i - Ad_bar) Sigma_Y (Ad_i - Ad_bar)^T - Sigma_meas, with a shared static-anchor PnP error treated the same way; the code default is `y_term="centred"` (`"mean"`, the former form, stays available for comparison) | README section 5; `dpt/platform/calib/fk_error.py` | none |

The former item "freeze identifiers" is a step of the checklist in section 11.

### 10.2 Open items the owner must settle before tagging

1. **W*_prop cap** (README section 19, charter confirmation): does `W*_prop < 2.0 %` cap the
   outcome at GO-marginal? The code reports the case and applies the cap only if
   `cap_on_w_prop` is set. *Recommendation:* keep it off, because README section 9 says
   "The rule itself is unchanged" and the charter question is still open; if the owner
   turns it on, that choice is frozen here before the tag.
2. **Accept ADR-070 as a whole** (README section 19, status proposed). Accepting it fixes
   D1-D12 (section 10.1) and, with README section 9's sentence quoted in section 1, every
   "est." and "choice" row of `sim/g0/SPEC.md`, including the stage-1 inputs (A1). The
   implementation also reads ADR-070 in four places the ADR text does not spell out; the
   owner accepts or changes them with it:
   - D12, resampling scale: the centred replicates are multiplied by sqrt(n / (n - 1)), so
     the generating and the methods' Sigma_XY are the same 1/(n - 1) bootstrap covariance
     (plain resampling would give (n - 1)/n of it: 2 % low at n = 50, 0.5 % at n = 200).
   - D12, G depth: b > 0 is required, because b = 0 cannot place G at a cell's sigma.
   - D12, decision: a run with a file of status `measured` is not labelled provisional
     (`errors_measured_by_day8` true), with a note that the runner cannot check that the
     errors were measured by day 8; the memo sets that input in `DecisionInputs`. A
     `synthetic` file gives no decision.
   - D11: the glob `dpt/assoc/*.py` also covers `dpt/assoc/bench.py`, a stand-alone
     benchmark no run imports, so editing it changes the hash; the alternative is to list
     `dpt/assoc/__init__.py`, `per_frame.py` and `solvers.py` instead.
   On acceptance, the ADR-070 status in README section 19 (English and Chinese) changes to
   accepted in the freeze commit.
3. **Real-data details** (runbook [O11](../gates/G0_runbook.md#owner); README section 9
   leaves them open). Each item has a *proposed default* (this draft's proposal, not README
   text); the owner accepts or replaces each before the tag:
   - a. **G fruit-centroid depth sigma (days 5-7).** *Proposed default:* the runbook §6.7
     procedure: artificial fruit on a printed jig at known positions relative to the
     anchor board, G at 0.6 and 1.5 m; per position the G mask centroid and the robust depth
     over many frames; the sigma at each distance is the along-ray RMSE of the fruit-centre
     estimate against the board-derived reference over the positions (README section 9
     treats a published centroid RMSE as the along-axis sigma); the frame-to-frame sigma is
     reported separately. The two values become `g_depth.points` of the measured file and
     decide the R distance of G and the 2.0 m fallback.
   - b. **The 2 approach speeds.** *Proposed default:* 0.05 and 0.10 m/s. Both meet README
     section 17's <= 0.1 m/s within 0.1 m of the plant along the whole approach; 0.20 m/s
     stays a simulator level.
   - c. **Layout plan.** *Proposed default:* 4 layouts, each with 4 targets in R and 1
     control. The 16 R targets cover the five rho levels of the grid (4 at rho = 1.0, 3 at
     each of 1.25, 1.5, 1.75 and 2.0); 8 of them sit next to a planted harmful twin, at
     least one per rho level; the 4 controls have rho >= 3. Each speed gets 8 R approaches
     (4 with a harmful neighbour) and 2 controls. Order: grouped by G placement, because Y
     changes when G moves (the 16 R approaches at the R distance, then the 4 controls at
     0.6 m); within a placement, a random permutation drawn once with a fixed seed and
     written into the layout plan before day 10.
   - d. **Live G-only target estimate and stop distance.** *Proposed default:* the operator
     clicks the target in the G colour frame (the click time is t_sel); the G-only centre is
     the estimator of item a (mask centroid and robust depth, back-projected), never GT; the
     approach stops at the simulator's 0.15 m standoff from that estimate (SPEC E8).
   - e. **Replay settings (day 12).** *Proposed defaults:* B5 sigma_iso is the pooled value
     of the decision run for the approach's group (the sigma_z^G level nearest the measured
     sigma at the R distance, the approach speed, RGB-D; ADR-070 D3); B3 locks at the first
     clicked frame with at least one W detection (ADR-070 D1 on the clicked window, which
     starts 0.5 s before t_0); B5p runs as in the simulator (3 iterations, static terms
     carried from the first clicked frame, latency entry reset every frame) with Sigma_c
     from the measured file; the NIS sample is one 2-dof value per approach at t_0: the
     clicked W centre of the target minus the M2 projection of its G-only estimate, against
     S from `dpt.prior.project_entries` with the measured covariances. The replay, NIS and
     inflation code is written before day 12 under these definitions, outside the simulator
     code hash, and its commit is cited in the memo.
   - f. **Map version when the inflation rule fires.** *Proposed default:* the inflated
     version decides, because the day-12 output is a "calibrated simulator"; the version
     without inflation is reported next to it (README: both versions). The inflation is run
     from a second `measured_errors.json` in which sigma_z(D) and then the robot terms are
     rescaled by the two factors, so the simulator code and its hash stay unchanged; both
     files' sha256 are recorded.
   - g. **Trigger (B) at G0, which has no contact.** *Proposed default:* not evaluated at
     G0: `HardwareChecks.contact_error_median_m` stays unset, the memo reports (B) as not
     evaluated, the hardware branch at G0 rests on (A), and (B) is evaluated in WP1 with
     oracle identities.
   - h. **Exclusion reasons for real approaches.** *Proposed default:* exactly the three of
     README section 8, each decided from hardware logs before any replay: GT failure (V1
     decode rate below 99 % for the layout, or no GT board pose at t_0); hardware fault (a
     failed README section 5 integrity check, an arm protection flag, or a mount or cable
     shift shown by the witness marks); an unrelated safety stop (an e-stop or watchdog stop
     not caused by the approach itself). An excluded approach is repeated once with the same
     layout, target and speed; every attempt is logged.

## 11. Owner checklist before `prereg/g0`

- [ ] Read `sim/g0/SPEC.md` (World, Episode, Baselines, scoring and outputs) and accept or
      change every "est.", "choice" and "decided (ADR-070)" row.
- [ ] Settle items 10.2.1-10.2.3; record each answer here.
- [ ] Commit the code, run the tests (`.venv/bin/python -m pytest tests`), then fill in
      section 5 from the committed tree: the sha256 of `sim/g0/SPEC.md`, the configuration
      hash and the code hash.
- [ ] Commit `DEVIATIONS.md` (created on 2026-12-15 as a template with no entries; columns
      #, date, rule, change, reason, impact, link).
- [ ] Change the status line of this file from draft to frozen, and the status of ADR-070 in
      README section 19 (English and Chinese) from proposed to accepted, in the same commit.
- [ ] Create the annotated tag (signed if a key is set up) on that commit and push it.
      Only then may the grid in R run: `python -m sim.g0.run --variant all --png
      --confirm-prereg` (the runner refuses R without the tag), and on days 13-14 with
      `--errors <path>/measured_errors.json`.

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
change affects a reported number (README section 8). A measured-error file built by a
procedure other than section 6.2 and the item 10.2.3 defaults as accepted is a deviation too.
