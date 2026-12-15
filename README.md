# Don't Pick the Twin

English | [中文](README_zh.md)

Keep a fixed camera's per-object identity ledger consistent with a moving wrist camera, using the arm's forward kinematics as a probabilistic prior and cell-tracking-style global data association, so the robot acts on the intended instance among look-alikes and knows when it is unsure.

**Status:** design phase. The only things that exist are pre-hardware G0 code, tested on synthetic or fake data only (§12). No data, hardware build or results exist yet; everything else below is planned. Independent project proposal, not affiliated with or endorsed by any institution. Indicative plan for a start in January 2027; every date shifts with the actual start.

| Item | Summary |
|---|---|
| Problem | A robot sees a plant with a fixed camera and approaches it with a wrist camera. Neighbouring fruit look alike, so the identity of the fruit it selected can be lost between the two views, and the robot may pick the wrong twin without noticing. |
| Key idea | The fixed camera G keeps a per-fruit identity ledger. The arm's forward kinematics (FK) projects that ledger into the moving wrist camera W as a probabilistic prior. Cell-tracking-style global data association resolves what remains, and its own uncertainty decides whether to act, look again or abstain. |
| Platform | Low-cost SO-101 arm through LeRobot; RealSense D405 wrist camera; D435i or Orbbec Gemini 336 fixed camera; tabletop strawberry and cherry-tomato mock-ups (planned). |
| Deliverables | HandoffBench (dataset with FK-independent ground truth), handoff metrics as a TrackEval extension, a failure-region map, association and verify-before-act code (all planned). |
| First milestone (G0) | A two-week go/no-go pilot ([§9](#9-first-two-weeks-the-g0-gono-go-pilot)). Using the SO-101's measured errors, it asks whether careful geometry alone (back-projection, baseline B3, or kinematic projection with Hungarian matching, baseline B5) still picks the wrong twin in at least 2.5 % of handoffs when twins sit within about one diameter of each other and the fixed camera's depth error is 20-30 mm. If not, the learned matcher (M4b) is dropped. |

Contents: [TL;DR](#tldr) · [1 Why](#1-why-this-project) · [2 RQs](#2-research-questions-and-hypotheses) · [3 Contributions](#3-contributions-and-non-claims) · [4 System](#4-system-overview) · [5 Hardware](#5-hardware-calibration-and-synchronization-m0) · [6 Method](#6-method-m1-m8) · [7 HandoffBench](#7-handoffbench-dataset-and-ground-truth) · [8 Evaluation](#8-evaluation-metrics-baselines-experiments-and-statistics) · [9 G0 pilot](#9-first-two-weeks-the-g0-gono-go-pilot) · [10 Roadmap](#10-roadmap-gates-and-publication-plan) · [11 Work](#11-work-breakdown) · [12 Repo](#12-repository-layout-and-engineering-conventions) · [13 Budget](#13-budget-and-bill-of-materials) · [14 Risks](#14-risks-and-mitigations) · [15 Pivots](#15-alternatives-and-pivots) · [16 Related work](#16-related-work-and-positioning) · [17 Ethics](#17-ethics-safety-data-and-licensing) · [18 Process](#18-how-this-project-is-run) · [19 Decisions](#19-decision-log-and-open-questions) · [20 Background](#20-background-research) · [References](#references). Two-minute path: the table above, TL;DR, §9, §10.

## TL;DR

- **Question.** When a fixed camera hands a selected object to a moving wrist camera, and its neighbours look the same, how often does the robot act on the wrong one, and can it know when it is about to?
- **Approach.** A per-fruit ledger in the fixed camera (M1), an FK projection prior with propagated covariance (M2), wrist tracklets (M3), learned uncertainty (M4), a two-stage "fuse-then-link" association (M5), and a calibrated act / look-again / abstain rule with count-conserving ledger write-back (M6).
- **In plain terms.** Getting the fixed and the wrist camera to agree that they see the same fruit, although viewpoint, position and apparent size differ, is DPT's core step: M2 predicts where every ledger fruit should appear in the wrist view, and M5 associates all fruit, not only the target. Look-alike twins are the hardest case of that association; "don't pick the twin" names the decision built on it (M6) and its measure (WTR). This relies on the FK link between the two cameras, and the plan keeps one fixed and one wrist camera (§3). A camera without such a link, such as a person's smart glasses, must rely on registration or appearance instead: a different problem, outside this project's scope (§16).
- **Honesty gate.** Geometry alone may already be good enough. G0 measures this in week 2 with a pre-registered rule. If it is, learned embeddings (M4b) are dropped and the project continues as benchmark + failure-region map + ledger bookkeeping + verify-before-act + wrist-to-global labels (W2G).
- **Outputs (planned).** HandoffBench, handoff metrics (HS@k, RAL, WTR_harm / WTR_benign, LS, HC, RC), a failure-region map, open code under Apache-2.0 and data under CC BY 4.0.
- **Not claimed.** A robot with both camera types ([PATHoBot](https://arxiv.org/abs/2010.16272) has both), cross-camera fruit association as such ([Robofruit](https://arxiv.org/abs/2301.03947) does it for one target), arm masking, Mahalanobis gating, or hand-eye calibration.

## 1. Why this project

### The problem

A harvesting robot with a fixed (global) camera G and a wrist camera W must keep one question answered from target selection to the cut: *which physical fruit is the one we chose?* G sees the whole plant and can keep a per-fruit ledger (position, ripeness, do-not-pick flags), but its depth is coarse at range, it misses fruit hidden in the canopy, and the arm blocks its view during the approach. W sees sharply at close range, but only a few fruit at a time; those fruit look alike, and the camera moves fast. The arm's FK links the two views: the wrist pose $`{}^{G}T_{W}(t) = Y\,{}^{B}T_{E}\big(q(t-\delta_W)\big)\,X`$ is known up to calibration, encoder and latency error. DPT (planned) turns this link into a probabilistic prior, resolves the remaining ambiguity with global data association, and turns the association's own uncertainty into a decision: act, look again, or abstain.

### Evidence

Only numbers checked against the cited papers are used.

| Finding | Number | Source |
|---|---|---|
| A base camera alone cannot reach small fruit in clutter; a small camera between the fingers can | 0 % (n = 15, 6.8 cm error) vs 87.5 % lab / 85.0 % field | [Detect2Grasp](https://arxiv.org/abs/2501.19395) |
| Fusing a fixed and a wrist camera improves picking-point localisation | 24.02 → 4.40 mm; success 77.7 → 88.8 % (single camera vs learned fusion of both) | [Beldek 2025](https://arxiv.org/abs/2502.12406) |
| A global camera misses most fruit in a clustered canopy | 40.3 % of blueberry clusters in the global camera's view | [CLASP](https://arxiv.org/abs/2609.18051) |
| RGB-D fruit-centre error grows with range | 3.13 mm at 30 cm vs 24.72 mm at 150 cm (Liu 2025, as cited by CLASP) | [CLASP](https://arxiv.org/abs/2609.18051) |
| A strong fixed-camera-only system names end-effector servoing as future work | 80.0 % per-attempt success over 1,738 arm cycles with one frame-fixed ToF camera; argues that eye-in-hand brings blur and depth degradation | [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) |
| Wrong-target approaches occur but are not measured | servoing picks the berry closest to the image centre; under heavily noised depth the arm "would approach a nearby fruit rather than the intended target" | [Detect2Grasp](https://arxiv.org/abs/2501.19395) |
| Latency is not the main error source once calibrated | about 2.7 ms latency error; 2.7 ms × 0.3 m/s < 1 mm | [SyncHeC](https://arxiv.org/abs/2611.02999) |

What this shows: a close second camera helps reaching and localisation. What it does not show: that identity handoff is the bottleneck. The wrong-target evidence is qualitative, so DPT measures it first (G0, §9).

### The gap: identity, not a second camera

| How current systems carry the target from G to W | Example | Limitation among look-alikes |
|---|---|---|
| Re-detect in W and servo to the most central detection | [Detect2Grasp](https://arxiv.org/abs/2501.19395) | identity is implicit; a twin near the image centre can capture the servo |
| Keep a stale estimate | [HarvestPoint-ACT](https://arxiv.org/abs/2608.18446) keeps the last wrist-derived point, marked stale; [Seol 2026](https://arxiv.org/abs/2611.07293) keeps the global coordinates | no re-association; range-dependent global error is carried to contact |
| Back-project one target between co-mounted cameras | [Robofruit](https://arxiv.org/abs/2301.03947) | constant extrinsics on one head; one target; no births, deaths or multi-pick ledger |
| Track within a scan, re-initialise per scan | [CLASP](https://arxiv.org/abs/2609.18051) | no identity that persists across scans or picks |

To our knowledge (dated search log in §16), no evaluated method, dataset or metric covers identity handoff of many look-alike instances between a static camera and a kinematically posed moving camera, including fruit only the wrist sees, fruit removed by picks, and gaps while the arm blocks the fixed view. Adjacent late-2026 work handles cross-view identity inside a policy, judged by task success: [ConsisX](https://arxiv.org/abs/2611.30308) links entities between the environment and wrist views in an estimated 3D frame, through an association module trained only by the action loss, and [Sight](https://arxiv.org/abs/2611.39515) supervises target regions in the head and wrist views. [Ren et al. 2026](https://arxiv.org/abs/2611.00978) binds one target from a fixed to a wrist camera with a gated association test. We do not claim that no robot carries both camera types ([PATHoBot](https://arxiv.org/abs/2010.16272) does), nor that cross-camera fruit association does not exist (Robofruit does it for one target).

### Why wrong twins matter, and when they do not

| Situation after a swap | Harmful? | Mechanism | Measured by (planned) |
|---|---|---|---|
| A ripe, unflagged twin is picked and the ledger is updated consistently | usually benign | the other fruit was also pickable | WTR_benign |
| The swap goes unnoticed | harmful to the ledger | target still on the plant but marked picked; twin in the bin but marked present; repeat attempts, missed fruit | LS, LS_post, count error CE |
| The twin differs in a property the close-up cannot recompute (unripe side seen only from G, do-not-pick tag) | harmful | planted harmful twins | WTR_harm |
| The approach was planned for the selected fruit | potentially harmful | approach pose and collision checks computed for another position | collateral damage, part of WTR_harm |
| Monitoring or phenotyping, where identity is the task | harmful by definition | a close-up written into the wrong record ([Matos et al. 2026](https://arxiv.org/abs/2602.04722)) | CVIDF1 on per-fruit records |

Two caveats shape the plan. **A wrong ripe twin is often harmless**, so harmful and benign swaps are always reported separately and the harmful fraction is measured, never assumed. **Geometry alone may suffice**: careful back-projection (B3) or kinematic projection with Hungarian matching (B5) may already be good enough. G0 tests this in week 2.

**Why both cameras.** Wrist-only systems (scan then approach, or a wrist policy) are precise at close range and suffer no arm occlusion, but keep no state for fruit outside the frustum, rebuild the ledger by re-scanning after every pick, and keep only a stale estimate when the target is lost (B4, B7, B10). Fixed-only systems have a stable whole-plant view without wrist blur, but their depth error grows with range, they miss hidden fruit, and the arm blocks the view exactly during the approach ([Zhu et al. 2026](https://arxiv.org/abs/2606.14089) triggers perception only after the arm clears the view). Fixed + wrist (DPT) keeps a whole-plant ledger across picks and arm-occlusion gaps while the wrist resolves twins and finds hidden fruit, but it must solve the handoff and show that W works at approach speed (the measured envelope, RQ5).

## 2. Research questions and hypotheses

All hypotheses are pre-registered predictions for planned experiments; no results exist. Effect sizes are minimum effects of interest, not expected results. §8 owns the exact thresholds, sample sizes and tests. Every rate is reported with its confidence interval (CI), and harmful and benign swaps are always reported separately.

| RQ | Question | Primary measurement | Decision it drives |
|---|---|---|---|
| RQ1 | Where does geometry-only handoff pick the wrong twin? | WTR (harm / benign) and HS@1 as a function of six factors | G0 GO / NO-GO for M4b; SO-101 vs Lite 6 |
| RQ2 | Inside that region, does sliding-window global association beat per-frame matching? | WTR, RAL, LS, CVIDF1 | G2 |
| RQ3 | Do learned per-fruit uncertainty (M4a) and cross-view embeddings (M4b) help? | NEES / NIS, WTR | M4a on by default; M4b only after GO |
| RQ4 | Can wrist close-ups teach the global detector about partially visible fruit (W2G)? | detector recall vs human-label budget, by visibility bin | W2G as a chapter, or as the lead paper (A1) |
| RQ5 | Where is the wrist camera reliable, and does better handoff give more correct picks? | envelope tables; correct-pick rate, cycle time, HC, LS | G3; approach-speed limit; wrist camera choice |
| RQ6 | Does a calibrated $`p_{\mathrm{wrong}}`$ with look-again / abstain cut harmful swaps at a bounded time cost? | RC, WTR_harm, seconds per pick | verify-before-act as the G3 default; C7 |

**G0 rule** (§9). GO for the learned-association branch iff the best geometric baseline is still wrong often enough in the realistic region $`\mathcal{R}`$ ($`\rho \in [1, 2]`$, $`\sigma^{G}_{z}`$ 20-30 mm) under the measured SO-101 error: $`W^{*} = \min_{B \in \{\mathrm{B3},\,\mathrm{B5}\}} \mathrm{WTR}_{\mathcal{R}}(B) \ge \tau = 2.5\,\%`$. Otherwise NO-GO for the embeddings, and the project becomes benchmark + failure-region map + ILP births, deaths and write-back + verify-before-act + W2G. **RQ6** tests the M6 rule (§6). In its charter form: act iff $`p_{\mathrm{wrong}}(i^{\star})\,C_{\mathrm{harm}}(i^{\star}) \le c_{\mathrm{look}}`$, with $`C_{\mathrm{harm}}`$ in seconds-equivalent so that both sides share units; otherwise look again (at most $`K_{\mathrm{look}}`$ times) or abstain. The deployed form (ADR-066) looks only when a look is expected to pay off and weighs acting against an abstention cost $`C_{\mathrm{abs}}`$; the charter form is its special case and an ablation.

| ID | Hypothesis (falsifiable) | Predicted direction and minimum effect of interest | Test |
|---|---|---|---|
| H1.1 | P(wrong twin) for B3 and B5 rises as spacing $`\rho`$ shrinks and global depth noise $`\sigma^{G}_{z}`$ grows, with a synergistic interaction: $`\beta_{12} < 0`$ in the RQ1 logit model (the $`\sigma^{G}_{z}`$ effect is larger at smaller $`\rho`$) | WTR ≤ 1 % for $`\rho \ge 2`$ at $`\sigma^{G}_{z} \le 5`$ mm; WTR ≥ τ inside $`\mathcal{R}`$; refuted for the realistic case by a NO-GO | RQ1 map (mixed-effects model) |
| H1.2 | In $`\mathcal{R}`$ the global-depth term $`J_{\mu}\Sigma_i J_{\mu}^{\top}`$ dominates $`S_i`$; FK and hand-eye come second; residual latency is negligible after calibration | global-depth term > 50 % of $`\operatorname{tr} S_i`$; residual latency < 1 mm. Uncompensated, an 87 ms latency (SyncHeC's reference) would shift the projection by about 26 mm at 0.3 m/s. The Lite 6 path follows the §5 trigger on $`\eta_{FK}`$, which excludes the ledger term, not this share | error-term shares |
| H1.3 | Losing wrist depth (RGB-only with FK triangulation) or leaf re-occlusion during the approach enlarges the failure region | the WTR = τ contour moves toward larger $`\rho`$ (direction only) | RQ1 map |
| H2.1 | M5 lowers WTR in $`\mathcal{F}`$ relative to B3 and, with identical costs, relative to per-frame matching (B5p, §8) | ≥ 30 % relative reduction vs B5p (minimum effect; power 0.41 at 2.5 %, §8); `lab_v1` is powered for a halving | P1, P2 |
| H2.2 | After leaf or arm occlusion, gap hypotheses shorten re-acquisition | lower P90 RAL and RAL failure rate (> 2 s); the median may not change | P3 |
| H2.3 | Births and deaths are needed for ledger integrity, even where H2.1 fails | removing births raises WTR where G misses fruit; removing deaths or portals raises LS and CE | ablation |
| H3.1 | M4a gives better-calibrated innovations than a range-only covariance | mean NIS inside its cluster-robust band (§6, M2) in ≥ 80 % of visibility bins (as P4) and in no bin outside a Bonferroni band at 0.05 / $`n_{\mathrm{bins}}`$ | NEES / NIS bins |
| H3.2 | M4a covariance in M2 / M5 is non-inferior on WTR and improves $`p_{\mathrm{wrong}}`$ calibration; lower WTR is reported as secondary | non-inferiority margin 0.5 points | P4 |
| H3.3 | Only after GO: M4b lowers WTR inside $`\mathcal{F}`$ beyond H3.2, with no change outside | gain inside, none outside | M4b-A3 or kill rule |
| H4.1 | At equal human-label budget, W2G pseudo-labels beat SAM 3 zero-shot and human labels only on partially visible fruit | ≥ 5-point recall gain at G visibility 25-75 % | RQ4 criterion |
| H4.2 | Weighting pseudo-labels by the propagated M2 uncertainty beats unweighted pseudo-labels | gain grows with $`\sigma^{G}_{z}`$ | exploratory |
| H4.3 | Instances flagged by cross-view inconsistency are enriched for global-detector errors | queue precision ≥ 2× the base error rate | exploratory |
| H5.1 | A measurable speed × range × exposure region keeps wrist recall and depth error within tolerance; global shutter extends it | speed threshold per range (recall ≥ 0.9); global shutter moves it up | envelope study |
| H5.2 | On identical layouts, M1-M6 (verify off) gets a higher closed-loop correct-pick rate and lower WTR_harm than the best of B3 / B5, and than B1 | ≥ +5 points correct-pick rate (power 0.48 at 200 events per arm; the closed loop is sized for +7 points, §8); cycle time within +10 % | P5 |
| H5.3 | Over consecutive picks, write-back with count conservation lowers LS and later wrong targets, and raises HC, vs B4's re-rank | direction only | secondary |
| H6.1 | $`p_{\mathrm{wrong}}`$ from M5 (+ M4a) is calibrated on held-out layouts, better than B5's per-frame posterior | M6-A2 criteria (calibration slope, Brier skill against the base rate, calibration-in-the-large; ECE alone is not enough at 1-5 % base rates); lower paired log loss than B5, layout-cluster bootstrap CI below 0 | reliability diagram; M6-A2 |
| H6.2 | The decision rule dominates always-act, one fixed extra look, an uncalibrated-margin threshold, a threshold on the B5 posterior and the B4 rule on the RC curve (oracle $`p_{\mathrm{wrong}}`$ as the upper bound) | at the operating point chosen on val with $`\bar T \le \bar T_0`$ + 1 s per pick, WTR_harm ≤ 50 % of always-act | P6 |
| H6.3 | The benefit survives a G0 NO-GO (residual ambiguous tail, planted harmful twins) | WTR_harm below always-act, or an upper bound with its CI if too rare | secondary |

If H2.1 fails but H2.3 holds, C4 is reported as ledger bookkeeping without a twin-disambiguation claim. M4b enters PUB2 only after a G0 GO or GO-marginal, if H3.3 holds and it survives the kill rule (§9).

## 3. Contributions and non-claims

All contributions are planned; none exists yet. "To our knowledge" is the strongest novelty wording used, and only for C1-C3.

| ID | Planned contribution | RQs | Modules | Depends on G0? |
|---|---|---|---|---|
| C1 | **HandoffBench**: synchronized fixed RGB-D and wrist RGB-D / RGB streams, joint states, calibration, measured latency, FK-independent identity ground truth, and handoff / occlusion / birth / pick / drop events; lab mock-ups, synthetic pairs, an optional field subset | all | M0, M1 | no |
| C2 | **Handoff metrics**: HS@1 / HS@k, RAL, WTR split into WTR_harm and WTR_benign, LS, HC, RC, released as a TrackEval extension alongside CVIDF1 / HOTA / AssA | all | evaluation code | no |
| C3 | **Failure-region map**: to our knowledge the first measured map of when geometry-only fixed-to-wrist handoff suffices and when it fails, under measured low-cost-arm error | RQ1 | M0, M2 | no; it is the G0 input |
| C4 | **Kinematically-linked global association**: propagated projection covariance checked by NEES / NIS, learned per-fruit uncertainty, fuse-then-link LP / ILP with births, deaths, gaps and exclusivity, count-conserving write-back | RQ2, RQ3 | M2, M4a, M5, M6 | partly: bookkeeping no; twin-disambiguation gain is tested at G2; M4b only after GO |
| C5 | **W2G label engine**: wrist close-ups teach the global detector the extent, size and ripeness of partially visible fruit; fully hidden fruit only feed an occupancy prior | RQ4 | M7 | no; under NO-GO it may become an earlier stand-alone paper (A1, §15) |
| C6 | **Measured wrist envelope and closed-loop evaluation** on a low-cost rig | RQ5 | M0, M6 | no |
| C7 | **Calibrated verify-before-act**: the association posterior becomes the decision variable, evaluated as a risk-coverage curve of harmful swaps vs seconds per pick | RQ6 | M5, M6 | no; its value depends on the remaining ambiguity |

Under GO the lead contributions are C1-C4 (with M4b), C6 and C7, with C5 as a chapter. Under NO-GO they are C1-C3, C4 without M4b, C5, C6 and C7.

### Non-claims

Used as components or baselines and cited, but not claimed:

| Not claimed | Where DPT uses it | Prior work |
|---|---|---|
| Rendering the arm mask from the URDF; arm-occlusion gating | M1 | [Know Thyself](https://arxiv.org/abs/2107.09047) (robot-aware perception) |
| Mahalanobis gating against a χ² quantile; first-order covariance propagation | M2, M5 | textbook target tracking |
| Optimal-transport matching with a dustbin | B5 variant, M5 stage 1 | [SuperGlue](https://arxiv.org/abs/1911.11763) |
| Hand-eye and latency calibration | M0 tools and comparisons | [EasyHeC](https://arxiv.org/abs/2305.01191), [AnchorHEC](https://arxiv.org/abs/2611.02884), [SyncHeC](https://arxiv.org/abs/2611.02999), [MEMS-HEC](https://arxiv.org/abs/2612.06050) |
| Persistent object memory with Gaussian positions and track states; counting objects into an opaque container | M1 ledger; gripper and bin portals | [GraphGit](https://arxiv.org/abs/2612.13192) (fixed + wrist cameras) |
| Fusing or switching a fixed and a wrist camera for one target | context; B8, B9 | [Flandin et al. 2000](https://ieeexplore.ieee.org/document/846442), [Lippiello et al. 2007](https://doi.org/10.1109/TRO.2006.886832), [Cuevas-Velasquez 2018](https://arxiv.org/abs/1803.02285), [Beldek 2025](https://arxiv.org/abs/2502.12406), [Zarei 2025](https://arxiv.org/abs/2510.05536) |
| Projecting a selected target between views through calibration or FK | B2a, B3 | [Robofruit](https://arxiv.org/abs/2301.03947), [Seol 2026](https://arxiv.org/abs/2611.07293), [Ren et al. 2026](https://arxiv.org/abs/2611.00978) (fixed to wrist camera, gated association test) |
| Constellation descriptors; cross-view pseudo-labels; foundation segmenters | M4b, M7, M3 | [Matos et al. 2026](https://arxiv.org/abs/2602.04722), [MCSSL](https://arxiv.org/abs/2102.03442), [Zeng et al. 2017](https://arxiv.org/abs/1609.09475), [SAM 2](https://arxiv.org/abs/2408.00714) |

What remains claimable is narrow: kinematically-linked, uncertainty-calibrated association of many look-alike instances between a static and a moving camera, with births, deaths and write-back (C4); the benchmark, metrics and map that measure identity handoff directly (C1-C3); and the rule that turns association uncertainty into look-again or abstain (C7).

### Scope

| In scope (planned) | Out of scope (and why) |
|---|---|
| One arm, one fixed camera, one wrist camera; identity of a selected fruit kept through occlusion, births, deaths and picks | several arms sharing one ledger (coordination and safety work, weak evidence of need) |
| Primary testbed: tabletop strawberry and cherry-tomato-truss mock-ups, year-round; clip-on or magnetic artificial fruit for repeatable picks, plus potted strawberries | new grippers, detachment mechanics (peduncle cutting, force control, bruising): orthogonal to identity |
| Closed loop: reaching the right fruit and grasp-and-pull picks of artificial fruit on the SO-101 (potted strawberries end at a verified grasp), with cycle time; no blades in the lab phase | field autonomy (mobile base, navigation); commercial throughput or cost claims |
| Optional field subset: a short in-season capture at a local pick-your-own farm (roughly late May to early July), data only, no robot, with written permission | outdoor apples or cluster crops as the main line (seasonal, partner-dependent; see A2, A3 in §15) |
| One plate table for generality, only after a G0 GO or GO-marginal and after PUB1 is submitted (§15); M8 online calibration as a stretch | end-to-end visuomotor or VLA policies as the main method (kept as an optional baseline); clinical data |

Working assumptions, to be checked: fruit are quasi-static during an approach except for pick-induced displacement (handled by write-back); the rig is calibrated at the start of each session; lab mock-ups cover the spacing and depth-noise range of real plants (the field subset checks this).

## 4. System overview

Planned design. Only the pre-hardware G0 code exists (§12), tested on synthetic or fake data only: SE(3) and camera helpers, the M2 projection prior, M5 stage 1, SO-101 kinematics, the joint BA, the capture layer, the sidecar recorder and the G0 simulator. Nothing has run on hardware.

```mermaid
flowchart LR
  G["G fixed RGB-D camera, 30 Hz"] --> M1["M1 ledger: per-fruit 3D Gaussians and states"]
  J["Joint states q, 100 Hz or more"] --> TB["Time base: q spline and latency"]
  W["W wrist camera, 30 Hz"] --> M3["M3 wrist tracklets"]
  TB --> M2["M2 FK projection prior with covariance"]
  M1 --> M2
  M4["M4a learned uncertainty, M4b embeddings after GO"] -.-> M1
  M2 --> S1["M5 stage 1: per-frame fusion"]
  M3 --> S1
  S1 --> S2["M5 stage 2: global association over a 1-2 s window"]
  S2 --> M6["M6 target filter, verify and servo"]
  M6 -->|"look again"| W
  M6 -->|"act"| PICK["Pick: grasp and pull"]
  PICK --> WB["M6 write-back with count conservation"]
  WB --> M1
  M7["M7 W2G labels"] -.-> M1
```

### Runtime and data flow

A single-host Python runtime with one process per device and a single-threaded, deterministic estimator `core`, so that the same code runs live and on recorded data (ADR-025).

| Process | Role | Rate and budget (targets) |
|---|---|---|
| `arm_io` | owns the servo bus | joint reads ≥ 100 Hz with request and response times; goal writes 50 Hz |
| `cam_global` | G camera SDK into a shared-memory ring | 30 Hz |
| `cam_wrist` | W camera SDK into a shared-memory ring | 30 Hz (60 / 90 Hz only in the envelope study) |
| `perc_G` | G detection and masks on the GPU; URDF arm-mask ray casting (multi-threaded Open3D, ≤ 5 ms) and mask-to-Gaussian; sends Gaussians and the arm mask to `core` | 5 Hz asynchronous (up to 15 Hz only if the concurrent GPU smoke test passes) |
| `perc_W` | W detection, masks and SAM 2.1 memory on the GPU | ≥ 15 Hz |
| `core` | one CPU thread, event-driven: time base, M1 ledger update, M2, M3 tracklet logic, M5 stage 1, M6 | ≤ 5 ms per update |
| M5 stage-2 solver | its own process | re-solve at 5-10 Hz and on events; 50 ms budget; status OPTIMAL, FEASIBLE or FALLBACK |
| `controller` | joint goals (placo IK, speed schedule, limits) | 50 Hz |
| `recorder` | lossless sidecars; builds the LeRobot copy after each episode | per episode |
| `watchdog` | expects heartbeats and holds the arm after a miss | 10 Hz heartbeats; hold after a 200 ms miss |

Latency targets: exposure to joint command median ≤ 75 ms, P90 ≤ 100 ms. GPU budget per 66 ms wrist cycle about 49 ms without M4b and 57 ms with it (est.: W detector 10, SAM 2.1 25, M2 3, M3 geometry 3, G detector at 5 Hz amortised 7, M4a < 1). This holds only with `perc_G` at 5 Hz and SAM 2.1 refinement of G masks offline (annotation and GT only); a concurrent GPU smoke test (M1-A7 and M3-A6 run together) checks it in WP1. Fruit are static in B, so latency delays the reaction to new evidence but does not make the target estimate lag; the binding requirement is aligning frames with joint samples (§5).

### Notation and frames

This table is canonical; every section uses it.

- Frames are right-handed; code and files use SI units (m, rad, s; timestamps int64 ns); mm appear only in reports. Optical frames follow OpenCV (x right, y down, z forward); detections are undistorted, so projections are pinhole with intrinsics $`K`$.
- $`{}^{a}T_{b} \in SE(3)`$ maps points from frame $`b`$ into frame $`a`$; code `T_a_b` (4x4 float64), so chains read `T_G_W = T_G_B @ T_B_E @ T_E_W`. `R_a_b` is always a rotation; the detection-noise covariance is `R_det`.
- Pose uncertainty uses right perturbations $`T = \hat T\,\mathrm{Exp}(\boldsymbol\xi)`$, $`\boldsymbol\xi = [\boldsymbol\rho;\,\boldsymbol\theta]`$, translation first ([Solà et al.](https://arxiv.org/abs/1812.01537)); twists and Jacobians are ordered $`[\mathbf v;\,\boldsymbol\omega]`$. Bold $`\boldsymbol\rho`$ is a translation; plain $`\rho`$ is twin spacing.
- Every record carries `t_ns` (host `CLOCK_REALTIME`) and `t_mono_ns`; frames are stamped at mid-exposure. Each camera has its own latency, $`\delta_W`$ and $`\delta_G`$; a bare $`\delta`$ means $`\delta_W`$.

| Group | Symbols (code) | Meaning |
|---|---|---|
| Frames | $`B`$, $`E`$, $`W`$, $`G`$; $`V1`$, $`V2`$ | robot base (`base_link`); end effector `gripper_frame_link`, a fixed child of `gripper_link`, which carries the wrist mount (ADR-032); wrist and global colour optical frames; the ledger lives in $`G`$. V1, V2: ground-truth cameras, never method inputs |
| Calibration and FK | $`X = {}^{E}T_{W}`$ (`T_E_W`), $`Y = {}^{G}T_{B}`$ (`T_G_B`), $`{}^{B}T_{E}(q)`$ (`fk(q)`) | hand-eye (eye-in-hand), robot-world (eye-to-hand), URDF forward kinematics |
| Wrist pose | $`{}^{G}T_{W}(t) = Y\,{}^{B}T_{E}\big(q(t-\delta_W)\big)\,X`$ | wrist camera pose at frame time $`t`$ |
| Joints | $`q \in \mathbb{R}^{5}`$, $`\dot q`$, $`g`$; $`J_b(q)`$ | SO-101 arm joints in URDF radians, rates, gripper opening; 6 x 5 body Jacobian of $`E`$ |
| Intrinsics | $`K_G`$, $`K_W`$; $`\pi_W(\cdot)`$ | pinhole intrinsics after undistortion; projection into W |
| Uncertainty of the chain | $`\Sigma_X`$ (in $`W`$), $`\Sigma_Y`$ (in $`B`$), $`\Sigma_{XY}`$, $`\Sigma_q`$; $`\delta_W`$, $`\delta_G`$, $`\sigma_\delta`$; $`R`$ (`R_det`) | 6 x 6 calibration covariances and their joint 12 x 12 bootstrap covariance (cross block included); effective joint-noise covariance from the FK error map; latencies and latency std including jitter; wrist detection-noise covariance |
| Ledger entry $`i`$ | $`\mathrm{id}_i`$, $`\boldsymbol\mu_i`$, $`\Sigma_i`$ (`mu_G`, `Sigma_G`), $`r_i`$, $`s_i = (s^{\mathrm{life}}_i, s^{\mathrm{vis}}_i)`$, $`a_i`$, $`C_i`$, $`t_i`$ | identity; fruit-centre mean and 3 x 3 covariance in $`G`$; radius; lifecycle and visibility state; attributes (ripeness, defect, do-not-pick, deferred); harm cost in s; last update |
| Observations | $`\mathbf u`$, $`z^{s}`$, $`r_{\mathrm{px}}`$, $`\kappa`$, $`\kappa_W`$; $`\mathbf p_G`$, $`\Sigma_{p_G}`$, $`A_{p_G}`$ | detected centre (px), robust surface depth (m), apparent radius (px), surface-to-centre factors for G and W; wrist-only 3D estimate in $`G`$, its covariance, its shared-error Jacobian |
| Projection | $`\hat{\mathbf u}_i(t)`$, $`\hat z^{s}_i`$, $`\boldsymbol\nu`$, $`S_i(t)`$; $`A_i`$, $`\Sigma_c`$, $`\hat{\mathbf c}_t`$; $`d^2_{ij}`$, $`\gamma_m`$; $`p^{\mathrm{vis}}_i`$, $`\beta`$ | predicted centre and surface depth in W, innovation and its covariance; shared-error Jacobian and covariance of $`(X, Y, q, \delta_W, s_G)`$ and the per-frame common correction (M5 stage 1); squared Mahalanobis distance and $`\chi^2_m`$ gate; visibility probability; predicted blur (px) |
| Decision | $`i^{\star}`$, $`p_{\mathrm{wrong}}`$, $`C_{\mathrm{harm}}`$, $`c_{\mathrm{look}}`$, $`C_{\mathrm{abs}}`$, $`K_{\mathrm{look}}`$, $`\lambda`$, $`s`$, $`T_{\mathrm{cyc}}`$ | committed target; posterior probability that it is the wrong fruit; harm cost (s); time of one more look (s); abstention cost (s); max looks; per-event act threshold $`c_{\mathrm{look}}/C_{\mathrm{harm}}`$ of the charter form; look-cost scale of the RC sweep; mean cycle time |
| Scene | $`\rho`$, $`\bar d`$, $`d_{\min}`$, $`D`$, $`\sigma^{G}_{z}`$ | twin spacing (centre distance / mean diameter); mean and smallest fruit diameter; G-to-plant distance; G fruit-centre depth std |
| Evaluation | $`\mathcal{R}`$, $`\mathcal{F}`$, $`\tau`$, $`W^{*}`$; $`f^{\star}_e`$, $`\ell^{\star}_e`$, $`g_e`$, $`a_e`$, $`h_e`$, $`C_f`$; $`t_{0,e}`$, $`t_{1,e}`$, $`\nu_W`$, $`A_W`$ | realistic and failure regions, G0 threshold, best geometric WTR; per event: GT target, committed ID, acted-on fruit, acted flag, collateral flag, GT harm cost; handoff and first-attachment frames, GT visible fraction and area in W |
| Metrics | HS@1, HS@k, RAL, WTR, WTR_harm, WTR_benign, MR, LS, CE, HC, RC, AURC_T, ECE, CVIDF1, HOTA, AssA, CVMA, NEES, NIS | fixed names, defined in §8 (MR: miss rate) |

### Ledger states

The state is a pair $`s_i = (s^{\mathrm{life}}_i, s^{\mathrm{vis}}_i)`$: lifecycle TENTATIVE, ACTIVE, TARGETED, PICKED, DROPPED, RETIRED, and visibility in G (VISIBLE, ARM_OCCLUDED, LEAF_OCCLUDED, WRIST_ONLY, MISSING) while ACTIVE or TARGETED. A targeted fruit is usually arm-occluded during the approach, so the two cannot be one flat state. "Deferred" (after an abstention) is a flag, not a state (ADR-034).

Lifecycle transitions: TENTATIVE (an unmatched detection) → ACTIVE when confirmed, else discarded; ACTIVE (a confirmed fruit on the plant; MISSING means missed with a clear view, or not back after the arm left) → TARGETED when M6 commits, → DROPPED if it falls, → RETIRED (lost) after a missing timeout; TARGETED → ACTIVE on abstain or retarget, → PICKED when detachment is confirmed, → DROPPED if the target falls during the approach; PICKED (in the gripper) → RETIRED (harvested) at the bin, → DROPPED if lost before the bin; DROPPED → RETIRED (dropped) when logged.

RETIRED stores a reason: harvested, dropped, lost or retracted (never a fruit). The gripper and the bin are portal nodes, and count conservation holds per plant $`p`$, with "lost" kept at zero (every increment raises FM7, §6):

```math
N^{\mathrm{det}}_{p} = N^{\mathrm{ledger}}_{p} + N^{\mathrm{picked}}_{p} + N^{\mathrm{dropped}}_{p}
```

$`N^{\mathrm{det}}_{p}`$ counts confirmed IDs ever born on plant $`p`$ (G-born and wrist-born, minus retractions); $`N^{\mathrm{ledger}}_{p}`$ the IDs still on the plant (ACTIVE or TARGETED); $`N^{\mathrm{picked}}_{p}`$ the IDs in PICKED (in the gripper portal) or RETIRED as harvested; $`N^{\mathrm{dropped}}_{p}`$ drops confirmed by G. For scoring, ACTIVE and TARGETED map to the coarse state ON_PLANT; the other coarse states are PICKED, DROPPED and RETIRED.

## 5. Hardware, calibration and synchronization (M0)

Nothing has been bought, built or measured. Specs marked (unverified) come from vendor pages or search snippets and are checked on arrival (M0.1); prices are in §13. Every threshold is provisional until G0.

| Role | Camera | Key specs | Planned mode |
|---|---|---|---|
| W, primary | RealSense D405 on the [official SO-101 wrist mount](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Wrist_Cam_Mount_RealSense_D405) | about 0.07-0.5 m, passive stereo, global shutter, about 87 x 58 deg, about 60 g (all unverified) | RGB-D 848x480 at 30 Hz |
| W, shutter comparison | 1 MP colour global-shutter UVC module (OV9782 class) | RGB only; up to 100 Hz (unverified) | 1280x800 MJPG, envelope study only |
| W, fallback | 32x32 mm UVC module on the official hex-nut mount | RGB only, usually rolling shutter; camera + mount 35 g (CAD value) | 640x480 at 30 Hz |
| G, primary | RealSense D435i on a tripod or 4040 frame at D = 0.6 / 1.0 / 1.5 m | depth global and RGB rolling shutter; about 0.3-3 m (unverified) | RGB 1920x1080 and depth 848x480 at 30 Hz |
| G, alternative | Orbbec Gemini 336 | 335 family optimal 0.26-3 m (unverified) | fixed in M0.2 |

- G is static, so rolling-shutter RGB is acceptable there; W moves, so W should be global shutter unless the envelope study shows otherwise. A 30 mm fruit spans about 89 px in W at 0.15 m and about 69 / 42 / 28 px in G at 0.6 / 1.0 / 1.5 m (computed from the unverified FOVs).
- Placement: plant 0.25-0.30 m in front of the base (441 mm horizontal reach reported by a [third-party test](https://github.com/roboninecom/SO-ARM-102/blob/main/docs/specifications.md)); G pitched down 20-35 deg and 45-90 deg in azimuth away from the W approach direction, because that viewpoint difference is what makes twins ambiguous; with W looking down at 25-65 deg, the 3D angle between the W viewing ray at handoff and the G optical axis is then about 40-80 deg (computed; measured on the rig at G0, and the one angle definition used in §7 and §9); anchor ChArUco board fixed to the table, visible to G and reachable by W.
- Payload (UNVERIFIED): the same third-party source lists 150 g for the SO-ARM 101; D405 + mount + cable drag is about 75-90 g (est.). M0.1 load test with the full wrist payload (D405, mount, cable, V2 marker plate P, heaviest artificial fruit): 10 poses incl. full extension. Sag is reported relative to the command and to encoder FK. The test passes if the encoder-FK-vs-board-PnP wrist position residual after the tier-1 gravity term is ≤ 2 mm at every pose and no overload, voltage or temperature protection event occurs in a 30-min duty cycle; else a lighter mount, the UVC fallback, 12 V servos, then the Lite 6 path (ADR-029).
- Compute: Ubuntu 24.04, RTX-class GPU with ≥ 12 GB (to confirm), 8+ cores, 32-64 GB RAM, ≥ 4 TB NVMe for working data plus a separate ≥ 8 TB backup disk with a nightly copy verified against the episode sha256 manifests; each depth camera on its own controller of a PCIe USB 3 card, no hubs, USB autosuspend off.

### M0 work breakdown

- **M0.1** rig build and load test; the pull force the arm delivers at the pick pose, measured with a force gauge (it bounds the clip or magnet detach force, §17); check on the rig that every layout position admits an IK-feasible pre-pose with the target in the W field of view (§9), otherwise move the plant.
- **M0.2** intrinsics and depth noise ($`\sigma_z(Z) = a + bZ^2`$ for G and W).
- **M0.3** $`X`$, $`Y`$ and their joint covariance.
- **M0.4** latency and jitter.
- **M0.5** FK chain error.
- **M0.6** wrist blur and depth envelope.
- **M0.7** recorder.
- **M0.8** safety.

*G0-lite* (by day 8 of G0):

- SO-101 built with the D405 mounted and a 10-min load check.
- USB 3 enumeration and per-frame metadata checks for the D405 and the G camera.
- Factory intrinsics with a held-out check.
- BA from ≥ 20 W and ≥ 12 G flag views with $`n_{\mathrm{boot}}`$ = 200.
- Motion-correlation latency for W (M0.4-a).
- G fruit-centroid depth σ at 0.6 and 1.5 m.
- A tier-0 FK model from 40-60 poses.
- A 3 speeds x 2 distances D405 envelope.
- Sidecars for the 20 G0 approaches (the LeRobot copy is built in WP1).
- E-stop, limits and a checklist before first motion.

*Full* (before `lab_v0`, gate G1):

- 30-min duty cycle, sag check and `rig_v001.yaml`.
- A re-calibration decision.
- 25-40 W and 15-25 G views with $`n_{\mathrm{boot}}`$ ≥ 500 and full acceptance.
- Timing experiments a-f on all cameras (including the LED box of M0.4-d) with a drift test.
- About 200 FK poses with tier selection and the Lite 6 check.
- A fractional-factorial envelope over 3 cameras.
- Integrity and conversion tests with a dataset card.
- The full safety checklist and review (§17).

M0 produces every input of the projection covariance $`S_i`$ (§6, M2) except the ledger term: $`\Sigma_X`$, $`\Sigma_Y`$ and their cross block (M0.3), $`\Sigma_q`$ or an end-effector covariance field (M0.5), $`\delta`$ and $`\sigma_\delta`$ (M0.4), pixel noise $`R`$ and depth noise (M0.2), and the blur envelope for M3 and the controller (M0.6).

### Calibration

- **Intrinsics.** Factory intrinsics by default; re-calibrate from 30-50 ChArUco images (20 % held out) if the factory held-out RMS exceeds 0.5 px or re-calibration lowers it by > 20 %. Depth units are read from every device: librealsense defaults the D405 to 0.1 mm units ([d400-device.cpp](https://github.com/realsenseai/librealsense/blob/master/src/ds/d400/d400-device.cpp)), so mm are never assumed (ADR-031).
- **Hand-eye as one joint problem.** W views of the anchor board give $`X`$ and the board pose in $`B`$; G views of a flag board on the gripper give $`Y`$ and the flag pose in $`E`$; G views of the anchor board close the loop. OpenCV's closed-form solvers (`calibrateHandEye`, `calibrateRobotWorldHandEye`) initialise one Huber-robust bundle adjustment (BA) over all observations (ADR-028). Targetless methods ([AnchorHEC](https://arxiv.org/abs/2611.02884), [SyncHeC](https://arxiv.org/abs/2611.02999), [MEMS-HEC](https://arxiv.org/abs/2612.06050)) are comparisons only.
- **Covariances by bootstrap.** Views are resampled with replacement and the BA restarted, giving $`\Sigma_X = \tfrac{1}{n_{\mathrm{boot}}-1}\sum_b (\boldsymbol\xi^{(b)} - \bar{\boldsymbol\xi})(\boldsymbol\xi^{(b)} - \bar{\boldsymbol\xi})^{\top}`$ with $`\boldsymbol\xi^{(b)} = \mathrm{Log}(\hat X^{-1}\hat X^{(b)})`$; $`\Sigma_Y`$ likewise. The stacked vector $`[\boldsymbol\xi_X;\,\boldsymbol\xi_Y;\,\Delta q]`$ comes from the same resamples, so its joint covariance $`\Sigma_{XY\Delta}`$, X-Y cross block included, is stored in `calib.json` ($`\Delta q`$ only when the BA fits it). Cross-check: Gauss-Newton covariance scaled by the reduced χ²; translation and rotation blocks are compared separately, and if either trace ratio leaves 0.5-2 the bootstrap covariance is scaled by the larger ratio. $`\Sigma_X`$ and $`\Sigma_Y`$ are validated by the NEES of ≥ 10 independent re-calibrations (new board placements and poses) against the bootstrap covariance.

<details>
<summary>Joint BA objective, acceptance and per-session checks</summary>

With board corners $`p_k`$, detected pixels $`u`$ and Huber loss $`\psi`$ (intrinsics fixed; only the three pitch-joint offsets in $`\Delta q`$ are optional, kept if they cut held-out error by ≥ 10 %):

$`\displaystyle \begin{aligned} \min_{X,\,Y,\,{}^{B}T_{\mathrm{brd}},\,{}^{E}T_{\mathrm{flag}},\,\Delta q}\; & \sum_{i,k} \psi\Big( \big\lVert u^{W}_{ik} - \pi_W\big( X^{-1}\,{}^{B}T_{E}(q_i+\Delta q)^{-1}\,{}^{B}T_{\mathrm{brd}}\,p_k \big) \big\rVert^2_{R_W^{-1}} \Big) \\ + & \sum_{j,k} \psi\Big( \big\lVert u^{G}_{jk} - \pi_G\big( Y\,{}^{B}T_{E}(q_j+\Delta q)\,{}^{E}T_{\mathrm{flag}}\,p_k \big) \big\rVert^2_{R_G^{-1}} \Big) + \sum_{k} \psi\Big( \big\lVert u^{G,0}_{k} - \pi_G\big( Y\,{}^{B}T_{\mathrm{brd}}\,p_k \big) \big\rVert^2_{R_G^{-1}} \Big) \end{aligned}`$

Acceptance (provisional): intrinsics held-out reprojection RMS ≤ 0.5 px (D405, D435i, Gemini) or ≤ 0.7 px (UVC); FK-free loop through the G anchor board ≤ 0.5 px; held-out / training RMS ≤ 1.2; Tsai, Park, Daniilidis, Shah, Li and BA agree within 0.5 deg and 3 mm; bootstrap 95 % half-width $`X`$ ≤ 2 mm and 0.3 deg, $`Y`$ ≤ 3 mm and 0.2 deg; chain prediction of held-out anchor corners in W reported (median, P95; FK error dominates it). Per session: 10 W poses on the anchor board (median chain residual shift > 2σ re-runs M0.3), a G anchor pose shift > 1 mm or 0.1 deg updates $`Y`$, witness marks, and a motion-correlation run at start and end (drift > 2 ms flagged).

</details>

### Time synchronization

- Common timeline: host `CLOCK_REALTIME` in int64 ns, because librealsense global time maps device clocks to `system_clock` and Orbbec defaults to `REALTIME`; `CLOCK_MONOTONIC` is logged next to it, chrony runs slew-only during sessions, and any `REALTIME - MONOTONIC` step over 1 ms flags the window (ADR-027).
- Frames use the SDK's device-derived global timestamp converted to mid-exposure ([rs_frame.h](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h), [Orbbec timestamp guide](https://github.com/orbbec/OrbbecSDK_v2/blob/main/docs/tutorial/timestamp.md)); host arrival is logged but never used when a device timestamp exists. Per-frame metadata (sensor timestamp, actual exposure, frame counter) is verified for the D405 and the G camera on the stock Ubuntu 24.04 kernel on G0 day 5; if it is missing, the librealsense kernel patch or an RSUSB-backend build is used, and frames without metadata are flagged and kept out of timing-critical use. Joint samples carry request and response times; the sample time is their midpoint. UVC modules have host timestamps only.
- $`q(\cdot)`$ is a cubic spline through the joint samples, evaluated at $`t - \delta_W`$. $`\delta_W`$ and $`\delta_G`$ are estimated end-to-end per camera and exposure, so constant errors in timestamp semantics end up inside $`\delta`$; jitter enters $`S_i`$ through $`\sigma_\delta^2 (J_t v)(J_t v)^{\top}`$.
- No hardware trigger (ADR-027): the D405 has no inter-camera sync in librealsense, servos cannot be triggered, and the lab scene is static. At $`f \approx 447`$ px and Z = 0.15 m, a 2 ms error at 0.3 m/s is 0.6 mm or 1.8 px, small next to an 89 px fruit. Revisit if $`\sigma_\delta`$ > 2 ms on hardware-stamped cameras (5 ms on UVC) or for moving field scenes.

<details>
<summary>Timing experiments M0.4-a to M0.4-f and thresholds</summary>

**M0.4-a** sinusoidal joint excitation (0.2-2 Hz, peak about 0.3 m/s) with W on the anchor board and G on the flag; per-frame PnP vs chain prediction on a 1 ms grid over [-50, 150] ms, golden-section refinement and a moving-block bootstrap CI give $`\delta_W`$ and $`\delta_G`$. **M0.4-b** ≥ 50 sharp single-joint steps (encoder onset vs image-motion onset) cross-check $`\delta_W`$. **M0.4-c** per-frame offsets from residuals along the image velocity give $`\sigma_\delta = 1.4826\,\mathrm{MAD}`$ (upper bound). **M0.4-d** an LED in a shielded box (≤ 2 Hz, host-logged command time) gives camera-side latency and checks mid-exposure stamps. **M0.4-e** (optional) a fast pattern gives the UVC rolling-shutter line time. **M0.4-f** 10 min of joint reads give round-trip time and the achievable read rate.

Thresholds for hardware-stamped cameras (host-stamped UVC modules in parentheses): offset 95 % CI half-width ≤ 2 (5) ms; $`\sigma_\delta`$ ≤ 2 (5) ms; drift over 30 min ≤ 2 (5) ms; counter gaps < 0.1 %; W image error from timing at 0.3 m/s ≤ 2 (5) px; joint round trip P99 ≤ 5 ms. If jitter is large: spline interpolation always, honest $`\sigma_\delta`$ in $`S_i`$, reject frames from unexpected timestamp domains, slow down near the target, fix the USB topology, raise the read rate, or move W back to a hardware-stamped camera.

</details>

### FK chain error and the Lite 6 trigger

M0.5 measures the chain error that M2 actually uses, not joint error alone. The measured wrist pose is written as FK chain times residual, $`{}^{G}\hat T_{W,i} = Y\,{}^{B}T_{E}(q_i)\,X\,\mathrm{Exp}(\boldsymbol\varepsilon_i)`$, i.e. $`\boldsymbol\varepsilon_i = \mathrm{Log}\big((Y\,{}^{B}T_{E}(q_i)\,X)^{-1}\,{}^{G}\hat T_{W,i}\big)`$ (the same convention as $`\mathbf e(t)`$ in §7), with the wrist pose measured inside-out (anchor board seen by W and G) and outside-in (flag seen by G), over about 200 poses reached from both directions of every joint (ADR-029). Because $`\boldsymbol\varepsilon_i`$ also holds the Y error and the PnP noise of $`{}^{G}\hat T_{W,i}`$, the FK tier parameters are fitted jointly with $`X`$ and $`Y`$ in the M0.3 BA (held-out poses for tier selection). Where that is not done, $`\Sigma_{FK} = \operatorname{Cov}(\boldsymbol\varepsilon) - \overline{\mathrm{Ad}_i\Sigma_Y\mathrm{Ad}_i^{\top}} - \Sigma_{\mathrm{meas}}`$, with $`\mathrm{Ad}_i`$ mapping a Y perturbation into W at pose $`i`$ and $`\Sigma_{\mathrm{meas}}`$ propagated from the PnP covariances and checked to be positive semi-definite; the mean of $`\boldsymbol\varepsilon`$ is absorbed by the tier-1 offsets, not by $`\Sigma_{FK}`$. The G0 simulator draws only these FK residuals on top of its X and Y draws (ADR-063). Priors: a [third-party test](https://github.com/roboninecom/SO-ARM-102/blob/main/docs/specifications.md) reports a calculated ±2.96 mm tip error from base backlash and 7.5 mm frame-only deflection at the tip under 300 g at full extension (measured with printed servo dummies in joints 2-4, so servo compliance is not included); one 12-bit encoder count is 0.088 deg, about 0.7 mm at 0.44 m (computed).

Three model tiers: (0) a constant 6 x 6 end-effector covariance $`\Sigma_{EE}`$; (1) per pitch joint an offset, backlash by direction of last motion, gravity compliance and noise, $`q^{\mathrm{true}}_j = q_j + o_j + b_j\,\mathrm{sgn}_j + k_j\,\tau_{g,j}(q) + n_j`$, giving a correction and $`\Sigma_q = \mathrm{diag}(\sigma_j^2)`$; (2) only if tier 1 fails, a covariance field $`\Sigma_{EE}(q)`$ over the workspace.

The simplest tier whose held-out mean NEES passes the cluster-robust consistency rule (§6, M2) is chosen (tier 1 also needs ≥ 20 % lower RMS than tier 0). The FK share of the robot-side error is defined once, on the 2 x 2 pixel block at Z = 0.15 m, as $`\eta_{FK} = \operatorname{tr}(J_q\Sigma_q J_q^{\top}) / \operatorname{tr}(S^{\mathrm{rob}}_{uv})`$, where $`S^{\mathrm{rob}}_{uv}`$ holds only the FK, hand-eye, robot-world and latency terms, so $`\eta_{FK}`$ does not depend on the G distance (§9, R3 and H1.2 use this definition). After mitigations (tuning, cable unloading, a consistent final approach direction, UVC payload, 12 V servos), the UFactory Lite 6 (est. 3.0-4.4k USD; vendor specs unverified) is evaluated if (A) $`\eta_{FK} \ge 0.5`$ and the FK r95 at W is ≥ $`0.4\,d_{\min}`$ (8 mm for 20 mm fruit), or (B) the median 3D error at contact exceeds 10 mm in a pilot with oracle identities.

### Wrist blur and depth envelope (M0.6)

Blur length $`\beta \approx f\,t_{\mathrm{exp}}\,(\lVert v_\perp \rVert / Z + \lVert \omega_\perp \rVert)`$: 1.2 px at 0.1 m/s, Z = 0.15 m, 4 ms; 14.3 px at 0.3 m/s and 16 ms; 30.6 px at Z = 0.07 m (computed for $`f \approx 447`$ px). The design crosses camera (D405, OV9782 module, 32x32 UVC), speed (0-0.30 m/s), distance (0.07-0.40 m) and exposure (1-16 ms and auto), about 70 cells per camera chosen to cover blur evenly from 0 to 40 px, each run 3 times in both directions with static reference stops. Detection uses a mixed-effects logistic model on $`\log(1+\hat\beta)`$ and $`\log Z`$; a likelihood-ratio test checks whether speed and exposure add information beyond predicted blur. `envelope.yaml` stores per camera and exposure $`\beta_{\max}(Z)`$ (recall ≥ 0.95 of static, depth validity ≥ 0.8, depth error ≤ 2 mm), `p_detect(β, Z)`, $`v_{\max}(Z) = \beta_{\max}(Z)\,Z/(f\,t_{\mathrm{exp}})`$, `z_min` and `depth_ok(β, Z)`. Acceptance: the planned profile (≤ 0.3 m/s far from the plant, ≤ 0.1 m/s within 0.1 m) lies inside the envelope, else slow down or switch camera.

### Recording format

- **Two copies (ADR-030).** A LeRobotDataset v3.0 copy on a 30 Hz grid for interop, built offline after each episode; and lossless sidecars as the source of truth (full-rate joints with request and response times, per-frame device and host timestamps and metadata, calibration with covariances). Anything that needs millisecond timing reads the sidecars.
- **Depth (ADR-031, proposed).** Canonical depth is raw uint16 in device units plus the per-device `depth_scale_m`, stored losslessly as 16-bit PNG in the sidecars. The LeRobot copy receives float32 metres with linear quantization over 0.05-2.5 m (step about 0.6 mm) and is for interop and browsing only. LeRobot treats integer depth as mm ([docs](https://github.com/huggingface/lerobot/blob/main/docs/source/video_encoding_parameters.mdx)), so raw D405 units passed as integers would be a silent 10x error; its default log quantization has a step of about 1.2-1.6 mm at 0.3-1.5 m (computed), comparable to the errors being measured.
- **Episodes.** One episode is one continuous recording on one layout (a HandoffBench sequence of several target events) with one LeRobot episode index and one sidecar folder; each target event is a time window inside it, listed in `events.parquet` and indexed in `sequences.csv`. Grid ticks take each camera's nearest offset-corrected mid-exposure frame within 1/60 s, else repeat and flag. Integrity checks after every episode: the D405 enumerates as USB 3.x, monotonic timestamps, counter gaps < 0.1 %, expected timestamp domain, no clock step > 1 ms, joint round trip P99 ≤ 5 ms, LeRobot depth round trip within one quantization step, sha256 for every file. Storage is about 1 GB per minute with both depth streams (est.).

Raw data live in a local `dpt-data/` root, never in git: `lerobot/` (the 30 Hz copy) and `sidecar/` with rig YAMLs and the pinned URDF, per-session calibration (`K`, distortion, $`X`$, $`Y`$, their covariances, `depth_scale_m`, depth noise, timing), the FK error map and model, `envelope.yaml`, and one folder per episode (`manifest.json` with rig, calibration, FK-model and envelope IDs, code commit and sha256 sums; `joints.parquet`; `frames_global.parquet` and `frames_wrist.parquet`; `depth_global/` and `depth_wrist/` PNGs; `events.parquet`). The release layout is in §7.

## 6. Method (M1-M8)

Everything here is planned; nothing is implemented, trained or measured. Values are planned defaults, tuned on `lab_v0` and frozen before G2; numbers marked est. are design-time estimates; the M5 solver timings and LP-integrality observations come from a small unreleased toy script and are indicative only until M5-A5 measures them.

| ID | Module | Role | When |
|---|---|---|---|
| M0 | Platform | rig, time sync, calibration, measured FK error map, wrist blur and depth envelope, recorder, safety (§5) | G0-lite, then Full by G1 |
| M1 | Fixed-camera ledger | one 3D Gaussian and state per fruit in G; arm-occlusion gating | always |
| M2 | Kinematic projection prior | ledger → wrist image with first-order uncertainty; NEES / NIS checks | always |
| M3 | Wrist tracking | ego-motion-compensated wrist tracklets, blur score, wrist-only 3D | always |
| M4 | Learned components | M4a per-fruit heteroscedastic uncertainty (always on); M4b cross-view appearance + constellation embeddings | M4b only after GO or GO-marginal |
| M5 | Global data association | fuse-then-link: per-frame Hungarian with dustbins, then a 1-2 s sliding-window ILP | always |
| M6 | Decision and write-back | target filter, re-acquisition, verify-before-act, count-conserving write-back | always |
| M7 | W2G label engine | wrist close-ups label partially visible fruit for G; hidden fruit feed an occupancy prior | after G3 (after G1 under NO-GO) |
| M8 | Online calibration | refinement under injected drift | stretch |

### M1 Fixed-camera ledger

M1 keeps one entry per fruit for the whole plant in frame $`G`$ and keeps entries alive while the arm crosses the global view. Default detector: [RF-DETR-Seg](https://github.com/roboflow/rf-detr) (Apache-2.0 Seg sizes), with [SAM 2.1](https://github.com/facebookresearch/sam2) for box-prompted mask refinement offline only (annotation and GT; the online GPU budget has no room for it, §4); [Detectron2](https://github.com/facebookresearch/detectron2) Mask R-CNN as fallback; AGPL and custom-licence models only as optional comparisons (ADR-033, §17). Default weights use [GHAI strawberry](https://github.com/AxisAg/GHAIDatasets) data (CC BY 4.0), own rig frames and [Helios](https://github.com/PlantSimulationLab/Helios) renders. A 25 mm fruit spans about 23-58 px at 1.5-0.6 m in the 1920x1080 G stream (about 16-39 px at 1280x720; computed from the unverified FOV), so G frames are cropped or tiled; the model size is chosen by the recall test M1-A1.

Per G detection: erode the mask and remove pixels inside the dilated arm mask (a moving arm corrupts fixed-camera depth near itself, as [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) report); keep depths within 3 × 1.4826 MAD of the median; surface depth $`z^{s}`$ is their median; the centre pixel is the mask centroid, or a circle fit for partial masks; radius $`r_i = z^{s} r_{\mathrm{px}} / f`$ fused with a per-class prior; centre depth $`z_c = z^{s} + \kappa r_i`$ (about 0.71 r for a sphere, calibrated per class). Then:

```math
\boldsymbol\mu = z_c\,K_G^{-1}\begin{bmatrix}u_c\\ v_c\\ 1\end{bmatrix},\qquad
\Sigma = J_{bp}\,\operatorname{diag}\!\left(\sigma_u^2,\ \sigma_v^2,\ \sigma_{z_c}^2\right)J_{bp}^{\top} + \Sigma_{\mathrm{occ}},\qquad
\sigma_{z_c}^2 = \sigma_{z,G}^2(z^{s}) + \kappa^2\sigma_r^2 + \frac{\pi}{2}\,\frac{(1.4826\,\mathrm{MAD})^2}{n_{\mathrm{eff}}}
```

$`J_{bp}`$ is the back-projection Jacobian, so most of the uncertainty lies along the G viewing ray: $`\Sigma_i`$ is a long ellipsoid that projects to a long ellipse in W (hypothesis for RQ1: twins separated mainly along the G ray are the hardest case). Stereo errors of a static camera largely repeat between frames, so fusion keeps a floor and a staleness term, $`\Sigma_i(t) = \Sigma_{\mathrm{floor}}(z) + \big(\sum_k \Sigma_{i,k}^{-1}\big)^{-1} + (t - t_i)\,Q_f`$. M4a replaces the analytic $`\Sigma`$ once it passes its tests.

**Arm-occlusion gating** (not claimed as novel). The SO-101 URDF ([so101_new_calib.urdf](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf)) is rendered at $`q(t-\delta_G)`$ into G by CPU ray casting in `perc_G` (Open3D, half resolution, ≤ 5 ms), and the mask is dilated by the projected 3σ of the FK and $`Y`$ errors. An entry whose predicted disk overlaps the dilated mask behind the rendered arm becomes ARM_OCCLUDED and is frozen (no update, only $`Q_f`$ growth). Detections inside the mask never create entries, so the gripper or a held fruit cannot become a new ledger fruit.

Parameters: erosion 2-3 px, ≥ 15 valid depth pixels; $`\kappa`$, radius prior, $`a, b`$, $`\Sigma_{\mathrm{floor}}`$ fitted on the rig; occluder margin $`r_i`$; arm-overlap threshold 0.5. Runtime per G frame (one RTX GPU, planned): detector ≤ 20 ms at 5 Hz asynchronous (up to 15 Hz only if the concurrent GPU smoke test passes), mask-to-Gaussian ≤ 2 ms for 100 fruit and ray casting ≤ 5 ms (CPU, both in `perc_G`), ledger update ≤ 1 ms (in `core`).

### M2 Kinematic projection prior

For every ledger entry, M2 predicts its centre, ellipse, surface depth, apparent size and visibility in the current wrist frame, with first-order uncertainty from the ledger, the encoders, both calibrations and the latency. With $`\mathbf p_W = (x, y, z)^{\top} = X^{-1}\,{}^{E}T_{B}\,Y^{-1}\boldsymbol\mu_i`$ and $`\hat{\mathbf u}_i = \pi_W(\mathbf p_W)`$:

```math
S_i(t) = J_\mu\Sigma_i(t)J_\mu^{\top} + J_q\Sigma_qJ_q^{\top} + J_X\Sigma_XJ_X^{\top} + J_Y\Sigma_YJ_Y^{\top} + \sigma_\delta^2\,(J_tv)(J_tv)^{\top} + R
```

Here $`\sigma_\delta^2 = \sigma_{\mathrm{offset}}^2 + \sigma_{\mathrm{jitter}}^2`$, $`R = R(\beta, r_{\mathrm{px}})`$ comes from M3, and a configuration-dependent flange term $`J_E\Sigma_{EE}(q)J_E^{\top}`$ is added if M0 shows that FK error is not explained by joint noise. With wrist depth the innovation is 3-D: the predicted surface depth is $`\hat z^{s}_i = \mathbf e_3^{\top}\mathbf p_W - \kappa_W r_i`$.

Refinements of this charter form (ADR-063): $`X`$ and $`Y`$ come from one joint BA, so their two terms are computed jointly as $`[J_X\ J_Y]\,\Sigma_{XY}\,[J_X\ J_Y]^{\top}`$ with the cross block from the same bootstrap (the display is the special case of a zero cross block); a per-session G depth-scale error $`s_G`$, shared by neighbouring fruit, enters through $`\partial\hat{\mathbf u}_i/\partial s_G = J_{\mu,i}\boldsymbol\mu_i`$ ($`\Sigma_i`$ then holds only the fruit-specific depth error); for a rolling-shutter W, FK is evaluated at each row's capture time $`t + (v_{\mathrm{px}} - v_c)\,t_{\mathrm{line}}`$, with $`t_{\mathrm{line}}`$ from M0.4-e; and the held-out reprojection RMS of $`K_W`$ adds an isotropic term to $`R`$.

<details>
<summary>Jacobians and derivation (first order)</summary>

$`R_{WG}`$, $`R_{WE}`$, $`R_{WB}`$ are the rotation parts of $`{}^{W}T_{G}`$, $`X^{-1}`$ and $`X^{-1}\,{}^{E}T_{B}`$; $`[\mathbf a]_\times`$ is the skew matrix; $`J_\pi = \partial\pi_W/\partial\mathbf p_W = \begin{bmatrix} f_x/z & 0 & -f_x x/z^2\\ 0 & f_y/z & -f_y y/z^2\end{bmatrix}`$.

$`\displaystyle J_\mu = J_\pi R_{WG},\quad J_X = J_\pi\begin{bmatrix}-I_3 & [\mathbf p_W]_\times\end{bmatrix},\quad J_E = J_\pi R_{WE}\begin{bmatrix}-I_3 & [\mathbf p_E]_\times\end{bmatrix},\quad J_q = J_E J_b(q),\quad J_Y = J_\pi R_{WB}\begin{bmatrix}-I_3 & [\mathbf p_B]_\times\end{bmatrix},\quad J_t v = -J_E J_b(q)\,\dot q`$

With $`\mathrm{Exp}(-\boldsymbol\xi)\,\mathbf p \approx \mathbf p - \boldsymbol\rho + [\mathbf p]_\times\boldsymbol\theta`$, a right perturbation of $`X`$, $`{}^{B}T_{E}`$ or $`Y`$ moves $`\mathbf p_W`$, $`\mathbf p_E`$ or $`\mathbf p_B`$ by $`-\boldsymbol\rho + [\mathbf p]_\times\boldsymbol\theta`$, which reaches W through the rotations above. A latency error $`\mathrm d\delta`$ gives $`{}^{B}T_{E}(q(t-\delta_W-\mathrm d\delta)) \approx {}^{B}T_{E}(q(t-\delta_W))\,\mathrm{Exp}(-J_b\dot q\,\mathrm d\delta)`$. With wrist depth, $`J_\pi`$ is replaced by $`H = [J_\pi;\ \mathbf e_3^{\top}]`$ and the depth entry adds $`\kappa_W^2\sigma_{r,i}^2 + \sigma_{z,W}^2(\hat z)`$. These expressions were checked against central finite differences during design; the same check is test M2-A1.

</details>

**Shared errors (ADR-037, ADR-063).** Calibration, encoder, latency and G depth-scale errors are common to all entries in a frame. Stacking $`\mathbf c = [\boldsymbol\xi_X;\,\boldsymbol\xi_Y;\,\delta q;\,\mathrm d\delta;\,s_G]`$ (19 values with tier-1 $`\delta q`$, 20 with a tier-0 flange twist in its place), $`A_i = [J_X\ J_Y\ J_q\ J_tv\ J_{\mu,i}\boldsymbol\mu_i]`$ and $`\Sigma_c = \operatorname{blkdiag}(\Sigma_{XYq}, \sigma_\delta^2, \sigma_s^2)`$, where $`\Sigma_{XYq}`$, the covariance of $`[\boldsymbol\xi_X;\,\boldsymbol\xi_Y;\,\delta q]`$, is the joint bootstrap covariance $`\Sigma_{XY\Delta}`$ of M0.3 (zero rows for $`\Delta q`$ when the BA does not fit it) plus $`\Sigma_q`$ on the joint block:

```math
\operatorname{Cov}(\hat{\mathbf u}_i - \hat{\mathbf u}_j) = J_{\mu,i}\Sigma_iJ_{\mu,i}^{\top} + J_{\mu,j}\Sigma_jJ_{\mu,j}^{\top} + (A_i - A_j)\,\Sigma_c\,(A_i - A_j)^{\top}
```

For adjacent twins $`A_i \approx A_j`$, so the shared error almost cancels in their relative offset, while a per-pair gate (B5) treats it as independent. M2 therefore exports $`A_i`$ and $`\Sigma_c`$, and M5 stage 1 estimates a per-frame common correction from all matched pairs (§6, M5), in the spirit of joint compatibility ([JCBB](https://en.wikipedia.org/wiki/Joint_compatibility_branch_and_bound)).

**Gating, costs and visibility.** $`d^2_{ij} = \boldsymbol\nu_{ij}^{\top}S_{ij}^{-1}\boldsymbol\nu_{ij} \le \gamma_m = \chi^2_m(1-\alpha)`$, with $`S_{ij}`$ as defined in M5 stage 1 and $`m`$ = 2 (RGB) or 3 (RGB-D); the cross-view default is $`\alpha`$ = 0.003 ($`\gamma_2`$ = 11.62, $`\gamma_3`$ = 13.93). The pair cost is the negative log-likelihood, so a large $`S_i`$ cannot win by default. The visibility probability is $`p^{\mathrm{vis}}_i = P^{\mathrm{fov}}_i P^{\mathrm{rng}}_i (1 - P^{\mathrm{grip}}_i)(1 - P^{\mathrm{leaf}}_i) P^{\mathrm{det}}(\beta, \hat z_i)`$: field of view, sensor range, jaws rendered in W, ray casting through the M1 occupancy grid, and recall from the M0 envelope.

**Consistency and linearisation.** A bin passes NIS / NEES if the 95 % cluster-bootstrap CI of the mean (clusters: calibration session x layout, one sample per event) contains $`m`$ and has a half-width ≤ $`0.25\,m`$ ($`m`$ = dof). Samples within a session share one draw of the calibration, FK, latency-offset and G depth biases, so the χ² band $`[\chi^2_{Nm}(0.025)/N,\ \chi^2_{Nm}(0.975)/N]`$ ([1.63, 2.41] for $`m`$ = 2 and [2.54, 3.50] for $`m`$ = 3 at N = 100) is used only for synthetic data with independent draws. The same rule applies in M0.5, M1-A3, M2-A2, M4a and the G0 inflation check (ADR-064). Static-arm frames isolate ledger and encoder terms within a session (one draw of the calibration error per session); a speed sweep isolates latency; a range sweep isolates $`\Sigma_i(z)`$. If a bin fails, one scalar per error source is fitted by maximum likelihood ($`\sigma`$ scaling, [Laves et al.](https://arxiv.org/abs/2104.12376)) and both versions are reported. When $`\eta_i = \sigma_{z,i}/\hat z_i > 0.1`$ (for example 25 mm along the G ray seen from 15 cm, $`\eta \approx`$ 0.17, est.) or near the image border, the [unscented transform](https://en.wikipedia.org/wiki/Unscented_transform) replaces first order (3 + 19 = 22 inputs and 45 sigma points with tier-1 $`\delta q`$; 23 and 47 with a tier-0 flange twist); Monte Carlo with ≥ 256 samples is the offline reference. Implementation: PyTorch float64, FK from [pytorch_kinematics](https://github.com/UM-ARM-Lab/pytorch_kinematics), [Pinocchio](https://github.com/stack-of-tasks/pinocchio) as CPU reference; ≤ 2 ms per wrist frame for 100 entries (est.).

### M3 Wrist tracking

M3 turns the wrist video into short, ego-motion-compensated tracklets from handoff to contact. It does not assign ledger identities; M5 does. Lineage: tracking and re-detection under large camera motion ([Yin and Collins, CVPR 2008](https://doi.org/10.1109/CVPR.2008.4587542)); here the camera motion is known from FK up to the errors M2 models. Per wrist frame (planned):

1. Pose and twist from FK: $`\mathbf V_W = \operatorname{Ad}_{X^{-1}}J_b(q)\,\dot q`$. Detect with RF-DETR-Seg fine-tuned on W images; detections touching the rendered jaws are marked GRIPPER.
2. Predict each live tracklet from its best 3D estimate (D405, triangulated, linked ledger entry, or size cue), else by the rotation-only warp $`K_W\,{}^{k}R_{k-1}K_W^{-1}`$ (wrist rotation between frames from FK) with inflated covariance. Hungarian frame-to-frame matching on $`\tfrac12 d^2`$ plus mask IoU, gate $`\chi^2_2(0.99)`$; tracklets coast at most 5 frames; long gaps are left to M5.
3. Video memory: SAM 2.1 propagates masks only for the target and at most 2 look-alikes within 2 diameters, re-seeded from gated detections. A SAM 2 mask is a measurement, never an identity decision: if its centre fails the ego-motion gate, the record is flagged POSSIBLE_SWAP and dropped (ADR-039). This is the difference from B11, where the segmenter's track is the identity.
4. Blur and noise: predicted blur $`\beta = \lVert\dot{\mathbf u}\rVert\,t_{\mathrm{exp}}`$ from the point interaction matrix ([Chaumette and Hutchinson, 2006](https://hal.archives-ouvertes.fr/inria-00350283)); with mid-exposure stamps the blurred centroid is unbiased, so $`R = \sigma_0^2(r_{\mathrm{px}})\,I_2 + c_\beta\,(\beta^2/12)\,\mathbf n_\beta\mathbf n_\beta^{\top}`$ along the blur direction $`\mathbf n_\beta`$. Frames with $`\beta > \beta_{\max}`$ serve 2D gating only.
5. 3D: with valid D405 depth, the M1 surface-to-centre model mapped into G through $`{}^{G}T_{W}(t)`$. Without depth, a multi-frame centre-and-size estimator over ≤ 1 s uses FK baselines and the scale change (on the optical axis, depth ≈ $`v\,r_{\mathrm{px}}/\dot r_{\mathrm{px}}`$), and exports $`\Sigma_{p_G}`$ and $`A_{p_G}`$ so shared errors are not counted twice. The ledger prior is never used here (ADR-040). A close-range centre bias $`\Delta u_c`$ (about 5 px at 10 cm and 14 px at 6 cm for a 25 mm fruit 27° off-axis, est.) is subtracted.

Budget per wrist frame: detector ≤ 10 ms, SAM 2.1-tiny with ≤ 3 objects ≤ 25 ms, geometry ≤ 3 ms; the newest frame wins. Fallbacks: SAM 2 on the target only, then [EdgeTAM](https://github.com/facebookresearch/EdgeTAM), then detector only. The official SAM 2 video predictor needs a streaming wrapper (open question, §19).

### M4 Learned components

| Part | Design (planned) | When |
|---|---|---|
| M4a heteroscedastic uncertainty | 64 x 64 scale-normalised 6-channel crop (RGB, mask, normalised depth, depth-valid) plus scalars (surface depth, apparent radius, visible fraction, arm overlap, ray angle, leaf-occlusion prior); 4-block CNN + MLP (about 1M parameters, est.); heads for a mean correction and a Cholesky factor $`L`$ in the G-ray frame: $`\Sigma_{i,k} = R_{\mathrm{ray}}(\bar r^{2}LL^{\top})R_{\mathrm{ray}}^{\top} + \epsilon I_3`$. Ground truth never from FK, $`X`$ or $`Y`$. Stage A: Huber on the mean; stage B: Gaussian NLL with $`\Sigma_k + \Sigma^{\mathrm{GT}}_k`$; β-NLL weighting as ablation ([Kendall and Gal](https://arxiv.org/abs/1703.04977), [β-NLL](https://arxiv.org/abs/2203.09168)); one-scalar $`\sigma`$ scaling on a calibration split; inputs outside the training range fall back to the analytic model | always in scope; replaces the analytic $`\Sigma`$ only after M4a-A1 and M4a-A2 |
| M4b cross-view embeddings | frozen [DINOv2](https://github.com/facebookresearch/dinov2) ViT-S/14 mask-pooled appearance → 128-d; constellation code of the 6 nearest fruit (offsets in B over $`\bar r`$, neighbour dropout 0.3); symmetric InfoNCE with temperature $`T_{\mathrm{nce}}`$ over fruit of one plant, look-alikes within 2 diameters and planted harmful twins as hard negatives; Platt-calibrated log-likelihood ratio $`\Lambda_{ij} = a_P\,\mathrm{sim}_{ij} + b_P - \log\frac{\pi_{\mathrm{cal}}}{1-\pi_{\mathrm{cal}}}`$ added to the M5 cost; conditional independence of geometry and appearance checked on held-out pairs (else a 2-feature logistic model). Lineage: [fruit constellations](https://arxiv.org/abs/2602.04722); cross-view contrastive pretraining as in [SplitDiffGrasp](https://github.com/hritam-98/SplitDiffGrasp) (no code or weights reused) | only after a G0 GO or GO-marginal; not trained under NO-GO |

Budgets (est.): M4a ≤ 2 GPU-h training and ≤ 2 ms per G frame; M4b ≤ 4 GPU-h, ≤ 5 ms for 8 wrist crops, G-side cache refreshed at ≤ 2 Hz.

### M5 Global data association (fuse-then-link)

M5 keeps one identity per physical fruit across G, W and time: the handoff (the target chosen in G gets its ledger ID in the first wrist frames that see it), gap bridging (leaf, arm or out-of-view), births (fruit only W sees, state WRIST_ONLY) and deaths (picked, dropped, never-a-fruit, clutter). The linking stage follows the tracklet-level global association of [Bise, Yin and Kanade, ISBI 2011](https://doi.org/10.1109/ISBI.2011.5872571): reliable tracklets first, then a globally consistent set of hypotheses selected by MAP inference solved with linear programming. The cross-view hypotheses and constraints below are this project's extension, not a reproduction of the original hypothesis set.

**Why not min-cost flow (ADR-044).** One unit of flow is one identity, but a fruit seen by G and W at the same time gives two simultaneous detections that must share it; coupling paths, per-camera exclusivity and per-plant portal counts make the problem multi-commodity, where LP integrality is lost in general ([Unimodular matrix](https://en.wikipedia.org/wiki/Unimodular_matrix); a multi-view formulation needed branch-and-price, [Leal-Taixé et al., CVPR 2012](https://is.mpg.de/publications/lealponscvpr2012)), and matching ledger, G and W detections jointly is 3-dimensional matching ([NP-complete](https://en.wikipedia.org/wiki/3-dimensional_matching)). Design answer: **fuse** (M1 attaches G detections to ledger entries, so the per-frame cross-view problem is bipartite and the Hungarian method solves it exactly), then **link** (a small hypothesis-selection ILP over a 1-2 s window keeps exclusivity, conservation and commitments as linear constraints).

**Stage 1, per wrist frame.** The cost of pairing entry $`i`$ with detection $`j`$ is the negative log-likelihood ratio of "$`i`$ produced $`j`$" against "$`i`$ was missed and $`j`$ is new fruit or clutter":

```math
c_t(i,j) = \tfrac{1}{2} d_{ij}^2 + \tfrac{1}{2}\ln\det\left(2\pi S_{ij}\right) - \ln\frac{p^{\mathrm{vis}}_i\,P_D(\hat\beta_i)}{1 - p^{\mathrm{vis}}_i\,P_D(\hat\beta_i)} + \ln\lambda_{\mathrm{clut}} - \ln L^{z}_{ij} - \ln L^{a}_{ij}
```

$`c_t`$ is defined on the 2-D pixel block: $`d^2_{ij}`$ and $`S_{ij}`$ ($`S_i`$ with $`R = R_j(\beta_j)`$) are 2-D, and $`\lambda_{\mathrm{clut}}`$ is the density of unexplained wrist detections per px². $`P_D(\hat\beta_i)`$ is the detection probability at M2's predicted blur $`\hat\beta_i`$ for entry $`i`$, so it does not depend on any one candidate detection. With wrist depth, $`L^{z}_{ij} = \mathcal N(z^{s}_j;\ \hat z^{s}_{i|u},\ s^2_{z|u}) / f_{\mathrm{clut}}(z^{s}_j)`$: the numerator is the depth density conditional on the pixel innovation (Schur complement of the 3-D $`S_{ij}`$) and $`f_{\mathrm{clut}}`$ is uniform over the D405 valid range; without wrist depth $`L^{z}_{ij}`$ = 1, and the 3-D $`d^2`$ is used only for gating ($`\gamma_3`$ = 13.93). $`L^{a}_{ij} = e^{\Lambda_{ij}}`$ is the M4b appearance ratio (1 unless M4b is on). Every entry has a "missed" slot and every detection a "new or clutter" slot at cost 0 (dustbins, as in [SuperGlue](https://arxiv.org/abs/1911.11763)); gated-out pairs cost $`+\infty`$ and a pair is kept only if $`c_t < 0`$. The Hungarian method (`scipy.optimize.linear_sum_assignment`) solves the augmented matrix in well under 1 ms (est.); likelihood-ratio costs were more often correct than bare Mahalanobis distances in Monte Carlo tests by [Altendorfer and Wirkert](https://arxiv.org/abs/1508.04124). Stage 1 also outputs gated candidate lists so that stage 2 can revise it.

**Common correction (ADR-063).** Per wrist frame, stage 1 iterates 2-3 times: (i) the Hungarian on $`c_t`$ built from $`\boldsymbol\nu_{ij} - A_i\hat{\mathbf c}_t`$ with $`S^{\mathrm{ind}}_{ij} = J_{\mu,i}\Sigma_iJ_{\mu,i}^{\top} + R_j + A_i\Sigma_{c|t}A_i^{\top}`$ in place of $`S_{ij}`$; (ii) a generalised-least-squares update of the common correction over the matched pairs $`k`$:

```math
\Sigma_{c|t} = \Big(\Sigma_c^{-1} + \sum_k A_k^{\top}(S^{\mathrm{ind}}_k)^{-1}A_k\Big)^{-1}, \qquad \hat{\mathbf c}_t = \Sigma_{c|t}\sum_k A_k^{\top}(S^{\mathrm{ind}}_k)^{-1}\boldsymbol\nu_k
```

Across frames, $`\hat{\mathbf c}`$ is carried as a slowly varying state whose propagated posterior replaces the zero-mean prior $`\Sigma_c`$, and it is re-estimated under each forced label when $`m(\ell)`$ is computed (M6). Summing per-pair costs with the full $`S_{ij}`$ would count the shared error once per pair (the flaw ADR-037 names for B5); that variant is kept as an ablation.

**Tracklets.** W tracklets come from M3, G tracklets from M1, and frozen history enters as carry-in anchors. Tracklets are cut conservatively (blur outside the envelope, two entries in one gate, overlapping twin masks, gaps > 3 frames, stage-1 label changes), so each is pure; stage 2 re-joins the fragments.

**Stage 2, sliding-window ILP.** Window $`T_{\mathrm{win}}`$ = 1.5 s (1-2 s), re-solved at 5-10 Hz and on events. Every start and end of a selected labelled tracklet $`\varphi`$ must be explained exactly once:

| Hypothesis | Explains | Meaning | Cost source |
|---|---|---|---|
| label $`(\varphi,\ell)`$ | identity of $`\varphi`$ | tracklet observes fruit $`\ell`$ | discounted sum of stage-1 costs |
| translate / gap $`(a \to b, \ell)`$ | end of a, start of b | same camera, next frame / hidden for up to $`K_{\mathrm{gap}}`$ = 1 s | 3D motion NLL (bump noise for gaps), gap prior |
| enter / leave | start / end | ledger fruit enters or leaves a camera's view (in W, enter is the handoff) | M2 visibility transitions, URDF arm mask |
| birth | start | new fruit not in the ledger, WRIST_ONLY | $`-\ln(\lambda_{\mathrm{new}}/\lambda_{\mathrm{clut}})`$ once per newborn chain, $`\lambda_{\mathrm{new}}`$ from the M7 occupancy prior |
| death-pick / death-drop | end | fruit enters the gripper portal / falls (G must confirm) | gripper signal / G evidence |
| fp; death-fp (retraction) | whole tracklet; a ledger ID | clutter; an entry that was never a fruit | $`-\ln(\lambda_{\mathrm{fp}}/\lambda_{\mathrm{clut}})`$ once per fp tracklet, $`\lambda_{\mathrm{fp}}`$ from detector score statistics; expected-but-missing wrist views |
| carry-in, carry-out | window edges | continues from or into the frozen part | 0 |

<details>
<summary>ILP formulation, constraints AC1-AC6 and cost terms</summary>

Variables: $`u_{\varphi\ell} \in \{0,1\}`$ (label), $`x_h \in \{0,1\}`$ (event and link hypotheses), $`x^{\mathrm{ret}}_\ell \in \{0,1\}`$ (ledger ID retracted), $`x^{\mathrm{reopen}}_\ell \in \{0,1\}`$ (a committed death of $`\ell`$ reopened, cost $`c_{\mathrm{reopen}}`$ tuned on val with planted wrong-commit sequences), $`\zeta^{\pm}_p \ge 0`$ (portal slack, penalized by a large $`c_{\mathrm{slack}}`$ and raised as a flag). Labels $`\ell \in \mathcal L(\varphi)`$: gated ledger IDs, newborn placeholders $`\mathrm{new}_1, \dots, \mathrm{new}_{K_{\mathrm{new}}}`$, and fp.

$`\displaystyle \min\ \sum_{\varphi}\sum_{\ell\in\mathcal L(\varphi)} c_{\varphi\ell}\,u_{\varphi\ell} + \sum_{h} c_h\,x_h + \sum_{\ell} c^{\mathrm{ret}}_{\ell}\,x^{\mathrm{ret}}_\ell + c_{\mathrm{reopen}}\sum_{\ell} x^{\mathrm{reopen}}_\ell + c_{\mathrm{slack}}\sum_{p}\left(\zeta_p^{+}+\zeta_p^{-}\right)`$

$`\displaystyle \begin{aligned} &\textstyle\sum_{\ell} u_{\varphi\ell} = 1 && \text{AC1 one label per tracklet}\\ &\textstyle\sum_{h\in\mathcal H^{\mathrm{start}}(\varphi,\ell)} x_h = u_{\varphi\ell} = \sum_{h\in\mathcal H^{\mathrm{end}}(\varphi,\ell)} x_h \quad (\ell\neq\mathrm{fp}) && \text{AC2 start and end explained once}\\ &\textstyle\sum_{\varphi\in\mathcal T_c(t)} u_{\varphi\ell} \le 1 \quad \forall\,c\in\{G,W\},\ t,\ \ell\neq\mathrm{fp} && \text{AC3 once per camera per time}\\ &\textstyle\sum_{(\varphi,\ell)\in p} x_{\mathrm{pick}(\varphi,\ell)} - n^{\mathrm{grip}}_p = \zeta_p^{+} - \zeta_p^{-} && \text{AC4 gripper portal}\\ &\textstyle x^{\mathrm{ret}}_\ell + \sum_{\varphi}\left(x_{\mathrm{pick}(\varphi,\ell)} + x_{\mathrm{drop}(\varphi,\ell)}\right) \le 1,\quad x^{\mathrm{ret}}_\ell + u_{\varphi\ell} \le 1\ \ \forall\,\varphi && \text{AC5 one death}\\ &x_h + u_{\varphi'\ell} \le 1 \quad \forall\,h\in\mathcal D(\ell),\ \varphi' : t^{\mathrm{start}}_{\varphi'} > t_h + \epsilon_p && \text{AC5 nothing after death}\\ &u_{\varphi\ell} = \bar u_{\varphi\ell},\ x_h = \bar x_h,\ x^{\mathrm{ret}}_\ell = \bar x^{\mathrm{ret}}_\ell \quad \text{for committed decisions, except those released below} && \text{AC6 commitments} \end{aligned}`$

AC3 lets one G and one W tracklet share a label at the same time (same fruit, two cameras) but forbids two tracklets of one camera on one fruit. Births use placeholder IDs $`\mathrm{new}_1, \dots, \mathrm{new}_{K_{\mathrm{new}}}`$ ($`K_{\mathrm{new}}`$ = number of unexplained tracklet starts in the window; ordering constraints break symmetry), so AC3 applies to each newborn identity; fp is the only class exempt from AC3, and the same placeholders appear in $`\mathcal L(\varphi^{\star})`$ for $`p_{\mathrm{wrong}}`$. $`\mathcal D(\ell)`$ holds the death hypotheses of $`\ell`$ (pick, drop) at times $`t_h`$. $`x^{\mathrm{reopen}}_\ell = 1`$ releases $`\ell`$'s committed death and the committed label of its picked tracklet from AC6 (for those, the equalities become $`x_h \ge \bar x_h - x^{\mathrm{reopen}}_\ell`$ and $`u_{\varphi\ell} \ge \bar u_{\varphi\ell} - x^{\mathrm{reopen}}_\ell`$). With the reopen variable, AC5 turns a wrong commit into a visible relabel: if the "picked" fruit is still seen on the plant, the solver either reopens $`\ell`$ and relabels the picked tracklet (logged as an FM5 event with provenance) or explains the sighting as a birth, whichever is cheaper. Labels in the target's twin cluster are not committed before the verify gate (commit policy below).

**Cost terms (planned).** Every stage-2 term is a log-likelihood ratio against the stage-1 reference ("missed, and new fruit or clutter" at density $`\lambda_{\mathrm{clut}}`$). $`\lambda_{\mathrm{clut}} = \lambda_{\mathrm{new}} + \lambda_{\mathrm{fp}}`$ (both per px²): $`\lambda_{\mathrm{new}}`$ is the M7 occupancy prior projected into W and $`\lambda_{\mathrm{fp}}`$ comes from detector false-positive statistics. The per-frame label costs of new and fp are 0; each newborn chain pays $`-\ln(\lambda_{\mathrm{new}}/\lambda_{\mathrm{clut}})`$ once at its birth and each fp tracklet pays $`-\ln(\lambda_{\mathrm{fp}}/\lambda_{\mathrm{clut}})`$ once, so the new-or-clutter prior is not counted twice. *Correlation discount:* the label cost is multiplied by $`w_\varphi = N_{\mathrm{eff}}/\lvert\varphi\rvert`$ with $`N_{\mathrm{eff}}(n) = n/\big(1+2\sum_{k=1}^{n-1}(1-k/n)\,a_k\big)`$ and $`a_k`$ the lag-k autocorrelation of normalized projection residuals: calibration, FK and depth errors persist, so independent sums would make $`p_{\mathrm{wrong}}`$ overconfident. *Out-of-gate frames:* a capped penalty instead of $`+\infty`$, so one bad frame does not veto a label. *Motion NLL:* residual between tracklet ends in G with $`\Sigma_a + \Sigma_b + k\,Q_{\mathrm{bump}}`$, plus a plant-volume normalizer. *Gap prior:* geometric, $`P_{\mathrm{gap}}(k) = (1-q_{\mathrm{gap}})\,q_{\mathrm{gap}}^{k-1}`$, fitted to M1 occlusion durations. *Enter / leave:* $`P_{\mathrm{enter}} = \epsilon + p^{\mathrm{vis}}(t_s)\big(1 - p^{\mathrm{vis}}(t_s - 1)\big)`$ and its mirror, cheap where M2 predicts a view change and expensive in mid-view. *Defaults:* window 1.5 s; re-solve 5-10 Hz; commit lag $`L_c`$ = 0.4 s; birth confirmation $`L_{\mathrm{birth}}`$ = 0.5 s; $`K_{\mathrm{gap}}`$ = 1.0 s; gate $`\chi^2_m(0.997)`$, $`m`$ = 2 (RGB) or 3 (RGB-D); switch hysteresis $`c_{\mathrm{sw}}`$ = 2 nats; portal tolerance $`\epsilon_p`$ = 0.5 s; budget 50 ms.

</details>

**Solver (ADR-047).** Gating leaves 1-4 labels per tracklet, so a window has $`10^2`$-$`10^3`$ binaries. [HiGHS](https://github.com/ERGO-Code/HiGHS) solves the LP relaxation first (if integral, the solve ends at the root); OR-Tools CP-SAT with hints is the alternative. Warm starts on the window overlap, twin-cluster decomposition (target component first), and a 50 ms asynchronous budget: the per-frame loop never waits. On timeout the best incumbent is used (status FEASIBLE), else a greedy fallback (FALLBACK); M6 acts irreversibly only on OPTIMAL solutions. Sizing (est., from a small unreleased toy script, indicative only until M5-A5): 30-60-frame windows with 30 entries gave 0.6k-0.9k binaries, HiGHS medians of about 16-27 ms on one 2.1 GHz vCPU, and integral LP relaxations in every sampled window.

**Online commit policy (ADR-048).** Stage-1 labels drive the servo between solves. Window decisions commit when older than $`L_c`$ or leaving the window; new WRIST_ONLY IDs are minted after $`L_{\mathrm{birth}}`$; the target label is committed at gripper close, after the M6 verify gate; death-pick needs the gripper event and the wrist seeing the fruit leave the plant; retractions need W to have looked where the entry should be visible. Moving the target label to another tracklet must lower the window cost by more than $`c_{\mathrm{sw}}`$ (no flip-flopping between twins; every switch logged). A FALLBACK solve commits nothing new. Labels of tracklets whose gated label set intersects $`\mathcal L(\varphi^{\star})`$ (the target's twin cluster), including $`\varphi^{\star}`$ itself, are not committed before the M6 verify gate, and the min-marginals $`m(\ell)`$ for $`p_{\mathrm{wrong}}`$ are computed with AC6 relaxed for that cluster; otherwise a competitor's committed label would make the swap hypothesis infeasible and drive $`p_{\mathrm{wrong}}`$ toward 0. RAL and HS@1 score what the servo used at each instant; committed output is scored with CVIDF1, HOTA and AssA (§8).

### M6 Target filter, verify-before-act, write-back

**(a) Target filter and re-acquisition.** The target's 3D position is fused from G and W in information form, with a random-walk term for bumps. The wrist term dominates once it carries more information (expected inside about 30 cm given the depth-vs-range numbers in §1; measured in M0), so there is no hand-tuned distance switch (B8 is the switching baseline, B9 the two-view EKF). The final approach is expressed in frame $`E`$, where the wrist measurement arrives through $`X`$ alone, so FK and $`Y`$ bias cancel for the term that matters near contact. Persistent calibration, FK and depth biases are kept as a covariance floor, so repeated G frames do not over-tighten the estimate. When the target's wrist tracklet ends, the servo slows and holds the approach axis; after $`T_{\mathrm{reacq}}`$ = 2 s (the RAL failure threshold) M6 triggers a look, which counts toward $`K_{\mathrm{look}}`$.

**(b) $`p_{\mathrm{wrong}}`$ from min-marginals (ADR-049).** For the servoed tracklet $`\varphi^{\star}`$, M5 re-solves the window with each candidate label forced:

```math
m(\ell) = \min J \ \ \text{s.t. AC1-AC6},\ u_{\varphi^{\star}\ell} = 1, \qquad
p_{\mathrm{wrong}} = \frac{\sum_{\ell\neq i^{\star}} e^{-(m(\ell)-b_0)/T_c}}{e^{-m(i^{\star})/T_c} + \sum_{\ell\neq i^{\star}} e^{-(m(\ell)-b_0)/T_c}}
```

with $`\ell`$ ranging over $`\mathcal L(\varphi^{\star})`$ (ledger IDs, newborn placeholders, fp) and AC6 relaxed for the target's twin cluster (M5 commit policy). With two labels this reduces to $`p_{\mathrm{wrong}} = 1/\big(1+e^{(\Delta-b_0)/T_c}\big)`$, $`\Delta = \min_{\ell\neq i^{\star}} m(\ell) - m(i^{\star})`$. For two twins one re-solve (forbid the current assignment) suffices; warm-started LP re-solves took about 1 ms in the toy script (est.). If the LP relaxation is integral, LP min-marginals of the alternatives are lower bounds, so $`\Delta`$ can only shrink and $`p_{\mathrm{wrong}}`$ only grow (the safe side); $`T_c`$ and $`b_0`$ are fitted and deployed with the same (LP or ILP) min-marginals. Lineage: min-marginals as uncertainty ([Kohli and Torr](https://ora.ox.ac.uk/objects/uuid:26452a16-6478-4191-a1db-3aeed392488e)), turned into calibrated marginals by maximum-likelihood training ([Tarlow and Adams, CVPR 2012](https://lips.cs.princeton.edu/bibliography/tarlow2012revisiting/)). $`T_c`$ and $`b_0`$ are fitted by NLL ([Guo et al. 2017](https://arxiv.org/abs/1706.04599)) with layout cross-fitting (§7), on a calibration set stratified like the evaluation population (or importance-weighted to it), because $`b_0`$ acts as a prior log-odds; reliability is reported separately inside and outside $`\mathcal{F}`$. Real wrong-target events are rare (a few dozen in all of `lab_v1` at a 1-3 % WTR, est.), so they are pooled across folds and reported with CIs; `synthetic_v1` and real replays with injected calibration drift may add events, labelled as such (ADR-065). Baselines are per-frame Murty k-best ([Murty 1968](https://doi.org/10.1287/opre.16.3.682)), Sinkhorn marginals, uncalibrated $`\Delta`$ and M4a alone.

**(c) Verify before the irreversible action (ADR-050, ADR-051, ADR-066).** Charter form: act iff $`p_{\mathrm{wrong}}(i^{\star})\,C_{\mathrm{harm}}(i^{\star}) \le c_{\mathrm{look}}`$; otherwise look again (at most $`K_{\mathrm{look}}`$ = 2) or abstain. Deployed form, still myopic: with $`p = p_{\mathrm{wrong}}(i^{\star})`$, an abstention cost $`C_{\mathrm{abs}}`$ (seconds-equivalent of a deferral, pre-registered with the harm table) and $`P(p' \mid p)`$, the distribution of the next look's $`p_{\mathrm{wrong}}`$ measured from the recorded look-again segments, look iff $`c_{\mathrm{look}} + \mathrm E[\min(p'C_{\mathrm{harm}}, C_{\mathrm{abs}}) \mid p] < \min(p\,C_{\mathrm{harm}}, C_{\mathrm{abs}})`$; otherwise, and always after $`K_{\mathrm{look}}`$ looks, act iff $`p\,C_{\mathrm{harm}} \le C_{\mathrm{abs}}`$, else abstain. The charter form is the special case of looks that always resolve identity, $`C_{\mathrm{abs}} = \infty`$ before $`K_{\mathrm{look}}`$ and $`C_{\mathrm{abs}} = c_{\mathrm{look}}`$ at $`K_{\mathrm{look}}`$; it is kept as an ablation. Either form is evaluated only when the latest solve is OPTIMAL and no alarm is active. The harm of a wrong action is set by the fruit that would actually be cut, so

```math
C_{\mathrm{harm}}(i^{\star}) = c_{\mathrm{ledger}} + \sum_{k\neq i^{\star}} w_k\, C_k, \qquad w_k = \frac{e^{-m(k)/T_c}}{\sum_{\ell\neq i^{\star}} e^{-m(\ell)/T_c}}
```

Planned $`C_k`$ by attribute of the fruit actually cut (pre-registered before G2): 0 for a ripe, pickable, unflagged fruit (a benign swap); $`3\,T_{\mathrm{cyc}}`$ for an unripe fruit or a defect or disease visible only from G; $`10\,T_{\mathrm{cyc}}`$ for a do-not-pick or phenotyping tag or a blocked path (collision or neighbour-knock risk); $`5\,T_{\mathrm{cyc}}`$ for a newborn or fp label (not a known fruit); every non-zero class is a harmful swap. $`c_{\mathrm{ledger}}`$ is one extra G re-scan (est. 1-2 s) and $`c_{\mathrm{look}}`$ the measured mean time of one extra look (est. 1-3 s on the SO-101). The look pose is chosen among 10-20 IK-feasible candidate wrist poses 15-25 cm from the target, sampled on the arm's reachable set: elevations along the arc in the arm's vertical plane, plus off-centre framings (target up to about 30 deg off the optical axis) for small azimuth changes (filtered by IK, collisions and the blur envelope). Among them it maximizes the visibility-weighted Bhattacharyya distance between the predicted wrist measurements of the target and its strongest competitor, minus a time penalty. On the 5-DOF SO-101 the approach axis stays in the vertical plane through the base, so look-again cannot reach the G viewing direction; RQ6 is evaluated under this limit. An abstained fruit stays in the ledger with a deferred flag and is retried after other picks (removing a neighbour can remove the ambiguity). Lineage: risk-coverage trade-off of [selective prediction](https://arxiv.org/abs/1705.08500).

**(d) Write-back with count conservation (ADR-054).** The baseline is HarvestPoint-ACT's re-rank after each attempt (B4).

| Step | Trigger | Action | Check |
|---|---|---|---|
| WB1 retire | gripper acquisition and W sees the fruit leave the plant | TARGETED → PICKED, then RETIRED when the bin portal registers it | bin count rises within $`T_{\mathrm{bin}}`$, else WB5 |
| WB2 re-associate | arm clears the G view (URDF mask) | window ILP re-run for fruit within 2 diameters, covariance inflated, gap hypotheses spanning the pick | NIS of neighbours within the χ² bound |
| WB3 revealed fruit | G detections unmatched after WB2 | G-born birth, or WRIST_ONLY upgraded once G sees it | births confirmed after $`L_{\mathrm{birth}}`$ |
| WB4 conservation | after WB1-WB3 | evaluate $`N^{\mathrm{det}}_{p} = N^{\mathrm{ledger}}_{p} + N^{\mathrm{picked}}_{p} + N^{\mathrm{dropped}}_{p}`$ | mismatch raises FM7 |
| WB5 discrepancy | FM7 | G searches below the target, table and bin; found → DROPPED; else plant ledger marked stale and re-scanned | flag cleared or escalated |

### M7 W2G label engine

Scripted arm sweeps let the wrist camera label the full extent, size and ripeness of fruit that G sees only partially; labels are weighted by the propagated M2 uncertainty, and cross-view inconsistencies feed an active-label queue (RQ4). Fully hidden fruit are never detector labels; they only feed the occupancy prior that M5 uses for birth costs. Comparators: SAM 3 zero-shot (licence permitting), SAM 3 + geometry, multi-view pseudo-label self-training ([MCSSL](https://arxiv.org/abs/2102.03442)-style), fully supervised. M7 starts after G3, or after G1 under NO-GO, where it may become an earlier stand-alone paper (A1, §15).

### M8 Online calibration (stretch)

EM over the association and $`X`$, $`\delta_W`$ under injected drift (hand-eye 1-5 deg and 5-20 mm, latency 0-150 ms), recovering from FM1 without a ChArUco session. [MEMS-HEC](https://arxiv.org/abs/2612.06050) is the closest comparison. Cut first after the could-priority baselines (§11).

### Failure modes and safeguards

Signals are computed every frame; FM IDs name runtime failure modes (project risks use R IDs, §14).

| ID | Failure mode | Detection signal | Automatic response | Escalation |
|---|---|---|---|---|
| FM1 | calibration drift (G bumped, wrist mount loose) | windowed NIS above the χ² bound; common-mode residual of all matched fruit | inflate $`\Sigma_X`$, $`\Sigma_Y`$, widen gates; block irreversible actions | re-run ChArUco calibration; M8 |
| FM2 | latency spike or frame drop | timestamp gap > 2x nominal; offset outside the measured $`\delta`$ distribution; NIS growing with speed | down-weight frames (inflate $`\sigma_\delta`$); slow down; hold if a gap > 200 ms | check USB; re-measure $`\delta`$ |
| FM3 | both twins occluded | $`p^{\mathrm{vis}}`$ of target and competitor low in both cameras | predict with growing covariance; commit nothing; seek a separating view | abstain after $`K_{\mathrm{look}}`$ looks or $`T_{\mathrm{reacq}}`$ |
| FM4 | wrist blur | blur score outside the envelope | lower $`P_D`$, inflate $`R_j`$, cut tracklets, slow down | log the envelope cell |
| FM5 | wrong commit | intended fruit still on the plant after the pick (AC5 with the reopen variable relabels it), or the gripper close-up contradicts the ledger | relabel with provenance, never silently; log a WTR event with its harm class | tighten the gate; review the window |
| FM6 | solver timeout or infeasible window | wall time > 50 ms; non-OPTIMAL status; portal slack used | FEASIBLE incumbent or FALLBACK; the verify gate becomes a look or an abstention | shorten the window; keep the instance |
| FM7 | conservation violation | slack ≠ 0; count equation fails after write-back; bin mismatch | discrepancy flag; G drop search (WB5) | full re-scan; plant ledger marked stale |
| FM8 | detector false positives or misses | many short W-only tracklets; unconfirmed births | IDs minted only after $`L_{\mathrm{birth}}`$; fp retirements | frames to the M7 active-label queue |
| FM9 | neighbour bumped | several G entries move together; NIS spikes | gap hypotheses with bump covariance; WB2 | re-scan the cluster |
| FM10 | target flip-flop between twins | > 2 target-label switches per second | hysteresis $`c_{\mathrm{sw}}`$; trigger a look | abstain |
| FM11 | FK error spike (backlash, stall, cable drag) | commanded vs measured joint error; residuals correlated with joint motion | inflate $`\Sigma_q`$; slow down | re-measure the FK map; Lite 6 path |

**Invariants** (enforced in code, tested by M5-A3 and M6-A3): no irreversible action unless the latest solve is OPTIMAL, and none while FM1 or FM2 is active or a conservation discrepancy is open for that plant; committed decisions are never rewritten silently (corrections are new events with provenance); a dead ID never reappears silently (a reopen is an FM5 event with provenance); every ID that leaves the plant passes a portal or raises FM7; perception never overrides the stop-and-retract safety layer (§17). Fault injection (planned): rotate $`X`$ by 2 deg or shift $`Y`$ by 10 mm mid-sequence (FM1 within 1 s, no irreversible action until recovery), drop frames for 150 ms (nothing committed on them), force a 1 ms solver budget (fallbacks satisfy AC1-AC6, zero irreversible actions), remove the fruit from the gripper before the bin (FM7 within $`T_{\mathrm{bin}}`$ in ≥ 95 %), cover both twins with a leaf (no commitment while covered).

<details>
<summary>Module acceptance tests (definition of done for M1-M6; all planned)</summary>

| Module | Tests and pass criteria |
|---|---|
| M1 | **A1** detection recall on held-out layouts by range and visible fraction: ≥ 0.90 at 1.0 m for visible fraction ≥ 0.5, all bins reported; **A2** 3D centre error against FK-free GT, median and P90 per range; **A3** mean NEES of ledger entries (≥ 100 held-out fruit; NEES with $`\Sigma_i + \Sigma^{\mathrm{gt}}`$, §8) passes the cluster-robust rule of M2 (CI contains 3, half-width ≤ 0.75); **A4** scripted arm sweeps: no entry deleted, ≥ 99 % keep their ID; **A5** 0 false births from arm, gripper or held fruit in ≥ 100 sweeps; **A6** count conservation after every scripted pick holds or an alarm fires, 0 silent violations; **A7** runtime within budget |
| M2 | **A1** analytic Jacobians vs autodiff and central differences, relative error ≤ 1e-6; **A2** mean NIS ($`\chi^2_m`$, $`m`$ = 2 or 3) on held-out events passes the cluster-robust rule, static-arm and moving-arm subsets separately; **A3** gate rejection rate of true pairs between $`0.5\alpha`$ and $`2\alpha`$ at $`\alpha`$ = 0.05 on ≥ 1,000 true pairs thinned to one per event and phase; the rate at $`\alpha`$ = 0.003 is reported; **A4** reliability of $`p^{\mathrm{vis}}`$, ECE ≤ 0.05; **A5** entries with $`\eta > \eta_{\max}`$: UT inside the NIS band, first order reported; **A6** runtime |
| M3 | **A1** ego-motion prediction on static plants: mean NIS inside the band per speed bin in the envelope; **A2** fewer wrist ID switches than B7 on the same clips (paired test at 5 %) and no target switch in ≥ 95 % of approaches; **A3** target mask available in ≥ 95 % of frames; **A4** wrist-only 3D error per range for D405 and RGB-only, 95 % ellipsoid coverage within 5 points; **A5** close-range centre bias ≤ 1 px at 6-30 cm on renders; **A6** runtime |
| M4a, M4b | **M4a-A1** lower held-out NLL than the analytic covariance (paired-bootstrap CI excluding 0); **M4a-A2** after σ scaling, mean NEES passes the cluster-robust rule of M2 and coverage at 0.5 / 0.9 / 0.99 is within 5 points; **M4a-A3** M2-A2 still passes with the learned Σ; **M4b-A1** higher AUROC and TAR at FAR = 1 % than B6; **M4b-A2** ECE (adaptive bins) of the Platt posterior $`\sigma(a_P\,\mathrm{sim}_{ij} + b_P)`$ on held-out pairs ≤ 0.05, with a calibration slope in [0.8, 1.25]; **M4b-A3** lower WTR in the RQ1 failure region than geometry alone (McNemar on paired approaches) |
| M5 | **A1** ILP equals brute force on 1,000 random small windows; **A2** a one-frame window with zero event costs returns the stage-1 assignment; **A3** AC1-AC6 hold on every solution, fallback included; **A4** ≥ 99 % of W tracklets correctly labelled in the easy synthetic regime, never > 0.5 points below stage 1 alone in any cell; **A5** at 40 entries, 15 in view, 60-frame window, one core: stage-1 P95 < 1 ms, stage-2 P95 < 50 ms, non-OPTIMAL < 1 %; **A6** deterministic replay gives identical committed IDs |
| M6 | **A1** target-filter NEES inside the 95 % interval on synthetic approaches; **A2** $`p_{\mathrm{wrong}}`$ calibration: $`T_c`$ and $`b_0`$ fitted on `synthetic_v1` plus real cross-fitted events (pre-verify commits and recorded look-again segments count as events), stratified like the evaluation population; on synthetic data ECE (adaptive bins) ≤ 0.03 and calibration slope in [0.8, 1.25]; on real held-out events, Brier skill score against the base-rate predictor > 0 with the CI excluding 0, calibration slope with a 95 % CI containing 1, and the observed error rate among events with $`p_{\mathrm{wrong}} \ge \lambda`$ inside its predicted 95 % interval; AUROC (minimum pre-registered at `prereg/v1-analysis`), adaptive-bin ECE (≥ 10 positives per bin) and the number of wrong-target events reported with CIs; the slope bound [0.8, 1.25] and an absolute gap between mean $`p_{\mathrm{wrong}}`$ and the observed rate of ≤ 0.25 × the observed rate are gated on real data only once ≥ 100 real wrong-target events exist; **A3** raising any $`C_k`$ never makes acting more likely, at most $`K_{\mathrm{look}}`$ looks, no irreversible action on a non-OPTIMAL solve or with an alarm (100 %); **A4** conservation holds or a flag is raised in 100 % of scripted sequences, planted drops (including targets knocked off during the approach, TARGETED → DROPPED) flagged within $`T_{\mathrm{bin}}`$ in ≥ 95 %; **A5** M5 + M6 overhead P95 ≤ 15 ms per frame, verify gate P95 ≤ 100 ms; **A6** the chosen look pose raises the confusable pair's separation in ≥ 95 % of simulated looks; **A7** in a scripted twin swap after 1 s, $`p_{\mathrm{wrong}}`$ stays at or above its value computed without commitments |

IDs are written M1-A3, M5-A1 and so on in gates and work packages.

</details>

## 7. HandoffBench: dataset and ground truth

Status: planned. No data have been recorded; every size below is a design target, not a count. HandoffBench asks two questions: does the identity that G holds for a fruit survive the handoff to W when look-alikes sit close together, and does the ledger stay correct after picks? Ground truth (GT) never uses joint readings, FK, $`X`$, $`Y`$, $`\delta`$ or any method output; otherwise a kinematic prior would be scored against labels built from the same kinematics.

| Version | Content | Planned size | Used for |
|---|---|---|---|
| `v0_pilot` | artificial twins marked with fiducials, approach-only | 20 approaches | G0 real-data check |
| `lab_v0` | mock-ups AS, AT and a few RS; D = 0.6 / 1.0 / 1.5 m; 2 leaf levels; 1 lighting | about 60 sequences, about 400 target events | G1: GT validation, annotator agreement, NEES and NIS calibration, freezing the focus cells |
| `lab_v1` | split-plot design below | about 240 sequences x 8-10 target events (up to about 300 sequences if needed to reach ≥ 1,400 paired scored events in $`\mathcal{F}`$, §8) | G2, G3; RQ1-RQ6 |
| `field_v1` | one season, 30-40 plants, handheld approach clips, tier-C GT | about 100 clips | out-of-distribution test; field distributions |
| `synthetic_v1` | [Helios](https://github.com/PlantSimulationLab/Helios) via [PyHelios](https://github.com/PlantSimulationLab/PyHelios): one fixed G, a posed W per frame, approach-only | about 2,000 paired sequences | RQ1 map at scale, pre-training, ablations |
| `plate_v1` | second testbed, only after GO or GO-marginal and after PUB1 is submitted | about 40 sequences x 8 events | G3 generality table |

Mock-ups: AS is an artificial strawberry on clips or magnets (repeatable harvests), AT an artificial cherry-tomato truss, RS a potted real strawberry. A *sequence* is one continuous recording (one LeRobot episode) on one layout; a *target event* is one attempt at one target inside it: selection, handoff, then act or abstain. "About 240 sequences" means 240 episodes, because 240 single events would be far below what the power analysis needs (§8). Helios is used because it has strawberry and tomato plant builders, re-posable cameras, depth output and per-object label maps that give exact cross-view IDs; [AgML](https://github.com/Project-AgML/AgML) is the fallback front end, and label consistency and render time are checked in week 1.

| `lab_v1` factor | Levels (planned) | Plot |
|---|---|---|
| Mock-up x G distance $`D`$ x leaf occlusion x lighting | AS, AT, RS x 0.6, 1.0, 1.5 m (drives $`\sigma^{G}_{z}`$) x low, high x diffuse, directional | whole (36 cells) |
| Wrist sensor | D405 RGB-D everywhere; RGB-only emulated by dropping D405 depth on every focus sequence (paired); the 32x32 UVC only in a blocked subset of about 20 % of focus sequences, swapped in with a fresh $`X`$ calibration per swap, never co-mounted | whole (subset) |
| Twin spacing $`\rho`$; harmful neighbour | about 1.0, 1.25, 1.5, 2.0, 3.0; present or absent (planted do-not-pick attribute, $`C_f > 0`$) | sub |
| Approach speed; approach angle (3D angle between the W viewing ray at handoff and the G optical axis, §5) | 0.05, 0.10, 0.20 m/s (final values after M0.6); 40-80 deg, recorded | sub |
| Density | fruit per layout and per cluster, recorded | layout |

Allocation: each of the 36 whole-plot cells gets at least 2 sequences (about 72); the other about 168 go to *focus cells*, frozen at G1 from `lab_v0` and the RQ1 map: cells whose measured $`\sigma^{G}_{z}`$ is 20-30 mm ($`\mathcal{R}`$) or where the map predicts a best-geometric WTR ≥ τ for some $`\rho \le 2`$ ($`\mathcal{F}`$). $`\mathcal{F}`$ itself is defined per event (§8). About 9 of 10 focus events have $`\rho \le 2`$. The target is at least 1,400 paired scored events in $`\mathcal{F}`$ (out of fold, outside val, from ≥ 20 layouts; §8); since val events are not scored and not every focus event falls in $`\mathcal{F}`$, focus cells get more sequences (up to about 300 sequences in total, est.) before any new cell opens if the projection from `lab_v0` and the first `lab_v1` weeks falls short. Recorded approaches aim at the G-only ledger estimate, not at GT, so the wrist viewpoint carries the real global error; every method is replayed on the same recordings, which makes comparisons paired.

<details>
<summary>Release layout and prediction format (planned)</summary>

The release timeline is the 30 Hz W frame grid of §5 (G frames attach by nearest offset-corrected timestamp, $`q`$ is interpolated). Canonical depth is the sidecar PNG in raw device units (ADR-031).

```text
handoffbench/                     one Hugging Face dataset repo: README (datasheet), splits.json, sequences.csv
  lab_v0/  lab_v1/  field_v1/  synthetic_v1/  plate_v1/     each a LeRobotDataset v3.0 root
    meta/  data/  videos/         q, action, timestamps; G and W RGB as MP4; float32 depth for browsing
    handoff/episode-000000/       sidecar per sequence:
      depth_global/  depth_wrist/ 16-bit PNG, raw device units
      calib.json  timing.parquet  K, distortion, X, Y, covariances, delta, sigma_delta, depth_scale_m, URDF sha256
      gt_fruit.parquet  gt_wrist_pose.parquet  gt_vis.parquet   frame G, metres; V2 pose; visible fraction per camera
      gt/global.txt  gt/wrist.txt  masks/    MOTChallenge rows (id = fruit_id) and RLE masks
      gt_cams/                    V1 and V2 video, train and val only, never a method input
      fruit_attrs.json  events.json  leak_masks/  annot_qc.json
predictions/<method>/<split>/<sequence>/
  wrist_tracks.txt  global_tracks.txt      MOTChallenge rows, id = ledger id
  ledger.parquet  target.parquet           1 Hz ledger (state, mu, Sigma); per W frame committed_id, x_hat, p_wrong, decision
  runtime.json                             hardware, latency P50 / P95 / P99, code hash, causal flag, schema_version
```

</details>

**Splits** (by layout, ADR-015). Train and val: about 60 % and 15 % of the about 60 physical layouts, stratified by mock-up and $`D`$; val is the only data used for tuning, for every method. Test: about 25 % of layouts, with at least 3 unseen real pots and a physically separate batch of artificial fruit; GT is withheld until PUB1 is accepted and prediction files are scored by the maintainers. The confirmatory tests P1-P6 score only events from layouts never used to train or tune any compared component (ADR-060): learned components (detectors, M4a, M4b, $`T_c`$ and $`b_0`$) are cross-fitted by layout in 4 folds within the train split, test layouts are scored by components trained on the whole train split, and the non-learned settings are frozen on `lab_v0` and val. Every `lab_v1` focus event outside val is thus scored out of fold, test GT is used only for scoring, and the scored set must hold ≥ 1,400 paired scored events in $`\mathcal{F}`$ from ≥ 20 layouts. Test-only scoring would need about 4x more focus events. `field_v1` and `synthetic_v1` (with its own split) are out-of-distribution tests only; synthetic data never enter the real test set.

### Ground truth

Two static GT cameras, calibrated to frame G with one shared ChArUco board and no robot motion: **V1** behind the plant, facing the plant's hidden side (optical axis roughly opposite to G's), and **V2** overhead.

| GT quantity | Source | Acceptance target |
|---|---|---|
| Fruit identity | unique marker on each fruit's hidden side, read by V1 | decode rate ≥ 99 % per survey |
| Fruit 3D centre | V1 marker pose plus a fixed marker-to-centre offset per fruit model | ≤ 2 mm RMS on a 3D-printed jig; end-to-end $`\Sigma^{\mathrm{gt}}`$ measured (jig fruit placed in the workspace and surveyed through V1 and $`{}^{G}T_{V1}`$ against an independent reference), never assumed |
| Wrist pose | V2 (global shutter, within 0.6 m) tracks a multi-tag marker plate P on the wrist bracket; cross-checked by board PnP at static poses; $`{}^{G}T_{V2}`$ from board placements not used in the M0.3 BA | ≤ 0.7 mm and ≤ 0.1 deg (a third of the $`X`$ half-widths); if not reached, $`\Sigma_{\mathrm{GT}}`$ is measured at static poses against board PnP and $`\operatorname{Cov}(\mathbf e) - \Sigma_{\mathrm{GT}}`$ is reported |
| Time alignment | V1 and V2 stamped at mid-exposure on the host clock like G and W; V2 at ≥ 60 Hz with exposure ≤ 2 ms; V2 offset fitted by motion correlation of its plate-P track against W anchor-board PnP (FK-free); the LED box of M0.4-d as a coarse check | ≤ 2 ms (95 % CI half-width) for G, W and V2; ≤ 1 frame for V1 (static fruit and event times only); frames where speed × timing σ > 0.5 mm are `gt_uncertain` for pose-dependent GT |
| Masks, cross-view IDs, events | GT models rendered through GT poses, SAM 2 masks, Hungarian matching, human verification; V1 surveys (the gripper log only for audits) | Cohen's κ ≥ 0.90 on IDs; median mask IoU ≥ 0.85 |

```math
{}^{G}T_{W}^{\mathrm{gt}}(t) = {}^{G}T_{V2}\,{}^{V2}T_{P}(t)\,{}^{P}T_{W}, \qquad \mathbf x^{\mathrm{gt}}_{f} = {}^{G}T_{V1}\,{}^{V1}T_{\mathrm{tag}(f)}\,\mathbf o_{m(f)}, \qquad \mathbf e(t) = \log\!\Big(\big(Y\,{}^{B}T_{E}\big(q(t-\delta_W)\big)\,X\big)^{-1}\,{}^{G}T_{W}^{\mathrm{gt}}(t)\Big)^{\vee}
```

$`{}^{P}T_{W}`$ is calibrated once with the arm still (W and V2 see a static board, averaged over ≥ 10 poses) and $`\mathbf o_m`$ is the marker-to-centre offset of fruit model $`m`$, measured on a jig. V1 needs about 1080p at ≤ 0.5 m so an 8-10 mm tag spans ≥ 20 px (est.); a second overhead camera is added if V2 misses its target. The residual $`\mathbf e(t)`$ (with $`{}^{G}T_{W}^{\mathrm{gt}} = Y\,{}^{B}T_{E}\,X\,\mathrm{Exp}(\mathbf e)`$, the M0.5 convention) is the measured end-to-end projection error that cross-checks the M0.5 error map from G1 on (G0 uses static board-PnP residuals); moving-arm residuals are used only where timing error × wrist speed < 0.5 mm, otherwise $`\mathbf e(t)`$ comes from static stops; if V2 cannot meet 2 ms, wrist-pose GT and $`\mathbf e(t)`$ are static-only. $`X`$ and $`Y`$ are fitted on 60 % of the calibration poses and residuals reported on the other 40 %.

<details>
<summary>Labelling procedure, leakage control and GT tiers</summary>

**Procedure.** V1 surveys before each approach and after each pick (in v0 it also tracks at 30 Hz). After a pick, a fruit that moved > 3 mm is flagged as displaced; > 10 mm or a drop is collateral damage for WTR_harm; between first contact and the next survey poses are `gt_uncertain` (excluded from 3D metrics, IDs still labelled). Each fruit's amodal ellipsoid is projected through the GT pose and z-buffered against depth and the other fruit, giving a visible mask and visible fraction $`\nu`$; projected boxes seed SAM 2, masks are matched by Hungarian assignment on IoU, and IoU < 0.5 or conflicts go to a human. Every frame in handoff windows $`[t_0 - 0.5\,\mathrm{s},\ t_0 + 1.0\,\mathrm{s}]`$ and re-acquisition windows is verified, plus a random 5 % of other frames; annotators never see method outputs; 15 % of windows are labelled twice and a third annotator adjudicates. Because the GT masks come from SAM 2, which M3 and B11 also use, 15 % of the GT masks are re-labelled with human polygons and the IoU bias is reported per method family. Events come from GT only: handoff and occlusion from $`\nu`$ thresholds (§8), birth at the first W visibility of a fruit G does not see, pick when the marker leaves its clip by > 20 mm (confirmed by V1 or V2 seeing the fruit in the gripper or the bin; the gripper log is used only for audits), a verified grasp on potted strawberries when V1 sees the target held by the closed gripper, drop when the marker is lost (confirmed by a floor and bin check).

**Leakage control.** v0 (chosen): a printed ArUco 4x4 or small AprilTag on the hidden side, ≥ 20 px in V1; W can see a tag on oblique approaches, so tags are inpainted in G and W and the inpainting masks are released; audit: a tag detector decodes 0 tags in released frames, and a probe CNN that predicts the ID from inpainted regions stays within chance + 2 SE. v1 (only if the UV gate passes): a transparent UV-fluorescent code in the style of [LUV](https://arxiv.org/abs/2203.04566), read in static UV surveys; its leak path is paint visible in RGB or shifting depth, audited by a painted-vs-unpainted classifier (AUC ≤ 0.55).

The UV gate is pre-registered before `lab_v1`; all must hold, else v1 keeps the v0 protocol: AUC ≤ 0.55 on visible-light crops, decode rate ≥ 99 % in UV surveys, depth bias < 0.5 mm, and a UV-A safety plan. Strobing UV between RGB frames is not planned (it needs LED-exposure sync, a 33 ms frame at 0.3 m/s smears about 10 mm, and interleaving halves the RGB rate). GT tiers: **A** lab mock-ups (marker IDs, V1 3D, all metrics); **B** potted strawberries (SAM 2 propagation from human seeds, 3D triangulated from ≥ 2 static GT views and never from G depth, ID metrics only); **C** field clips (two annotators in handoff windows, no 3D, out-of-distribution ID metrics); **S** synthetic (exact).

</details>

**Hosting and documentation.** One Hugging Face dataset repo (est. 1.2-2.1 TB: about 20-35 h of planned `lab_v0`, `lab_v1` and `plate_v1` recording at about 1 GB per minute, dominated by two lossless depth streams) and a Zenodo record with a DOI for annotations, calibration, GT, events, a metric-code snapshot, checksums, a manifest pinning the Hub revision and a mini subset (≤ 50 GB; the per-record limit is UNVERIFIED). Whether the Hub keeps lossless depth frames is checked before `lab_v0`. The dataset card follows [Datasheets for Datasets](https://arxiv.org/abs/1803.09010): an independent benchmark not affiliated with any lab or university; no people; uncertain GT flagged; field clips only with the farm owner's written permission and the farm not named without it; not a yield estimate and not a safety certification; CC BY 4.0; versioned releases with an errata file. Licences are in §17.

## 8. Evaluation: metrics, baselines, experiments and statistics

Everything here is planned; success criteria are pre-registered targets, not results. **Conventions.** The unit of analysis is the target event $`e`$, from target selection $`t_{\mathrm{sel}}`$ to act, abstain or a 10 s timeout; events nest in sequences and layouts, and a sequence is never the unit. The online (causal) track is the default: metrics read what a method published at time $`t`$ from data up to $`t`$, and a frame revised later by a sliding window is not rescored. Non-causal output is reported in a separate offline table, for tracking metrics only. A 2D match needs mask IoU ≥ 0.5 (Hungarian per frame and camera); a 3D match needs distance ≤ $`0.5\,\bar d`$. Units are mm and s, 3D quantities in frame G; per-event symbols are in the notation table (§4).

| Metric | Question it answers | Short definition | Reported as |
|---|---|---|---|
| HS@k | does the committed ID land on the right fruit at handoff? | correct attachment within $`k`$ W frames of the GT handoff $`t_0`$ ($`k`$ = 1, 5, 15 frames = 33, 167, 500 ms) and never on a wrong fruit in that window | rate with CI; failure types wrong, late, missed; variants HS_inst@k (all fruit entering W), HS_birth@k (fruit G never saw) |
| RAL | how fast is the target re-acquired after an occlusion? | time from the end of an occlusion episode to 3 consecutive correct frames; ∞ if the ID first lands on a wrong fruit | Kaplan-Meier median, P90 and $`\hat S(2\,\mathrm s)`$ |
| WTR = WTR_harm + WTR_benign | how often is the wrong fruit acted on? | per executed pick; harmful if the acted-on fruit has $`C_f > 0`$ or the pick caused collateral damage (> 10 mm move or a drop) | both parts always separately; misses (no GT fruit identified as acted on) as a separate miss rate MR |
| LS, LS_post, CE | is the ledger still true? | share of wrong or missing entries over 1 Hz samples; LS_post 2 s after each pick; count error CE | means with CI |
| HC | how much ripe fruit was harvested? | picked pickable fruit over pickable fruit inside the pre-registered workspace box at episode start | with harmful picks and double attempts |
| RC, AURC_T | what does safety cost in time? | harmful-swap rate against seconds per executed pick, sweeping the look-cost scale $`s`$ and $`K_{\mathrm{look}}`$ | curve, AURC_T, classic AURC |
| ECE, Brier | is $`p_{\mathrm{wrong}}`$ calibrated? | adaptive bins (≥ 10 positives each), plus calibration slope, Brier skill and AUROC | value with CI |
| CVIDF1, CVMA, HOTA, AssA | cross-view and per-camera tracking quality | TrackEval-based, below | per camera and joint |
| NEES, NIS | are $`\Sigma_i`$ and $`S_i`$ honest? | cluster-robust consistency per bin (χ² bands on synthetic data only) | pass or fail per bin |
| Task | does the robot pick correctly and fast enough? | 3D error at contact, correct-pick rate, cycle time, per-frame latency (P50/P95/P99, throughput ≥ 15 Hz), collateral rate | medians, P90, rates |

<details>
<summary>Precise metric definitions</summary>

**Handoff and re-acquisition.** $`t_{1,e}`$ is the first frame at or after $`t_{0,e}`$ where the committed ID $`\ell^{\star}_e`$ is attached to a W detection, $`m_e(t)`$ is the GT fruit matched to that detection ($`\varnothing`$ if none), and $`N_{\mathrm h}`$ counts every event with a GT handoff, including never-detected targets. An occlusion episode $`j`$ is a stretch with $`\nu_W(f^{\star}, t) < 0.25`$ for ≥ 0.2 s, ending at $`t^{\mathrm{end}}_j`$; RAL uses the committed-target stream and is right-censored at the act time, the end of the approach or a new occlusion.

$`\displaystyle \begin{aligned} t_{0,e} &= \min\{\, t > t_{\mathrm{sel},e} : \nu_W(f^{\star}_e, t) \ge 0.25,\ A_W(f^{\star}_e, t) \ge 1024\ \mathrm{px} \,\}, \qquad \mathrm{RAL}_j = \min\{\, t \ge t^{\mathrm{end}}_j : m(t') = f^{\star}\ \forall t' \in \{t, t+1, t+2\} \,\} - t^{\mathrm{end}}_j \\ \mathrm{HS@}k &= \frac{1}{N_{\mathrm h}} \sum_e \mathbb 1\Big[ t_{1,e} \le t_{0,e} + k - 1,\ m_e(t_{1,e}) = f^{\star}_e,\ m_e(t) \in \{f^{\star}_e, \varnothing\}\ \forall t \in [t_{1,e},\, t_{0,e} + k - 1] \Big] \end{aligned}`$

$`\mathrm{RAL}_j = \infty`$ if the committed ID is attached to another fruit first ($`m(t'') \notin \{f^{\star}, \varnothing\}`$ for some $`t''`$ between $`t^{\mathrm{end}}_j`$ and the minimising $`t`$); such an episode stays in the risk set until it is censored and never counts as an event.

**Wrong twin and ledger.** $`a_e = 1`$ if the method acted, $`g_e`$ is the acted-on fruit, $`h_e = 1`$ if another fruit dropped or moved > 10 mm (closed loop, from the post-pick survey). $`g_e`$ is identity-based. In closed loop it is the fruit physically detached, or held by the closed gripper, as identified by V1 or V2; otherwise the GT fruit nearest the tool-centre point at gripper closure, with the tool-centre point calibrated to plate P by a pivot or touch procedure seen by V2, not through $`X`$. In approach-only mode and offline replay, $`g_e = m_e(t_{\mathrm{act}})`$: the GT fruit whose FK-free GT mask matches (IoU ≥ 0.5) the W detection carrying the committed ID at the act frame (the terminal frame in approach-only mode), or at its last attached frame if that is within 0.5 s; otherwise the act is a miss, $`g_e = \varnothing`$. The GT fruit nearest the committed $`\hat{\mathbf x}_e`$ feeds only a secondary localisation metric. The G0 simulator and `v0_pilot` score the same way. A benign swap still corrupts the ledger, which LS, LS_post, CE and FM5 score. For LS, $`\mathcal T`$ is the set of 1 Hz samples and each entry maps to the GT fruit it was born on, never re-matched; an entry is wrong if its coarse state differs from GT (ON_PLANT = ACTIVE or TARGETED, §4), $`(\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i)^{\top}(\Sigma_i + \Sigma^{\mathrm{gt}})^{-1}(\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i) > \chi^2_3(0.997)`$ or another GT fruit is nearer in that metric, it duplicates a live entry on the same fruit (the later one counts) or it is spurious (the share with $`\lVert\boldsymbol\mu_i - \mathbf x^{\mathrm{gt}}\rVert > 0.5\,\bar d`$ is reported separately); $`n^{\mathrm{miss}}_t`$ counts GT fruit on the plant with no live entry.

$`\displaystyle \begin{aligned} \mathrm{WTR} &= \frac{\sum_e a_e\,\mathbb 1[g_e \notin \{f^{\star}_e, \varnothing\}]}{\sum_e a_e}, \qquad \mathrm{WTR}_{\mathrm{harm}} = \frac{\sum_e a_e\,\mathbb 1[g_e \notin \{f^{\star}_e, \varnothing\}]\,\mathbb 1[C_{g_e} > 0 \lor h_e = 1]}{\sum_e a_e}, \qquad \mathrm{MR} = \frac{\sum_e a_e\,\mathbb 1[g_e = \varnothing]}{\sum_e a_e} \\ \mathrm{LS} &= \frac{1}{\lvert\mathcal T\rvert} \sum_{t \in \mathcal T} \frac{n^{\mathrm{wrong}}_t + n^{\mathrm{miss}}_t}{n^{\mathrm{live}}_t + n^{\mathrm{miss}}_t}, \qquad \mathrm{CE}_t = n^{\mathrm{ledger}}_{\mathrm{on\,plant}}(t) - n^{\mathrm{gt}}_{\mathrm{on\,plant}}(t), \qquad \mathrm{HC} = \frac{\#\{f : C_f = 0,\ \text{picked}\}}{\#\{f : C_f = 0,\ \text{in the workspace box at start}\}} \end{aligned}`$

Over executed picks, WTR + MR + correct-act rate = 1; MR is reported next to WTR (also in the G0 memo), and $`W^{*}`$ uses WTR only.

**Risk and calibration.** With $`\lambda = c_{\mathrm{look}} / C_{\mathrm{harm}}`$ the charter form of the M6 rule reads "act iff $`p_{\mathrm{wrong}} \le \lambda`$", else look again (at most $`K_{\mathrm{look}}`$), then abstain; the deployed form adds $`C_{\mathrm{abs}}`$ (§6, M6). The sweep multiplies $`c_{\mathrm{look}}`$ by a look-cost scale $`s`$ on a log grid over $`[10^{-2}, 10^{2}]`$ with $`K_{\mathrm{look}} \in \{0, 1, 2\}`$, offline on the scripted look-again segments recorded after each `lab_v1` approach; each comparator sweeps its own threshold over the same number of operating points. The P6 operating point is the one with the lowest WTR_harm on val among points with $`\bar T \le \bar T_0 + 1\,\mathrm s`$, fixed before test scoring; the envelope and AURC_T over the test sweep are descriptive. $`T_e`$ includes look time and time spent on abstained events, $`\bar T_0`$ is the always-act time per pick, $`r_{\mathrm{harm}}(T)`$ is the lowest WTR_harm among operating points with $`\bar T \le T`$, and $`y_e = \mathbb 1[m_e(t_{\mathrm{act}}) \ne f^{\star}_e]`$, the identity error of the committed ID at act time that $`p_{\mathrm{wrong}}`$ predicts. The classic risk-coverage curve and its AURC ([Geifman et al.](https://arxiv.org/abs/1805.08206), after [selective classification](https://arxiv.org/abs/1705.08500)) are also reported. ECE uses $`B`$ adaptive (equal-mass) bins with at least 10 positives each.

$`\displaystyle \bar T(s, K_{\mathrm{look}}) = \frac{\sum_e T_e(s, K_{\mathrm{look}})}{\sum_e a_e(s, K_{\mathrm{look}})}, \quad \mathrm{AURC}_T = \frac{1}{3\,\mathrm s} \int_{\bar T_0}^{\bar T_0 + 3\,\mathrm s} r_{\mathrm{harm}}(T)\,\mathrm dT, \quad \mathrm{ECE} = \sum_{b=1}^{B} \frac{n_b}{N} \bigl\lvert \bar y_b - \bar p_b \bigr\rvert, \quad \mathrm{Brier} = \frac{1}{N} \sum_e (p_{\mathrm{wrong},e} - y_e)^2`$

**Tracking and consistency.** [TrackEval](https://github.com/JonathonLuiten/TrackEval) computes HOTA, AssA, DetA and IDF1 per camera (MOTChallenge format, `--DO_PREPROC False`); joint HOTA, AssA and CVIDF1 on a virtual interleaved G-then-W sequence so one GT-to-ID mapping spans both cameras (checked on hand-computed toy cases); CVMA as a new `_BaseMetric` subclass; 3D HOTA on ledger tracks through a `_BaseDataset` subclass with Euclidean similarity and `zero_distance` = $`\bar d`$. CVIDF1 (the harmonic mean of cross-view ID precision and recall) and CVMA follow [DIVOTrack](https://arxiv.org/abs/2302.07676) ($`m_t`$, $`fp_t`$, $`mme_t`$, $`gt_t`$ are misses, false positives, mismatched pairs and GT objects summed over views). NEES and NIS use one sample per event and phase (at $`t_{0,e}`$ and at act time); NEES uses $`\Sigma_i + \Sigma^{\mathrm{gt}}`$, and $`\mathbf u`$ in NIS includes depth with RGB-D ($`m`$ = 3). A bin (by $`D`$, speed, occlusion) passes under the cluster-robust rule of M2 (95 % cluster-bootstrap CI of the mean contains $`m`$, half-width ≤ $`0.25\,m`$); the χ² band and the share inside the 95 % ellipse (binomial 95 % interval around 0.95) are used only for synthetic data with independent draws. Task metrics: 3D error at contact on correct-target events; correct-pick rate over all events, abstentions not correct (artificial fruit: the target detached into the bin with $`h_e = 0`$; potted strawberries: a verified grasp of the target, confirmed by V1, with $`h_e = 0`$); cycle time from $`t_{\mathrm{sel}}`$ to release or abstention; latency from W capture to publication of the target output.

$`\displaystyle \mathrm{CVMA} = 1 - \frac{\sum_t (m_t + fp_t + 2\,mme_t)}{\sum_t gt_t}, \qquad \mathrm{NEES} = (\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i)^{\top} (\Sigma_i + \Sigma^{\mathrm{gt}})^{-1} (\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i) \sim \chi^2_3, \qquad \mathrm{NIS} = (\mathbf u - \hat{\mathbf u}_i)^{\top} S_i^{-1} (\mathbf u - \hat{\mathbf u}_i) \sim \chi^2_m`$

</details>

### Baselines

All baselines are planned. "Re-impl." means no public code was found when checked (December 2026).

| ID | What it tests | Inputs | Source | Implementation |
|---|---|---|---|---|
| B1 | is a global prior needed? wrist most-centred detection | W (G only to pre-position) | Detect2Grasp, [arXiv 2501.19395](https://arxiv.org/abs/2501.19395) | re-impl. |
| B2a | stale G coordinates from target selection | G, FK | [arXiv 2611.07293](https://arxiv.org/abs/2611.07293) | re-impl. |
| B2b | stale coordinates from the last wrist estimate | W, FK | HarvestPoint-ACT, [arXiv 2608.18446](https://arxiv.org/abs/2608.18446) | re-impl. |
| B3 | single-target back-projection, lowest image-plane error, held by 2D tracking | G, W, FK | Robofruit, [arXiv 2301.03947](https://arxiv.org/abs/2301.03947) | re-impl.; primary geometric baseline |
| B4 | conservative mask-overlap plus 3D-distance rule, re-ranked after each attempt | W, FK | HarvestPoint-ACT | re-impl. |
| B5 | fixed isotropic covariance projection, χ²-gated Hungarian or Sinkhorn with a dustbin | G, W, FK | this project | M2 + M5 with propagation and window off; primary geometric baseline |
| B5p | per-frame matching with our costs: propagated $`S_{ij}`$, common correction, χ²-gated Hungarian with dustbins | G, W, FK | this project | M5 stage 1 alone (window, births, gaps and deaths off); P2 comparator that isolates the window |
| B6 | appearance only | G, W, App | DINOv2 mask matching in the style of [O-MaMa](https://arxiv.org/abs/2506.06026); [VGGT-Segmentor](https://arxiv.org/abs/2604.13596) zero-shot | [dinov2](https://github.com/facebookresearch/dinov2) Apache-2.0; [O-MaMa](https://github.com/Maria-SanVil/O-MaMa) AGPL-3.0; [VGGT-S](https://github.com/buaa-colalab/VGGT-S) Apache-2.0 |
| B7 | wrist-only 3D MOT (2D trackers lifted to 3D with W depth and FK), target initialised by B3 | W, FK, App | [MOT-DETR](https://arxiv.org/abs/2311.15674), [MinkSORT](https://arxiv.org/abs/2307.05219), [AgriSORT](https://arxiv.org/abs/2309.13393), SAM 2 + [ByteTrack](https://arxiv.org/abs/2110.06864) | [mot-detr](https://github.com/drapado/mot-detr) AGPL-3.0; MinkSORT re-impl. or drop; [AgriSORT](https://github.com/Lio320/AgriSORT) no licence file found; [ByteTrack](https://github.com/ifzhang/ByteTrack) MIT |
| B8 | distance-rule camera switching | G, W, FK | [Cuevas-Velasquez et al., IROS 2018](https://arxiv.org/abs/1803.02285) | re-impl. |
| B9 | two-view EKF, fixed covariance, nearest-neighbour gating | G, W, FK | [Zarei et al.](https://arxiv.org/abs/2510.05536) | re-impl. |
| B10 | single wrist camera with a scanning pose, no G | W, FK | [sweet-pepper harvester](https://arxiv.org/abs/1810.11920) | re-impl. |
| B11 | projection-prompted SAM 2 or 3; video memory holds the ID | G, W, FK, App | [SAM 2](https://arxiv.org/abs/2408.00714), [SAM 3](https://arxiv.org/abs/2511.16719) | [sam2](https://github.com/facebookresearch/sam2) Apache-2.0; [sam3](https://github.com/facebookresearch/sam3) SAM License |
| B12 | learned graph solver on the joint G+W graph | G, W, FK, App | [MPN](https://arxiv.org/abs/1912.07515), [GNN cross-camera association](https://arxiv.org/abs/2201.06311) | [mot_neural_solver](https://github.com/dvl-tum/mot_neural_solver) MIT; [GNN-CCA](https://github.com/elun15/GNN-Cross-Camera-Association) no licence file found |
| Optional | target-conditioned multi-view policy | G, W, $`q`$ | ACT, Diffusion Policy, SmolVLA | via [LeRobot](https://github.com/huggingface/lerobot) (Apache-2.0) |
| Oracle | careful calibration, ≤ 0.05 m/s, GT IDs at handoff | G, W, FK, GT | upper bound | our code |

**Fairness.** One shared front end (detections, masks, calibration cache) for every method except B6 and B11, whose front end is the method; tuning on val layouts only with the same budget (≤ 50 configurations, est.); offline comparisons replay every method on the same events; runtime on the same GPU. AGPL code runs in a separate process and is never linked into the Apache-2.0 code; code without a licence file is never copied, and is re-implemented from the paper if the authors cannot confirm a licence.

### Experiments

$`\mathcal{F}`$ (failure region) is defined per event and frozen at G1 (`prereg/v1-design`): an event is in $`\mathcal{F}`$ if the RQ1 map, fitted on `lab_v0` and the G0 simulator, predicts $`\min_{B \in \{\mathrm{B3},\mathrm{B5}\}} \mathrm{WTR}(B) \ge \tau`$ for its sub-cell (whole-plot cell × $`\rho`$ level × harmful-neighbour level). $`\mathcal{R}`$ is defined in §9.

| RQ | Data | Comparators | Metrics | Pre-registered success criterion | Gate |
|---|---|---|---|---|---|
| RQ1 failure map | G0 simulator, `synthetic_v1`, real checkpoints in `lab_v0`, `lab_v1` | B3, B5 (primary); B1, B2a/b, B4, B7, B11 | WTR (harm/benign on real data), HS@1, ID switches | map with 95 % CIs; real checkpoints inside the simulator's 90 % prediction interval in ≥ 80 % of real cells, else recalibrate and label the map | G0, G1 |
| RQ2 window vs per-frame | `lab_v1` scored events in $`\mathcal{F}`$ (paired replay, out of fold), `synthetic_v1` | B3, B5p (primary); B5 (secondary); B9, B11, B12 | WTR, MR, HS@k, RAL, CVIDF1, HOTA, AssA | P1, P2: WTR(ours) below each of B3 and B5p in $`\mathcal{F}`$, each with a cluster-bootstrap CI of the difference below 0 and exact McNemar p < 0.05 (intersection-union test); P3: RAL; ours vs B5 is secondary; $`\mathcal{F} \cap \mathcal{R}`$ and focus events outside $`\mathcal{F}`$ reported separately | G2 |
| RQ3 M4a, M4b | `lab_v1`, `synthetic_v1` | fixed covariance; propagated alone; embeddings off | NEES, NIS, WTR | P4: M4a passes NEES and NIS in ≥ 80 % of bins and is WTR non-inferior to fixed covariance (margin 0.5 points); M4b only after GO, with the kill rule (§9) | G1, G2 |
| RQ4 W2G labels | `lab_v1`, RS, `field_v1`; budgets 50 / 100 / 200 / 400 images | SAM 3 zero-shot, SAM 3 + geometry, multi-view self-training, fully supervised | AP50, recall per G-visibility bin | ≥ 5-point recall gain at G visibility 25-75 % at equal budget, CI excluding 0 (exploratory, not a G3 exit criterion) | G3 |
| RQ5 closed loop and envelope | closed-loop runs on test layouts in $`\mathcal{F}`$; M0.6 sweep | B1, B2a/b, B3, B5, B10, optional policy, oracle | correct-pick rate, WTR split, HC, LS, cycle time, 3D error at contact | P5: correct-pick rate above the best of B3/B5 (minimum effect +5 points), CI excluding 0; cycle time within +10 % | G3 |
| RQ6 calibrated risk | offline look-again replay on `lab_v1` (looks limited to the arm's reachable views, which exclude the G viewing direction, §6 M6); closed-loop confirmation | always-act; one fixed extra look; uncalibrated margin threshold; threshold on the B5 posterior; B4 rule; oracle $`p_{\mathrm{wrong}}`$ (upper bound) | RC, AURC_T, coverage, ECE, Brier, calibration slope | P6: at the operating point chosen on val with $`\bar T \le \bar T_0`$ + 1 s per pick, WTR_harm ≤ 50 % of always-act (CI of the ratio below 1); calibration per M6-A2; AURC_T against the uncalibrated curve, descriptive | G3 |

Closed-loop sizes (est.): about 200 events each for ours and the best of B3/B5 (about 0.8 power for 90 % vs 97 % correct picks, unpaired normal approximation; 0.48 for the +5-point minimum effect, 90 % vs 95 %); 60-100 events per other comparator, CIs only; about 100 events for the RQ6 confirmation at one pre-registered operating point.

**Ablations** (errors measured on the SO-101 first; injected noise only as a robustness check): no kinematic prior (appearance and W-only tracking; WTR, HS@1); propagated vs fixed covariance (NIS, WTR); per-frame vs windows of 0.5, 1 and 2 s, with a whole-sequence offline LP as non-causal reference (WTR, RAL, AssA); no birth, gap or death hypotheses (HS_birth, LS, RAL); no write-back, and HarvestPoint-ACT-style re-ranking (LS, LS_post, HC, double attempts); no ego-motion compensation in M3 (HS@k, RAL); M4b on or off, only after GO (WTR in $`\mathcal{F}`$); arm gating off (LS, false deaths); injected hand-eye 1-5 deg and 5-20 mm, FK error x0.5-2 and latency 0-150 ms (WTR, NIS); D405 RGB-D vs RGB-only (depth dropped, paired) and vs the 32x32 UVC (blocked subset) (HS@1, WTR, 3D error at contact); common correction in M5 stage 1 on or off (WTR, NIS).

### Statistics and pre-registration

Events nest in sequences and layouts, and every analysis models that clustering. The RQ1 map is a mixed-effects logistic regression ([lme4](https://github.com/lme4/lme4) `glmer` primary, statsmodels `BinomialBayesMixedGLM` as cross-check), reported as population-averaged WTR over the $`(\rho, \sigma^{G}_{z})`$ grid with layout-cluster bootstrap CIs. Paired method comparisons use exact McNemar on discordant pairs plus a layout-cluster bootstrap (2,000 resamples); RAL uses Kaplan-Meier with a layout-stratified log-rank sensitivity analysis; closed loop uses mixed-effects logistic regression (random intercepts for layout and target); single proportions get layout-cluster bootstrap intervals (Wilson only for unclustered simulation cells).

```math
\operatorname{logit}\Pr(y_e = 1) = \beta_0 + s_1(\rho_e) + s_2(\sigma^{G}_{z,e}) + \beta_{12}\,\rho_e\,\sigma^{G}_{z,e} + \boldsymbol\beta^{\top}\mathbf z_e + u_{L(e)} + u_{S(e)}, \qquad u_L \sim \mathcal N(0, \omega_L^2),\ u_S \sim \mathcal N(0, \omega_S^2)
```

$`s_1, s_2`$ are natural cubic splines (3 df); $`\mathbf z_e`$ holds speed, FK error scale, wrist sensor, leaf level and approach angle; $`u_L, u_S`$ are layout and sequence intercepts.

**Primary family** (serial gatekeeping, family-wise error 0.05: H2.1 is tested first as an intersection-union test, P1 and P2 each at α = 0.05, and both must reject; only then are P3-P6 tested with Holm at α = 0.05. "Best of B3/B5" is chosen on val; secondary tests, including ours vs B5, use Benjamini-Hochberg at q = 0.10 and are labelled exploratory):

| Test | Hypothesis | Comparison | Method |
|---|---|---|---|
| P1 | H2.1 | WTR in $`\mathcal{F}`$: ours vs B3 | exact McNemar; cluster-bootstrap CI |
| P2 | H2.1 | WTR in $`\mathcal{F}`$: ours vs B5p (identical costs) | same |
| P3 | H2.2 | RAL in $`\mathcal{F}`$: ours vs best of B3/B5 | stratified log-rank; bootstrap CI of the median difference |
| P4 | H3.2 | M4a vs fixed covariance, WTR non-inferiority, margin 0.5 points | one-sided cluster-bootstrap CI |
| P5 | H5.2 | closed-loop correct-pick rate: ours vs best of B3/B5 | mixed-effects logistic; cluster-bootstrap CI |
| P6 | H6.2 | WTR_harm at the val-chosen operating point with $`\bar T \le \bar T_0`$ + 1 s vs always-act | cluster-bootstrap CI of the ratio |

**Power** (simulation of the design, not a result: exact two-sided McNemar, α = 0.05, n = 1,400 paired scored events in $`\mathcal{F}`$, design effect 1.3, 20,000 replicates; overlap = share of our errors the baseline also makes). Per-test power to detect a halving of WTR at a baseline WTR of 1.5 / 2.0 / 2.5 / 3.0 % is 0.56 / 0.73 / 0.84 / 0.90 with overlap 0.75 and 0.44 / 0.57 / 0.69 / 0.78 with overlap 0.5. H2.1 needs both P1 and P2 to reject: with both baselines at the same WTR and their errors independent given ours, joint power at 2.5 % is 0.71 with overlap 0.75 and 0.51 with overlap 0.5, and the per-test 0.84 is the upper bound if both baselines fail on the same events; joint power reaches 0.8 only near a 3 % baseline (0.83). A six-test Holm family would test the first hypothesis at α/6, with power 0.62 at 2.5 %, which is why the gatekeeping order is used. At 2.5 % and overlap 0.75, n = 1,200 gives 0.77 and n = 1,500 gives 0.87 per test. The stated minimum effects are not what the design is powered for: a 30 % relative reduction (H2.1) has power 0.41 at 2.5 % (overlap 0.75), a 25 % reduction reaches about 0.8 only near 8 % baseline WTR (0.29 at 2.5 %, 0.59 at 5 %), which is why the M4b kill rule may fall back to synthetic data, and the closed loop has power 0.48 for the +5-point minimum effect of H5.2.

**Weighting.** For `lab_v1`, the procedure is pre-registered, not the numbers: realistic ranges are the 10th-90th percentiles measured in `field_v1` of twin spacing (targets with a neighbour at $`\rho \le 3`$), target visibility in G and global depth σ, plus the harmful-neighbour prevalence. Results are reported design-weighted (uniform over cells) and field-weighted, $`\widehat{\mathrm{WTR}}_{\mathrm{field}} = \sum_c w_c\,\widehat{\mathrm{WTR}}_c`$ with $`w_c`$ the field share of cell $`c`$.

**Pre-registration** uses three tags: `prereg/g0` on day 0 of G0, before any real approach (τ, $`\mathcal{R}`$, simulator spec, decision table, override rule, the secondary statistic $`W^{*}_{\mathrm{prop}}`$, analysis-script hash); `prereg/v1-design` at G1 (focus cells and $`\mathcal{F}`$, allocation, sample sizes, GT acceptance targets, metric-code version); and `prereg/v1-analysis` before any `lab_v1` test scoring (primary family, models, margins, exclusion rules, field-range and weighting procedure). Tags are dated, annotated git tags (signed if a key is set up; an [OSF](https://osf.io) mirror is optional); every deviation goes into `DEVIATIONS.md` with a date and a reason. **Blinding:** annotators never see method outputs. Test GT is written by the annotation pipeline into an encrypted archive whose key is held by a second person (an annotator) until all test prediction files are hashed and committed; the scoring script prints aggregate metrics only, and any access to test GT is logged in `DEVIATIONS.md`. Out-of-fold scores on the train split use recipes frozen at `prereg/v1-analysis`. **Exclusions** are allowed only for pre-registered reasons decided from GT and hardware logs before unblinding, with counts per method: GT failure (V1 marker or V2 plate lost > 0.5 s in the scoring window), hardware fault (> 10 % frames dropped or a timestamp gap > 100 ms), or a safety stop unrelated to the method.

## 9. First two weeks: the G0 go/no-go pilot

**Question.** Is geometry alone ambiguous enough, under the *measured* error of this robot, to justify learned cross-view embeddings (M4b)? G0 is planned, takes 14 calendar days, needs no lab access, and starts once the parts have arrived (order 2-3 weeks before day 1, est.). The rule is the one in §2: GO iff $`W^{*} = \min_{B \in \{\mathrm{B3},\mathrm{B5}\}} \mathrm{WTR}_{\mathcal{R}}(B) \ge \tau`$, with τ = 2.5 % and a sensitivity band of 2.0-3.0 %. Harmful and benign swaps are reported separately; at G0 the harmful share comes only from the planted real approaches, and the simulator reports total WTR and the miss rate MR. A pre-registered secondary statistic, $`W^{*}_{\mathrm{prop}} = \mathrm{WTR}_{\mathcal{R}}(\mathrm{B5p})`$, the WTR of per-frame matching with the propagated anisotropic $`S_{ij}`$, is reported next to $`W^{*}`$, because M4b would sit on top of propagated-covariance matching; whether $`W^{*}_{\mathrm{prop}} < 2.0\,\%`$ should cap the outcome at GO-marginal is an open charter question (§19). The rule itself is unchanged.

**Why τ = 2.5 %.** τ is tied to the power of P1 and P2, which test the window, not M4b: below it, `lab_v1` (≥ 1,400 paired scored events in $`\mathcal{F}`$) cannot reliably show a halving of WTR; simulated per-test power is 0.84 at 2.5 % vs 0.73 at 2.0 % with overlap 0.75, and 0.69 vs 0.57 with overlap 0.5 (§8). M4b's own evidence rests on the kill rule below and its synthetic fallback. In practice, $`1 - 0.975^{10}`$ = 22 % of plants would see at least one silent swap in 10 picks. Relative to the total failure budget of reported systems (11.2 % for [Beldek 2025](https://arxiv.org/abs/2502.12406) at 88.8 % success, 12.5-15 % for [Detect2Grasp](https://arxiv.org/abs/2501.19395), 20 % for [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) at 80.0 %), 2.5 points is 12-22 % of all failures (an estimate across different tasks). It is also the midpoint of the charter range of 2-3 %.

| Realistic region $`\mathcal{R}`$ | Definition | Basis |
|---|---|---|
| Twin spacing $`\rho`$ | 1.0-2.0 (edge gap at most one diameter) | charter "within about one fruit diameter", read as the gap, since rigid fruit cannot have $`\rho < 1`$ |
| Global depth $`\sigma^{G}_{z}`$ | 20-30 mm | 24.72 mm centroid error at 150 cm (Liu 2025, as cited by [CLASP](https://arxiv.org/abs/2609.18051)) |
| FK, hand-eye and latency errors | measured on the SO-101 (days 5-8), bootstrap-resampled | measurement |
| Approach speed; wrist sensor | 0.05, 0.10, 0.20 m/s; RGB-D (primary); RGB-only as a separate map and robustness variant | assumptions until M0.6 |
| Approach angle; target visibility in G | uniform 40-80 deg between the W viewing ray at handoff and the G optical axis (matching §5; measured on the rig at G0); ≥ 50 % | §5 placement (computed); visibility assumed |

```math
\mathrm{WTR}_{\mathcal{R}}(B) = \frac{1}{\lvert\mathcal C\rvert} \sum_{c \in \mathcal C} \widehat{\mathrm{WTR}}_c(B), \qquad \mathcal C = \{1.0, 1.25, 1.5, 1.75, 2.0\}_{\rho} \times \{20, 25, 30\}_{\sigma^{G}_{z}\,[\mathrm{mm}]} \times \{0.05, 0.10, 0.20\}_{v\,[\mathrm{m/s}]}
```

The grid has 45 cells (RGB-D wrist) with 20,000 simulated handoffs each (Wilson half-width about ±0.22 points at 2.5 %), so the remaining uncertainty comes from the error model, not Monte Carlo noise. The depth model passes through two published points, 3.13 mm at 0.3 m and 24.72 mm at 1.5 m, treating the reported centroid RMSE as the along-axis σ (an assumption that `lab_v0` replaces); the result, $`\sigma_z(D) \approx 2.2 + 10.0\,D^{2}`$ mm with $`D`$ in m, gives 5.8, 12.2 and 24.7 mm at 0.6, 1.0 and 1.5 m.

The decision is *robust* if every variant lands on the same side of τ: errors x0.75 and x1.25; $`\rho`$ ranges 1.0-1.5 and 1.0-2.5; σ range 15-35 mm; approach angle uniform 0-90 deg; Gaussian vs Student-t (4 degrees of freedom) errors; RGB-only wrist. $`W^{*}`$ is also reported by approach-angle band.

<details>
<summary>Simulator specification (days 1-4, numpy)</summary>

Fruit are ellipsoids with $`\bar d`$ uniform in 25-35 mm (est.): a target and a twin at $`\rho\bar d`$ in a direction uniform on the sphere (subject to G visibility ≥ 50 %), plus 0-3 extra fruit at $`\rho \ge 1`$. The global measurement is the true centre plus Gaussian noise in the G optical frame, axial σ from $`\sigma_z(D)`$ and lateral σ from 2 px of mask-centroid noise (est.). The wrist starts from an IK-feasible pre-pose with the target inside the W field of view and moves to a 0.15 m standoff, aimed at the G estimate. Pre-poses are sampled from the reachable set of [so101_new_calib.urdf](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf) with the real mount offset and tilt; for the plant at 0.25-0.30 m they lie at most about 0.30-0.40 m from the fruit (est.), mostly from above, and the handoff distance is recorded as a factor. Robot errors are drawn per episode for $`X`$ and $`Y`$ jointly from the measured bootstrap and for the FK residual net of $`X`$, $`Y`$ and measurement noise (M0.5); the latency offset is drawn per episode, $`\delta_0 \sim \mathcal N(\hat\delta, \hat\sigma_{\mathrm{offset}}^2)`$, and jitter per frame, $`\delta = \delta_0 + \mathcal N(0, \hat\sigma_{\mathrm{jitter}}^2)`$. Wrist detections are projected visible centres plus 2 px noise (est.), detected with a probability that depends on visible fraction; an RGB-D wrist adds D405-like depth noise (est.). B3 picks the detection with the lowest image-plane error at the first W frame and holds it by 2D IoU tracking; B5 is per-frame χ²-gated Hungarian with a fixed isotropic covariance tuned on held-out simulated episodes, a dustbin and a 3D gate when W depth exists; B5p is M5 stage 1 alone, with the propagated $`S_{ij}`$ and the common correction (§8; for $`W^{*}_{\mathrm{prop}}`$). Scoring is identity-based as in §8 (a miss is $`g_e = \varnothing`$). Outputs per cell: n, wrong-twin count, miss count, HS@1 and Wilson CI, plus $`\mathrm{WTR}_{\mathcal{R}}`$, $`W^{*}_{\mathrm{prop}}`$ and each error term's share of $`\operatorname{tr} S`$. Sanity tests: zero noise gives WTR = 0; huge axial noise with twins separated in depth drives WTR toward 50 %.

</details>

| Day | Work (planned) | Output |
|---|---|---|
| -21 to 0 | while parts ship: simulator skeleton, capture layer with metadata checks, joint BA with bootstrap tested on recorded sample data, sidecar-only recorder | code ready before hardware arrives |
| 0 | tag `prereg/g0`: τ, $`\mathcal{R}`$, simulator spec, decision table, override rule, $`W^{*}_{\mathrm{prop}}`$ | tag |
| 1-4 | numpy Monte Carlo simulator with B3, B5 and B5p; printed SO-101 parts assembled in parallel | maps under a prior error model |
| 5-7 | SO-101 bring-up with LeRobot; D405 on the official wrist mount and G on a tripod at 0.6 and 1.5 m, capture verified (USB 3, per-frame metadata); intrinsics check; hand-eye $`X`$ and robot-world $`Y`$ from the prepared joint BA (fit on 60 % of poses, residuals on 40 %); motion-correlation latency for W (the LED box moves to WP1); G fruit-centroid depth σ at 0.6 and 1.5 m; FK error from about 50 static poses against FK-free board PnP | measured $`\Sigma_q`$, $`\Sigma_X`$, $`\Sigma_Y`$, $`\delta`$, $`\sigma_\delta`$, G depth σ |
| 8 | [DROID](https://arxiv.org/abs/2403.12945) check, time-boxed to one day: about 50 projection residuals from points clicked in an external view and projected into the wrist view; used for tail shape only, never magnitude (Franka FK says nothing about SO-101 FK); DROID (CC BY 4.0) has two external views and a wrist view on a Franka Panda, whether per-frame wrist extrinsics are released is UNVERIFIED, and the day is dropped if they are missing | sets the Student-t variant |
| 9 | 4 twin layouts of fiducial-marked artificial fruit; harmful twins planted (defect painted on the G-facing side or a do-not-pick flag); V1 survey; a ChArUco board behind the layout gives the GT wrist pose by PnP (B3 and B5 never use it) | layouts and GT |
| 10-11 | 20 real approaches, approach-only, stopping at pre-grasp, 2 speeds: 16 in $`\mathcal{R}`$ (G at the distance whose fruit-centroid depth σ, measured on days 5-7, is 20-30 mm; 1.5 m expected; $`\rho \le 2`$), 8 of them next to a planted harmful twin; 4 controls (G at 0.6 m, $`\rho \ge 3`$). If σ at 1.5 m is below 20 mm, a D = 2.0 m level is added to G0 and to the `lab_v1` D levels | `v0_pilot` |
| 12 | human-clicked fruit centres in W and G for every frame from 0.5 s before to 1.0 s after $`t_0`$, refined by SAM 2.1 masks, as the detection input that B3, B5 and B5p replay (matching the simulator's oracle detections plus 2 px noise); human ID labels; NIS of real residuals against the simulator's $`S`$; inflation rule | real counts, calibrated simulator |
| 13-14 | final maps under measured errors, all robustness variants, decision table; 20 s video of a wrong-twin event (or the closest near-miss), 5 slides, memo tagged `g0/decision` | decision |

**Real-data checks.** *Override:* if the best of B3/B5 makes ≥ 3 wrong-twin errors among the 16 real approaches in $`\mathcal{R}`$, the outcome is at least GO-marginal whatever the simulator says (at a true WTR of 2.5 %, P(≥ 3 of 16) = 0.0069); the override can only upgrade. *Zero errors prove little:* 0 of 16 has probability 0.67 at 2.5 %, so the simulator carries that case. *Controls:* any wrong twin among the 4 controls points to a pipeline bug and is investigated first. *Inflation:* the 20 NIS samples (2 dof) share one calibration, so the 95 % χ² interval of their mean, [1.22, 2.97], is only a screen (§6, M2). Outside it, $`\sigma_z(D)`$ is first rescaled from the along-ray component of the real ledger residuals ($`\boldsymbol\mu - \mathbf x^{\mathrm{gt}}`$ from the day-9 V1 survey), then the robot-error covariances are rescaled by one common factor taken only from the 4 near-range controls and static-arm frames where the ledger term is ≤ 20 % of $`\operatorname{tr} S`$; the maps are re-run, and both factors and both map versions are reported.

**Deliverables.** Tags `prereg/g0` and `g0/decision`; simulator code and configuration; a measured SO-101 error report (FK error map, $`\Sigma_X`$, $`\Sigma_Y`$, $`\delta`$, $`\sigma_\delta`$, held-out calibration residuals); B3 and B5 failure-region maps per speed and wrist sensor with all variants, $`W^{*}`$ by approach-angle band, $`W^{*}_{\mathrm{prop}}`$, miss counts and the error-term shares of $`\operatorname{tr} S`$; the measured G fruit-centroid depth σ; `v0_pilot` with raw, harmful, benign and miss counts; the video, slides and memo.

| Outcome | Condition | Consequence |
|---|---|---|
| GO | $`W^{*}`$ ≥ 3.0 %, or ≥ 2.5 % and robust | build M4b; RQ3 includes embeddings; second testbed unlocked after PUB1 is submitted |
| GO-marginal | 2.5 % ≤ $`W^{*}`$ < 3.0 % and not robust, or the override fires | M4b time-boxed to ≤ 4 weeks; second testbed as for GO. **Kill rule at G2:** keep M4b only if it cuts WTR in $`\mathcal{F}`$ by ≥ 25 % relative to the version without embeddings, CI excluding 0; on real events if the comparator's WTR in $`\mathcal{F}`$ is ≥ 8 %, otherwise on `synthetic_v1` with a real point estimate > 0 |
| NO-GO-marginal | 2.0 % ≤ $`W^{*}`$ < 2.5 % | no embeddings now; one re-decision at G1 with the simulator recalibrated on `lab_v0` and its real counts as a check |
| NO-GO | $`W^{*}`$ < 2.0 % | the project becomes benchmark + failure-region map + ILP births, deaths and write-back + verify-before-act + W2G; M4a stays; no second testbed unless the charter is changed to make it primary |
| Hardware branch (independent) | §5 Lite 6 trigger (A) or (B), evaluated on the G0 measurements | evaluate the Lite 6 upgrade (§5) |
| Provisional (independent) | SO-101 errors not measured by day 8 | decide on the prior error model, label it provisional, re-decide once measured |

## 10. Roadmap, gates and publication plan

Everything here is planned: no gate has been held, no data exist and no paper has been written. Dates are indicative for a start on Monday 2027-01-04 ("if the project starts in January 2027") and shift one-for-one with the actual start. Only G0 can run before lab access. It needs the G0 kit: SO-101 follower and leader, the D405 on its mount, the G camera on a tripod, the V1 GT camera, the anchor, flag and GT ChArUco boards, 4 layouts of fiducial-marked artificial fruit, a laptop with USB 3, and a second person for first motions (§17). It needs no GPU workstation, because `v0_pilot` detections are human-clicked. Every later bar assumes bench space, V2 and a GPU workstation from 2027-01-18. Parts are ordered 2-3 weeks before day 1 (est.). Capacity is about one full-time researcher plus part-time annotators (est.); every task carries a priority (must: needed for the next gate; should: needed for a paper; could: cut first). Gate reviews are held on Mondays with a written memo within 2 working days. Acceptance-test IDs (M1-A3, M5-A1, ...) are defined in §6.

| Gate | Indicative date | Question | Exit criteria (evidence) | Fail path |
|---|---|---|---|---|
| G0 | day 14 = 2027-01-17; review 2027-01-18 | is geometry alone ambiguous enough to justify M4b? | memo applying the pre-registered table (§9); SO-101 error report; B3/B5 maps with variants; `v0_pilot`; tag `g0/decision` | GO, GO-marginal, NO-GO-marginal or NO-GO as pre-registered; hardware branch; provisional decision if errors are not measured by day 8 |
| G1 | 2027-04-05 | is the platform measured, the GT trustworthy and the propagated covariance calibrated? | M0 Full acceptance; GT targets met on `lab_v0` (§7); M1-A3, M2-A1, M2-A2, M3-A1 pass; focus cells and $`\mathcal{F}`$ frozen; tag `prereg/v1-design`; Lite 6 decision recorded; NO-GO-marginal re-decided | GT miss: fix before `lab_v1` (up to 4 weeks, then an ADR re-plans); NIS miss: covariance inflation rule, then re-test |
| G2 | 2027-09-13 | does sliding-window association beat B3 and per-frame matching with the same costs (B5p) inside $`\mathcal{F}`$? | `lab_v1` annotated; M5-A1 to M5-A6 pass; `prereg/v1-analysis` tagged before test scoring; P1 and P2 as pre-registered (H2.1 gatekeeper), P3 reported; M3-A2; M4a-A1 to M4a-A3 and P4; M4b kill rule (GO-marginal) or M4b-A3 (GO) | PUB2 is re-scoped to diagnostics, ILP bookkeeping and RQ6 (ADR) |
| G3 | 2027-11-01 | does the closed loop pick the intended instance more often at bounded time cost, and does the code carry over to the plate? | M6-A1 to M6-A7 pass on replay; closed-loop safety review; RQ5 (P5) and RQ6 (P6, M6-A2 calibration) criteria; conservation (M1-A6, M6-A4); one plate table if unlocked; RQ4 status reported, not blocking | closed-loop claims dropped; offline RQ6 stays |
| G4.1-G4.3 | ≈ 2027-08-31 (PUB1), early March 2028 by default or ≈ 2027-11-12 as a stretch (PUB2), ≈ 2028-04-03 (PUB3) | is this submission supported, reproducible and clean? | the paper's evidence gates passed; claims audit (every number traced to a tagged commit and a dataset revision); `DEVIATIONS.md` complete; licence and privacy scans; datasheet and model cards; anonymity and dual-submission check; tag `g4.N/submitted` | next venue in the publication table |

G4 is held once per paper because PUB1 is due before G3.

**Plan changes by G0 outcome.** GO: as drawn, with M4b in May-June 2027 (up to 8 weeks) and the second testbed after PUB1 is submitted. GO-marginal: M4b time-boxed to ≤ 4 weeks with the kill rule at G2; second testbed as drawn. NO-GO-marginal: no M4b for now; re-decision at G1 with the simulator recalibrated on `lab_v0`, and a GO then starts M4b on 2027-05-03. NO-GO: no M4b and no second testbed; PUB1 adds ILP births, deaths and write-back plus verify-before-act; W2G starts after G1 and may lead as A1 (§15). Hardware branch: Lite 6 evaluation inside WP1 (est. 3.0-4.4k USD); WP1 grows by 2-4 weeks (est.) and every later bar shifts.

```mermaid
gantt
  title DPT indicative plan for a start on 2027-01-04, all dates shift with the actual start
  dateFormat YYYY-MM-DD
  axisFormat %Y-%m
  section Platform and data
  Order parts :p0, 2026-12-14, 21d
  WP0 G0 pilot, no lab needed :w0, 2027-01-04, 14d
  WP1 to WP3 platform, ledger, prior, wrist tracking :w1, 2027-01-18, 10w
  WP4 lab_v0 recording and GT validation :w4a, 2027-03-01, 5w
  WP4 lab_v1 recording and annotation :w4c, 2027-04-12, 16w
  section Methods and papers
  WP5 M5 association :w5, 2027-03-01, 28w
  WP7 M4a, M4b after GO :w7a, 2027-04-05, 12w
  WP6 M6 replay, then closed loop :w6, 2027-06-01, 22w
  WP8 plate after PUB1, M8 stretch :w8, 2027-09-06, 21w
  WP7 M7 W2G :w7c, 2027-11-01, 17w
  section Gates
  G0 :milestone, g0, 2027-01-18, 0d
  G1 :milestone, g1, 2027-04-05, 0d
  G4.1 PUB1 :milestone, g41, 2027-08-31, 0d
  G2 :milestone, g2, 2027-09-13, 0d
  G3 :milestone, g3, 2027-11-01, 0d
  G4.2 PUB2 default :milestone, g42, 2028-03-01, 0d
  G4.3 PUB3 :milestone, g43, 2028-04-03, 0d
```

Critical path (planned): parts, G0, M0 Full and GT rig, `lab_v0`, G1, `lab_v1` recording and annotation, `prereg/v1-analysis`, PUB1 and G2, closed loop, G3, PUB2. There is no slack on this path. The planning defaults are therefore: PUB2 targets the early-March-2028 venue, and the November 2027 date is a stretch used only if G2 passes on time; WS1 and WS2 are written only if their gate passed on schedule; 2 weeks of buffer are held before G1 and before PUB1; and a slip of more than 2 weeks at any gate triggers the cut order (§11) at the next Monday plan. The tightest resources are robot time for `lab_v1` (est. 120-180 h, about 150-225 h if it grows to about 300 sequences) and annotation (est. 100-150 h, two annotators).

### Publication plan

Status as of 2026-12-13. Every deadline below is unconfirmed: dates marked "inferred" extrapolate the previous edition, and every deadline is verified on the official site at each gate review before planning backwards from it.

| ID | Output (planned) | Contributions | Evidence gate | Target venue | Indicative submission | Fallback |
|---|---|---|---|---|---|---|
| PUB1 | HandoffBench and the failure-region map | C1, C2, C3; RQ1 with B1-B5 (under NO-GO also ILP bookkeeping and verify-before-act) | G1 and scored `lab_v1` baselines; G4.1 | RA-L, optionally presented at ICRA 2028; RA-L takes submissions year-round and accepted papers may be presented at a RAS conference within 270 days (reported, verify) | ≈ 2027-08-31 | another RAS conference inside the 270-day window (verify) |
| PUB2 | the method | C4, C6, C7; RQ2, RQ3, RQ5, RQ6; plate table | G2, plus G3 for closed-loop claims; G4.2 | ECCV 2028 by default, CVPR 2028 as a stretch; CoRL 2028 if the closed-loop result leads | early March 2028 (ECCV, inferred) by default; ≈ 2027-11-12 (CVPR, inferred) only if G2 passes on time | the other two venues; RA-L |
| PUB3 | W2G paper | C5; RQ4 | RQ4 criterion; G4.3 | RA-L or WACV 2029 (round 1 ≈ late June to July 2028, inferred) | ≈ 2028-04-03 | WACV 2029; under NO-GO, A1 could target WACV 2028 round 2 (≈ late August to September 2027, inferred) |
| WS1 | workshop: G0 map and measured SO-101 error | preview of C3 | G0 | ICRA 2027 workshops (verify) | ≈ March-April 2027 | RSS 2027 workshops (verify) |
| WS2 | workshop: HandoffBench v0 and the map | preview of C1, C3 | G1 | an agricultural-vision workshop at CVPR 2027 if one runs (verify) | ≈ April 2027 | IROS or ICCV 2027 workshops (verify) |
| PUB4 | optional journal paper: field transfer and plate generality | C1, C3, C6 extended | after PUB2 | an agricultural-engineering journal | 2028 or later | none |

Rules: at most two workshop papers in 2027, non-archival where possible, each on evidence from a passed gate and after checking the main venues' dual-submission rules; double-blind submissions do not name or link this repository; benchmark test GT stays withheld until PUB1 is accepted.

## 11. Work breakdown

All work packages are planned; none has started. Each task below is meant to become one GitHub issue.

| WP | Title | Modules and data | Gates | Depends on | Window (indicative) |
|---|---|---|---|---|---|
| WP0 | G0 pilot | simulator, B3, B5, B5p, M0 G0-lite, `v0_pilot` | G0 | parts | 2027-01-03 to 01-18 |
| WP1 | Rig and platform | M0.1-M0.8 Full, GT rig | G1 | WP0, lab access | 2027-01-18 to 02-28 |
| WP2 | Ledger and projection prior | M1, M2, `dpt.core` | G1 | WP1 | 2027-01-25 to 03-21 |
| WP3 | Wrist tracking | M3, B7, B11 | G1, G2 | WP1, WP2 | 2027-02-08 to 03-28 |
| WP4 | HandoffBench and GT | `lab_v0`, `lab_v1`, `synthetic_v1`, `field_v1`, metrics, baseline replay | G1, G2, G4.1 | WP0, WP1 | 2027-02-01 to 08-02 |
| WP5 | Global association | M5, B5, B9, B12 | G2 | WP2-WP4 | 2027-03-01 to 09-13 |
| WP6 | Decision and closed loop | M6, write-back, RQ5, RQ6 | G3 | WP1, WP4, WP5 | 2027-06-01 to 11-01 |
| WP7 | Learned components and W2G | M4a, M4b (after GO or GO-marginal), M7 | G2, G4.3 | WP2-WP4, G0 outcome | 2027-04-05 to 2028-02-27 |
| WP8 | Second testbed, online calibration | plate, `plate_v1`, M8 (stretch) | G3 | GO or GO-marginal, PUB1 submitted | 2027-09-06 to 2028-01-31 |
| WP9 | Papers, releases, scoop checks | PUB1-PUB3, WS1-WS2, releases | G4 | G0-G3 | whole project |

**Issue conventions.** One tracking issue per WP (`WPn: <title>`) and one task issue per item (`[WPn.m] <task>`). Labels: `wp:n`, `module:Mx`, `gate:Gy`, `type:` (task, experiment, data, adr, bug, docs, safety), `priority:must`, `priority:should`, `priority:could`, `status:blocked`. One milestone per gate (G0, G1, G2, G3, G4.1, G4.2, G4.3). The acceptance tests in a WP's definition of done are copied into the issue as checkboxes; an issue closes only through a merged PR or a gate memo. Cut order under time pressure: could-priority baselines (B6, B8-B10, B12), then M8, then field capture.

<details>
<summary>Tasks and definition of done per work package</summary>

| WP | Tasks (priority) | Definition of done |
|---|---|---|
| WP0 | WP0.1 order SO-101 kit, cameras (G, W and the V1 GT camera), ChArUco boards, PCIe USB 3 card, artificial fruit (must); WP0.2 tag `prereg/g0` (must); WP0.3 simulator with B3, B5, B5p and sanity tests; IK-feasible pre-poses and the reachable azimuth and elevation spread of wrist views per layout position with the real mount (must); WP0.4 assemble the SO-101, M0.8 lite checklist before first motion (must); WP0.5 M0.1-M0.5 G0-lite (must); WP0.6 M0.7 lite recorder, sidecars only; the LeRobot copy is built in WP1 (must); WP0.7 M0.6 lite envelope, may slip to WP1 (should); WP0.8 DROID check (could); WP0.9 layouts and V1 survey (must); WP0.10 20 approaches (must); WP0.11 replay, NIS and inflation, final maps (must); WP0.12 memo `docs/gates/G0.md`, video, slides, tag `g0/decision` (must) | memo states the outcome, the robustness verdict and the hardware-branch check; simulator sanity tests pass in CI; departures from `prereg/g0` logged in `DEVIATIONS.md` |
| WP1 | WP1.1 rig build, 30-min duty-cycle load test, sag check, rig YAML (must); WP1.2 intrinsics decision, depth-noise models (must); WP1.3 joint BA with ≥ 500 bootstrap resamples (must); WP1.4 timing experiments a-f, drift (must); WP1.5 FK error from about 200 poses, tier selection, Lite 6 ADR (must); WP1.6 envelope (should); WP1.7 recorder and dataset-card stub (must); WP1.8 full safety review, e-stop and watchdog tests (must); WP1.9 GT rig with V1, V2, plate P (must); WP1.10 MuJoCo dry-run harness (should); WP1.11 concurrent GPU smoke test, M1-A7 and M3-A6 run together (must) | M0 Full column passes; GT time ≤ 2 ms (95 % CI half-width) for G, W and V2; wrist GT pose within 0.7 mm and 0.1 deg of the cross-check, or $`\Sigma_{\mathrm{GT}}`$ measured and reported (§7); recorder integrity on 10 test episodes; Lite 6 trigger recorded; GPU smoke test within the §4 budget |
| WP2 | WP2.1 `dpt.core` SE(3), frames, records, time base (must); WP2.2 M1 detector, masks, mask-to-Gaussian (must); WP2.3 state machine with transition tests (must); WP2.4 arm gating by CPU ray casting (must); WP2.5 conservation counters (should); WP2.6 M2 projection and $`S_i`$, Jacobians checked in CI (must); WP2.7 gating, $`p^{\mathrm{vis}}`$, costs (must); WP2.8 UT switch (should); WP2.9 NEES and NIS scripts (must) | M1-A1 to M1-A7 and M2-A1 to M2-A6 run and reported; M1-A3, M2-A1, M2-A2 pass for G1 |
| WP3 | WP3.1 W detector plus gated SAM 2.1 (must); WP3.2 FK ego-motion prediction (must); WP3.3 tracklet cut rules (must); WP3.4 `predict_blur()` and `parallax()` (should); WP3.5 wrist-only 3D, close-range correction (should); WP3.6 runtime and fallback ladder (must, before WP6.8); WP3.7 B7 and B11 (could) | M3-A1 for G1; M3-A2 to M3-A6 for G2 |
| WP4 | WP4.1 fiducial fruit and jig offsets (must); WP4.2 GT pipeline (must); WP4.3 annotation protocol, double labelling (must); WP4.4 `lab_v0` (must); WP4.5 GT validation, UV-gate decision (must); WP4.6 freeze $`\mathcal{F}`$, tag `prereg/v1-design` (must); WP4.7 `lab_v1` (must); WP4.8 `synthetic_v1` (should); WP4.9 `field_v1` with permission and privacy filter (could); WP4.10 metrics in TrackEval, scoring CLI, validators (must); WP4.11 baseline replay: B3, B5, B5p (must), B1, B2a, B2b, B4 (should), rest (could); WP4.12 tag `prereg/v1-analysis` (must); WP4.13 datasheet, splits, test GT withheld (must) | GT targets of §7 met; schema validation on every episode; ≥ 1,400 paired scored events in $`\mathcal{F}`$ from ≥ 20 layouts; metric unit tests pass against toy cases and TrackEval reference outputs |
| WP5 | WP5.1 stage 1 (must); WP5.2 stage-2 ILP with AC1-AC6 and retraction (must); WP5.3 solver wrapper, HiGHS first, CP-SAT alternative (must); WP5.4 commit policy, deterministic replay (must); WP5.5 min-marginals for $`p_{\mathrm{wrong}}`$ (must); WP5.6 B5 and B5p (must), B9 (should), B12 (could); WP5.7 regime tests, val-only tuning (must) | M5-A1 to M5-A6 pass; P1 and P2 evaluated exactly as pre-registered |
| WP6 | WP6.1 target filter, re-acquisition (must); WP6.2 $`p_{\mathrm{wrong}}`$ calibration per M6-A2 on `synthetic_v1` plus pooled cross-fitted real events (must); WP6.3 $`C_{\mathrm{harm}}`$ and measured $`c_{\mathrm{look}}`$ (must); WP6.4 look-pose selection (should); WP6.5 write-back WB1-WB5 (must); WP6.6 safety invariant as unit tests (must); WP6.7 offline RC replay (must); WP6.8 closed-loop runs (must) | M6-A1 to M6-A7 pass; RQ5 and RQ6 criteria evaluated as pre-registered; M1-A6 and M6-A4 reported |
| WP7 | WP7.1 M4a with σ scaling, ≤ 2 GPU-h est. (must); WP7.2 M4a-A1 to M4a-A3 and P4 (must); WP7.3 M4b after GO or GO-marginal, ≤ 4 GPU-h est. (should); WP7.4 kill rule (should); WP7.5 M7 sweeps (should); WP7.6 RQ4 budgets (should); WP7.7 licence-separated checkpoints (must) | M4a-A1 to M4a-A3 at G2; M4b-A1 to M4b-A3 if built; RQ4 criterion |
| WP8 | WP8.1 plate design, only after GO or GO-marginal (should); WP8.2 plate version of the G0 check (should); WP8.3 `plate_v1` after PUB1 submission (should); WP8.4 one table (should); WP8.5 M8 (could) | `plate_v1` meets the `lab_v1` GT targets; exactly one plate table at G3 and none before PUB1 is submitted |
| WP9 | WP9.1 at most two workshop papers (could); WP9.2 PUB1 (must); WP9.3 benchmark release with DOI, datasheet, checksums (must); WP9.4 PUB2 (must); WP9.5 PUB3 (should); WP9.6 code release with `CITATION.cff`, model cards, reproduction scripts (must); WP9.7 monthly scoop check in `docs/scoop-log.md` (must); WP9.8 test GT release after PUB1 acceptance (should); WP9.9 pre-push check before every push to a public branch: no tracked file names a person or lab other than paper authors or holds personal data; non-compliant files are removed or revised first, except files pushed before this README, which are left to the owner; a history rewrite is the owner's decision (ADR-007) (must) | the G4 checklist passes for each paper |

</details>

## 12. Repository layout and engineering conventions

Mostly planned. Exists as of 2026-12-15, pre-hardware and tested on synthetic or fake data only: `pyproject.toml` and `uv.lock`; `CHANGELOG.md` and `DEVIATIONS.md`; `dpt/core/` (SE(3), camera, statistics, URDF forward kinematics); `dpt/prior/` (M2, first order); `dpt/assoc/` (M5 stage 1); `dpt/platform/` (SO-101 kinematics and reach study, joint BA, capture layer, sidecar recorder); `dpt/cli/` (`python -m dpt.cli.record`); `sim/g0/`; `tests/`; `hardware/so101/` (pinned URDF, nominal D405 mount) and `hardware/bom_g0.csv`; and `docs/gates/`, `docs/prereg/`, `docs/safety/`. There is no LICENSE, CI or `.github/` yet. Recorded data never live in git: raw recordings go to a local `dpt-data/` root (§5) and releases to the Hugging Face Hub and Zenodo (§7).

```text
multiple-camera/   README.md, LICENSE (Apache-2.0, proposed), LICENSE-DATA.md (CC BY 4.0, proposed), CITATION.cff,
                   CHANGELOG.md, CONTRIBUTING.md, DEVIATIONS.md, pyproject.toml, uv.lock, .github/ (CI, issue and PR templates)
  dpt/             core/ platform/ (M0) ledger/ (M1) prior/ (M2) wrist/ (M3) learned/ (M4) assoc/ (M5) decision/ (M6)
                   w2g/ (M7) online_calib/ (M8) runtime/ (one module per process) cli/ (dpt-record, dpt-replay, dpt-eval)
  sim/             g0/ (numpy G0 simulator), helios/ (synthetic_v1), mujoco/ (SO-101 dry runs)
  bench/           handoffbench/ (loaders, validators, manifests), metrics/ (TrackEval extension), baselines/ (b01 to b12), scoring/
  experiments/     conf/ (Hydra configs per RQ and ablation), rq1/ ... rq6/ (outputs not committed)
  hardware/ tests/ tools/ docs/    bom.csv, CAD, rig and board files; unit, property, synthetic_e2e, manual hardware tests;
                   scoop, licence and privacy checks; adr/, gates/, prereg/, datasheet/, model_cards/, safety/, scoop-log.md
```

<details>
<summary>Engineering conventions (runtime, stack, style, config, frames, data versioning, commits)</summary>

| Topic | Convention (planned) |
|---|---|
| Runtime (ADR-025) | Python 3.12 or newer (required by LeRobot 0.7.x, [pyproject](https://github.com/huggingface/lerobot/blob/main/pyproject.toml)); no ROS 2 in v0, revisited if planning needs collision checking beyond keep-out boxes, the rig becomes multi-host or a ROS 2 stack must be reused; `core` stays a ROS-agnostic library |
| Stack | [LeRobot](https://github.com/huggingface/lerobot) (commit pinned) for arm I/O, teleop and the dataset writer only; own capture layer on pyrealsense2 and pyorbbecsdk2, because LeRobot's RealSense class stamps frames with `perf_counter()` after post-processing and does not read SDK metadata or the depth scale ([source](https://github.com/huggingface/lerobot/blob/main/src/lerobot/cameras/realsense/camera_realsense.py)); V4L2 for UVC; [placo](https://github.com/Rhoban/placo) IK with [ikpy](https://github.com/Phylliade/ikpy) as an FK cross-check; OpenCV calib3d plus own BA on `scipy.optimize.least_squares`; shared-memory rings and pyzmq; MuJoCo dry runs; rerun visualisation |
| Environment and style | [uv](https://github.com/astral-sh/uv) with a committed lock; extras `realsense`, `orbbec`, `gpu`, `sim`, `agpl` (never in the default install); [ruff](https://github.com/astral-sh/ruff) through [pre-commit](https://github.com/pre-commit/pre-commit); [pyright](https://github.com/microsoft/pyright) strict for `core`, `prior`, `assoc`, `decision` |
| Config and tracking | [Hydra](https://github.com/facebookresearch/hydra) dataclass schemas; [MLflow](https://github.com/mlflow/mlflow) file store logging commit, lock hash, resolved config, dataset revision and seeds; `core` replays deterministically |
| Frames and units | `T_a_b` maps frame b into frame a; variables `T_G_W`, `Sigma_X`; SI units (m, rad, s; int64 ns); poses as 4x4 row-major float64, no Euler angles in files; depth as 16-bit raw device units plus `depth_scale_m` (ADR-031) |
| Data versioning | Hub dataset revisions plus committed sha256 manifests; [DVC](https://github.com/iterative/dvc) only if local raw recordings need it |
| Commits and PRs | [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/) scoped by module or WP (`feat(m5): add retraction variable`); branches `wpN/short-topic`; PRs list the issue, acceptance tests touched, test evidence, data or licence impact and an ADR link; merge needs green CI and one review (a solo maintainer uses the checklist plus a 24 h cool-off) |

</details>

**Tests.** In CI: math unit tests (M2-A1 Jacobians, SE(3) round trips, χ² band tables, covariance propagation against Monte Carlo), logic tests (M1 transitions, M5-A1, M5-A2, M6-A3, conservation counters), property-based invariants (AC1-AC6 on random windows; write-back never loses a fruit silently), one synthetic end-to-end episode through M1-M6 and the metrics with fixed expected numbers, the G0 simulator sanity tests, and metric checks against hand-computed toy cases and TrackEval reference outputs. On the workstation: GPU smoke tests and runtime budgets (M1-A7, M2-A6, M3-A6, M5-A5, M6-A5, logs attached to the PR) and manual hardware checks recorded in `docs/safety/`.

**CI.** GitHub Actions on every PR, CPU only (`lint`, `types`, `unit`, `synthetic-e2e`), under 10 minutes. No self-hosted runner on this public repository, following GitHub's [guidance](https://github.com/github/docs/blob/main/data/reusables/actions/self-hosted-runner-security.md) that forks can run code on them through pull requests. A monthly job runs the licence check and opens the scoop-check issue.

**Versions.** Code: SemVer tags `vX.Y.Z`, 0.x until PUB1. HandoffBench: `hb-vMAJOR.MINOR.PATCH`, mirrored as Hub revisions (MAJOR when test GT, splits or a metric definition change; MINOR when sequences are added; PATCH for errata that leave scores unchanged); every score cites the benchmark and metric-code versions. Prediction files carry a `schema_version`. Pre-registration tags are never moved; gate tags are `gN/decision` and `g4.N/submitted`.

## 13. Budget and bill of materials

Nothing has been bought. Only the SO-101 parts total is verified, from the [official BOM](https://github.com/TheRobotStudio/SO-ARM100); every other price is an estimate (est.) from vendor listings or search snippets and will change.

| Minimal tier item | Qty | USD | Status |
|---|---|---|---|
| SO-101 parts for follower and leader (12 STS3215 servos, 2 driver boards, cables, 2 power supplies, clamps, screwdrivers); follower only: 121.94 | 1 set | 229.88 | verified |
| 3D printing (filament or service) | 1 | 50-100 | est. |
| RealSense D405 (W) | 1 | about 270 | est. |
| RealSense D435i or Orbbec Gemini 336 (G) | 1 | 230-400 | est. |
| 32x32 UVC module (W fallback) and 1 MP global-shutter UVC module, OV9782 class (shutter comparison) | 2 | 108-140 | est. |
| PCIe USB 3 card with independent controllers; high-flex USB-C 3.x wrist cable ≤ 2 m (or an active cable) with service loops at each joint, strain relief, clips | 1 set | 70-120 | est. |
| Tripod or 4040 frame for G; 3 rigid ChArUco boards (anchor, wrist-scale, flag) | 1 set | 110-230 | est. |
| Mock-ups and potted strawberries; flicker-free LED panel | 1 set | 140-280 | est. |
| E-stop, contactor or relay, microcontroller and LED | 1 set | 30-60 | est. |
| GT cameras V1 (1080p) and V2 (overhead, global shutter preferred), mounts, marker plate P | 2 | 150-450 | est. |
| 2 spare STS3215 7.4 V servos | 2 | 27.78 | derived from the verified 13.89 unit price |
| Backup disk ≥ 8 TB | 1 | 150-250 | est. |
| GPU workstation | 1 | excluded | assumed available (model to confirm) |
| **Total** | | **about 1,570-2,560** | est. |

With the GT cameras, spares and backup, the minimal tier exceeds the 1.8k USD guideline; the G camera, the V2 shutter type and the board substrate are the main levers. Annotation (100-150 h, est., §10) is not included; whether it is paid is an open question (§19).

**Upgrade tier** (all est.): UFactory Lite 6, 3,000-4,400, only if the Lite 6 trigger fires (§5, ADR-029; vendor and reseller listings unverified); 6 x STS3215 12 V servos and a 12 V 5 A supply, 100-150, if the payload or sag test fails; a spare D405, about 270; a second static or GT camera, 230-400; precision ChArUco boards (glass or aluminium composite), 150-300, if calibration fails on board flatness; a field kit (tripod, pole mount, battery, rugged board, case), 100-200, for the optional field subset.

Supply notes: RealSense was spun out of Intel in July 2025 and an acquisition by Cognex was announced in September 2026 ([Wikipedia](https://en.wikipedia.org/wiki/RealSense)), so the D405 is bought early and the Gemini 336 is kept as the G alternative (ADR-026). librealsense now lives under the [realsenseai organization](https://github.com/realsenseai/librealsense); SDK versions are pinned in the lock file.

## 14. Risks and mitigations

Likelihood (L) and impact (I) are low, medium or high (est.). The register is reviewed monthly and at every gate; a risk whose trigger fires gets a `type:adr` issue within one week. Runtime failure modes are listed separately as FM1-FM11 (§6).

| ID | Risk | L / I | Early signal or trigger | Mitigation | WP |
|---|---|---|---|---|---|
| R1 | Geometry saturates: B3/B5 are near-perfect, no failure region worth a learned matcher | M / H | $`W^{*}`$ < 2.0 % at G0; 0 of 16 real wrong twins with NIS in band | pre-registered NO-GO path keeps a publishable core: benchmark, map (C3), ILP bookkeeping, verify-before-act, W2G | WP0, WP9 |
| R2 | Harmful-twin share too low for RQ6 to matter | M / M | few planted harmful neighbours confused at G0; low prevalence in `field_v1` | measure, never assume; WTR_harm and WTR_benign always separate; field-weighted reporting; ledger damage still scored | WP4, WP6 |
| R3 | SO-101 FK error or backlash too large | M / H | §5 Lite 6 trigger: (A) $`\eta_{FK} \ge 0.5`$ with FK r95 ≥ $`0.4\,d_{\min}`$, or (B) contact error > 10 mm with oracle IDs | mitigations first, tiered FK model, then the Lite 6 by ADR (est. 3.0-4.4k USD) | WP1 |
| R4 | D405 supply or SDK support changes | M / M | lead time > 3 weeks, delisting, stalled SDK releases | order early; own capture layer behind one interface; pinned SDK; Gemini 336 (G) and UVC (W) fallbacks | WP0, WP1 |
| R5 | Wrist blur and close-range depth dropout | H / M | recall or mask IoU falls with speed; D405 holes near minimum range | measured envelope sets the speed schedule; blur gates M3; global-shutter comparison; slow final approach | WP1, WP3 |
| R6 | GT leakage, or GT that depends on FK | M / H | accuracy drops when markers are inpainted; GT pose error correlates with the FK residual | FK-free GT from V1 and V2; inpainting with released masks; UV gate; leakage audit | WP4 |
| R7 | Artificial fruit not realistic enough | M / M | detector trained on mock-ups fails on potted plants; NIS differs by mock-up | potted strawberries in `lab_v1`; `field_v1` as OOD test; results per mock-up type | WP4 |
| R8 | Scooped by concurrent work | M / H | monthly check finds fixed-to-wrist handoff with a kinematic prior or a harmful-swap risk metric | ADR within a week of any overlap; differentiate on benchmark, FK-free GT and harmful-swap risk; move a workshop version earlier | WP9 |
| R9 | Agriculture is not accepted as the main testbed (charter change) | M / M | charter decision | the plate becomes primary with the same rig and code; surgical variant only under the conditions in §15 | WP8 |
| R10 | Compute is short | M / M | wrist cycle > 66 ms; slow renders; solver P95 > 50 ms | GPU budget with a fallback ladder; CPU reserved for the solver; smaller `synthetic_v1`; training time boxes | WP3, WP5, WP7 |
| R11 | Budget is tight | M / M | quotes above the minimal tier | minimal tier about 1.6-2.6k USD (est., §13), above the 1.8k USD guideline; the G camera, V2 and board substrate are the levers; no step depends on a grant; staged purchases; Lite 6 only by trigger | WP0, WP1 |
| R12 | Field access and seasonality | M / L | no written permission by April 2027 | field subset optional and off the critical path; mock-ups run year-round; `field_v1` may move to 2028 | WP4 |
| R13 | Bandwidth, dilution by the second testbed | H / H | two consecutive weeks behind plan; plate work before PUB1 | plate only after GO or GO-marginal and after PUB1, one table; must / should / could cut order; B6-B12 may slip to PUB2 | all |
| R14 | Annotation capacity | M / M | κ < 0.90 on `lab_v0`; backlog > 2 weeks | rendered-mask proposals; second annotator before `lab_v1`; any cut in double labelling logged in `DEVIATIONS.md` | WP4 |
| R15 | `lab_v1` underpowered | M / H | projected < 1,400 paired scored events in $`\mathcal{F}`$; fewer events per sequence than planned; WTR in $`\mathcal{F}`$ < 2.5 % | add focus sequences first (up to about 300 sequences in total, est.); synthetic fallback for the kill rule; report CIs and joint power, not only p-values | WP4 |
| R16 | Licence contamination of defaults | L / H | scan flags an AGPL import or non-commercial data in a default checkpoint | permissive default stack; AGPL only in separate processes; separate non-commercial checkpoints; scan at every G4 | WP7, WP9 |
| R17 | Public-repository hygiene | H / M | personal data or non-compliant documents in the tree or its history | pre-push check (WP9.9) before every push; non-compliant files are revised or removed; for files pushed before this README, removal and any history rewrite are the owner's decision (ADR-007) | WP9 |
| R18 | Safety incident: pinch, collision or damage | L / H | near-miss log entries; watchdog trips | speed limits, e-stop contactor, 200 ms watchdog, MuJoCo dry runs, two people for first runs (§17) | WP1, WP6 |
| R19 | Parts arrive late and G0 slips | M / M | parts not delivered by day 1 | order early; G0 shifts as a block; provisional-decision rule | WP0 |
| R20 | Dataset hosting limits or cost | L / M | Hub or Zenodo limits for 1.2-2.1 TB (est.) | check limits before `lab_v0`; Zenodo holds annotations, calibration and a manifest pinned to a Hub revision | WP9 |
| R21 | Data loss or full disk | L / H | free space < 20 %; last verified backup older than 24 h | nightly verified backup; recorder refuses to start below 200 GB free | WP1, WP4 |

## 15. Alternatives and pivots

An internal, AI-assisted scenario comparison (December 2026; LLM-agent proposers and adversarial verifiers, three LLM judging lenses; not an external or human review) asked whether another application fits the idea better than fruit harvesting. Verdict: harvesting stays the main line (medium confidence).

<details>
<summary>Scenario comparison table</summary>

| Scenario | Cameras | Outcome | Main reason |
|---|---|---|---|
| Fruit harvesting (strawberry, truss tomato) | fixed + wrist | **chosen** | the only candidate with quantitative evidence that a close second camera matters; robotics-native; runs year-round on mock-ups with no partner or ethics approval on the critical path; lowest scoop risk. Caveat: the evidence shows that a second camera helps reaching, not that identity is the bottleneck |
| Surgical needle ledger | room cameras + robot-held endoscope | conditional pivot | higher stakes, but the views do not overlap so the FK handoff does not transfer; needle detection from room cameras unproven; needs a surgical partner and ethics approval; a patent family on camera-based monitoring of object flow in surgery narrows novelty (seen only in search snippets, UNVERIFIED) |
| Assembly: "which screw is done" | ego + fixed + wrist | second testbed or pivot | multi-camera necessity rated low: a three-view module already beats single-view inspection for improperly fastened screws ([2509.23815](https://arxiv.org/abs/2509.23815)); assembly state is modelled from video ([OCWM](https://arxiv.org/abs/2612.10137)) |
| Lab sample custody; sterile-processing trays; dermatology close-ups | fixed + wrist; total-body imaging + robot | not chosen | tags and slot bookkeeping already solve sample identity and a fixed + wrist object memory exists ([GraphGit](https://arxiv.org/abs/2612.13192)); a robotic tray system already reports high perception accuracy ([2602.01679](https://arxiv.org/abs/2602.01679)); a multi-robot scanner already plans the camera per mole ([2609.10169](https://arxiv.org/abs/2609.10169)) and patient data need ethics approval |
| Microscopy; wrong-level spine surgery; warehouse picking | various | dropped or not evaluated in depth | microscopy already uses one microscope on a motorised stage, and its open problem is when and where to image ([2512.14930](https://arxiv.org/abs/2512.14930)), not cross-view identity; wrong-level spine surgery was not evaluated in depth (no verified error figures); identical-item swaps are usually harmless and [ARMBench](https://arxiv.org/abs/2303.16382) covers identification |

</details>

**Pivot rules.**

- **Main testbed changes away from agriculture** (a charter decision): the 3D-printed clip or push-pin plate becomes primary on the same rig and code, and the G0 logic is re-run on it (pitch plays the role of twin spacing, $`D`$ sets the global depth noise).
- **Surgical needle-ledger variant**: only if all three hold: the project re-targets medical-imaging venues; a surgical partner commits; its own 2-week pilot passes (port-view needle-event recall ≥ 80 %, and an endoscope + manual-count baseline misclassifies ≥ 25-30 % of planted losses). Running it in parallel is not recommended: it is a different tracking problem.
- **Second testbed**: only after GO or GO-marginal; its purpose is generality, not motivation; no plate table before PUB1 is submitted and exactly one by G3.
- **G0 NO-GO**: the project continues as benchmark + failure-region map + ILP bookkeeping + verify-before-act + W2G; A1 becomes a natural first paper if a computer-vision-first paper is chosen.

**Plate testbed (planned).** 20-40 identical clips or push-pins in a vertical 3D-printed pegboard (est.) at pitch 1.0, 1.5 and 2.0 x head diameter; the hidden attribute is SEATED, UNSEATED or LOCKED, shown by a witness band that G sees at its oblique angle while the wrist sees only identical heads (a pilot will verify this); harm is acting on a SEATED or LOCKED pin or knocking out a neighbour; events are remove, insert, press and knocked loose. V1 behind the plate reads hole-index markers (identity is the hole, so a reinserted pin is a new instance) and pin protrusion; CAD hole positions plus a board on the plate frame give 3D; no marker leakage is expected. Rig, code (M0-M6), metrics, schema and statistics stay the same. The one planned table: `plate_v1`, about 40 sequences x 8 events over pitch (3) x $`D`$ (0.6, 1.5 m) x speed (2) = 12 cells; B3, B5, B11, ours and the oracle; HS@1, WTR split, RAL, LS; estimates with CIs clustered by plate configuration, no new confirmatory hypotheses.

<details>
<summary>Earlier alternatives A1-A3</summary>

| ID | Earlier alternative | Core idea | Choose it when | Main risk |
|---|---|---|---|---|
| A1 | "Two Eyes, One Label" | W2G-first computer-vision paper: arm sweeps let the wrist camera label partially visible fruit for the fixed camera, with propagated uncertainty and an active-label queue | a computer-vision-first label-efficiency paper is chosen, robot hardware is limited, or G0 = NO-GO | modest novelty (cross-view pseudo-labels are established); workshop or letter-class ceiling |
| A2 | "ArmPass" | apple fruiting wall with a fixed camera: measured wrist envelope, fixed-camera tracks kept alive while the arm passes, wrist servoing for the final approach | an orchard partner and apple access exist, or a systems paper with cycle-time numbers is wanted | arm masking is precedented; any cycle-time saving must be measured; seasonal and partner-dependent |
| A3 | "Glance, Peek, Pick" | cluster crops: the ledger plus a generative belief over hidden fruit decides where the wrist should peek before a pick | year-2 work after HandoffBench exists | low feasibility in year 1; gains may be marginal |

</details>

Rejected earlier: forecasting fruit motion under wind or contact (weak need for multiple cameras) and kinematics-gated fixed + wrist fusion for continuous apple harvesting as a stand-alone system (low novelty; its measurable parts live on in A2).

## 16. Related work and positioning

| Work | What it does | Difference from DPT | Role here |
|---|---|---|---|
| [Robofruit](https://arxiv.org/abs/2301.03947) | strawberry picking head with co-mounted cameras; projects the selected target into the other cameras and keeps that single association during motion | DPT has a static and a kinematically posed moving camera, many look-alikes, births, deaths, re-acquisition and a multi-pick ledger | B3 |
| [HarvestPoint-ACT](https://arxiv.org/abs/2608.18446) (2026) | wrist-only D405 with an ACT policy; conservative mask-overlap + 3D-distance rule; last harvest point kept as stale; re-ranks after each attempt | no fixed camera, no cross-view identity | B4, B2b |
| [Detect2Grasp](https://arxiv.org/abs/2501.19395) (2025) | global D435i on a pan-tilt unit plus a small camera between the fingers of a Lite 6; servos to the most-centred detection | identity is implicit; its stated future work (base and tip cameras together) is DPT's setting | B1; motivation |
| [Seol 2026](https://arxiv.org/abs/2611.07293) | global RGB-D for harvest ordering, end-effector camera for close range; global coordinates kept throughout | no re-association between views | B2a |
| [CLASP](https://arxiv.org/abs/2609.18051) (2026) | blueberry clusters: eye-to-hand global camera + eye-in-hand D435; clusters re-initialised per scan | DPT keeps persistent cross-view identities across scans and picks | motivation (depth vs range) |
| [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) | dual-arm apple robot with one frame-fixed ToF camera (80.0 % per-attempt success over 1,738 arm cycles); argues eye-in-hand brings blur and depth degradation | DPT measures the wrist envelope instead of assuming it | counter-argument; RQ5 |
| Single-target fusion or switching: [Beldek 2025](https://arxiv.org/abs/2502.12406), [Cuevas-Velasquez 2018](https://arxiv.org/abs/1803.02285), [Zarei 2025](https://arxiv.org/abs/2510.05536), [Flandin et al. 2000](https://ieeexplore.ieee.org/document/846442), [Lippiello et al. 2007](https://doi.org/10.1109/TRO.2006.886832) | fuse or switch fixed and wrist views for one target | no identity reasoning among look-alikes; no births or deaths | B8, B9; evidence |
| Agricultural MOT: [MOT-DETR](https://arxiv.org/abs/2311.15674), [MinkSORT](https://arxiv.org/abs/2307.05219), [Rapado-Rincon et al. 2022](https://arxiv.org/abs/2211.02760) (3D); [AgriSORT](https://arxiv.org/abs/2309.13393) (2D, camera-motion compensated) | fruit tracking from one moving robot-mounted camera | one moving camera, no cross-view handoff | B7 |
| Cross-view MOT, multi-view instance association and ego-exo correspondence: [DIVOTrack](https://arxiv.org/abs/2302.07676), [MessyTable](https://arxiv.org/abs/2007.14878), [Ego-Exo4D](https://arxiv.org/abs/2311.18259), [O-MaMa](https://arxiv.org/abs/2506.06026), [VGGT-Segmentor](https://arxiv.org/abs/2604.13596) | identity across moving views; association of possibly identical, stacked and occluded instances across views (MessyTable); ego-exo mask correspondence | no kinematic chain linking the views; ego-exo methods mostly answer single queries | B6; CVIDF1 and CVMA |
| [MVTracker](https://arxiv.org/abs/2508.21060), [He et al. 2022](https://arxiv.org/abs/2202.12557), [HortiBot](https://arxiv.org/abs/2403.15306), [Active Observation](https://arxiv.org/abs/2611.30658) | multi-view point tracking with known poses; motion reshaped to avoid self-occlusion; an extra arm as active-perception head or observer | points not identities; different hardware strategies | possible M3 component; alternative designs |
| [GraphGit](https://arxiv.org/abs/2612.13192) (Dec 2026) | fixed D435i + wrist fisheye; versioned scene graph with Gaussian positions and track states; counts objects in an opaque bin | no kinematically linked association among dense look-alikes, no propagated calibration uncertainty, no handoff metrics | closest 2026 neighbour on the memory side; narrows non-claims |
| [MaskHarness-WAM](https://arxiv.org/abs/2609.19974) (2026) | manipulates identical-looking objects in order; a verified global-view mask grounds identity, wrist views add geometry | identity held by a policy-level harness, not by cross-view association with a kinematic prior | closest example of the optional policy baseline |
| [ConsisX](https://arxiv.org/abs/2611.30308) (Nov 2026) | vision-language-action policy with environment and wrist cameras; places entities from both views in a shared 3D frame estimated by a pretrained 3D model (VGGT-Ω) to reduce cross-view incorrect association | the association is an explicit module inside the policy (soft cross-view matches, then one-to-one entity pairs), but it is trained only through the action loss and judged only by task success; geometry is estimated from images, not given by FK; no ledger, births, deaths or handoff metrics | concurrent; closest 2026 neighbour on the association side |
| [Sight](https://arxiv.org/abs/2611.39515) (Nov 2026) | post-training that grounds which arm acts on which target among distractors; the head and active-wrist views supervise target and end-effector regions | the language condition names the executing arm and a distinguishable target, which enters the policy as region priors and attention supervision, not as explicit cross-view association | concurrent; adjacent |
| [Ren et al. 2026](https://arxiv.org/abs/2611.00978) | a fixed camera selects the target and predicts the support point the wrist camera should observe; the wrist detection is bound to it by a gated association test, with the wrist pose taken at exposure time | one target; no look-alike evaluation and no decision driven by association uncertainty reported (its language layer asks a clarifying question when the instruction is ambiguous) | single-target precedent in the B3 family; non-claim |
| [RayWrist](https://arxiv.org/abs/2612.14342) (Dec 2026), [EyeRobot 2.0](https://arxiv.org/abs/2610.03710) (2026) | RayWrist completes missing wrist-view features for a frozen policy from the retained camera views, guided by robot-camera geometry; EyeRobot 2.0 replaces wrist cameras with one fixed stereo camera whose fixation it synthesizes by warping the images | features or viewpoint control, not identity | alternative designs |
| [MV-RoboBench](https://arxiv.org/abs/2510.19400) (2025) | benchmark of multi-view spatial reasoning for vision-language models in robotic scenes | multiple-choice questions over several views, not identity tracking; on its cross-view matching task the best model (Gemini-2.5-pro) reaches 39.50 % accuracy against 95.02 % for humans | evidence that generic models do not solve cross-view identity |
| [Ledger](https://arxiv.org/abs/2609.34554) (Sep 2026) | external object memory ("the ledger") for a vision-language-action policy, built from a tracker and a captioner and read by a planner | same word, related idea: its ledger is an explicit per-object record (image tracks and events such as an object being covered) built from one fixed camera in simulation, with no covariance or cross-view association; DPT's ledger is a per-fruit geometric state with covariance kept by the fixed camera | shares the name; adjacent on the memory side |
| Human designation by gaze, pointing or an egocentric view: [Shafti et al. 2018](https://arxiv.org/abs/1809.08095), [FAM-HRI](https://arxiv.org/abs/2503.16492), [GAMMA](https://arxiv.org/abs/2601.05336), [Gaze2Act](https://arxiv.org/abs/2605.30282), [EDITH](https://arxiv.org/abs/2606.10276), [HABIT](https://arxiv.org/abs/2606.31682), [MIGU](https://arxiv.org/abs/2609.24995), [IAE](https://arxiv.org/abs/2610.12157), [HEIR](https://arxiv.org/abs/2611.17238); gaze and egocentric video recorded during shared autonomy: [HARMONIC](https://arxiv.org/abs/1807.11154); asking back or for help under ambiguity or uncertainty: [Sibirtseva et al. 2018](https://arxiv.org/abs/1801.08760) (verbal requests disambiguated by visualisation), [KnowNo](https://arxiv.org/abs/2307.01928) | a person indicates the target by looking, pointing, speaking or wearing a camera (several use smart glasses), and the robot grounds it; some ask back when unsure, and some separate similar or identical candidates | the cue comes from the person, not from a kinematically linked camera; with a worn camera, identity rests on registration, cross-view matching or appearance | out of scope (§3 covers one fixed and one wrist camera); prior art for any later designation extension |
| [Velasquez et al. 2026](https://arxiv.org/abs/2612.04687) | apple picking from demonstration with an in-hand camera and ToF | no static-camera ledger | concurrent; re-checked monthly |
| [PATHoBot](https://arxiv.org/abs/2010.16272) | glasshouse trolley with a camera array and an arm | has both camera types; no released cross-view fruit-identity labels found | precedent (non-claim) |
| [Pauwels et al. 2014](https://doi.org/10.1109/IROS.2014.6942936) | real-time pose tracking of many objects with an imprecisely calibrated moving RGB-D camera | read at abstract level only (UNVERIFIED); full text before any paper | precedent |
| [Exo2EgoPolicy](https://github.com/hritam-98/exo2egopolicy) (repository title "Geometry-Aware Policy Transfer from Exocentric Human Demonstrations"; venue UNVERIFIED) | exocentric-to-egocentric pose translation for one hand-object pair under unknown extrinsics | DPT's extrinsics are known but noisy (FK, hand-eye, latency), with many look-alikes | related work |

**Method lineage.** Cited only as related work and method lineage; no affiliation or endorsement is implied.

| Work | Idea DPT builds on | What changes in DPT |
|---|---|---|
| [Yin & Collins, CVPR 2008](https://doi.org/10.1109/CVPR.2008.4587542) | tracking and re-detection after occlusion in airborne video with large camera motion: local mode-seeking, then global search when tracking fails | the wrist camera's motion is known from FK up to calibrated noise, so re-detection is guided by a kinematic prior (M3) |
| [Bise, Yin & Kanade, ISBI 2011](https://doi.org/10.1109/ISBI.2011.5872571) | global data association for cell tracking: tracklets linked by selecting a globally consistent hypothesis set, posed as MAP and solved by linear programming | hypotheses span a static and a moving view at once, with exclusivity, wrist-only births and portal deaths (M5); min-cost flow rejected because simultaneous views break the flow structure |
| [Leal-Taixé et al., CVPR 2012](https://is.mpg.de/publications/lealponscvpr2012) | multi-view multi-target tracking as one global optimisation, solved by branch-and-price | views are fused per frame first (M1 ledger, bipartite matching in M5 stage 1), so only a small window ILP remains (M5 stage 2) |
| [Kohli and Torr](https://ora.ox.ac.uk/objects/uuid:26452a16-6478-4191-a1db-3aeed392488e) | min-marginals of a MAP labelling as a measure of uncertainty | min-marginals of the window ILP give $`p_{\mathrm{wrong}}`$ for verify-before-act (M6) |
| [SuperGlue](https://arxiv.org/abs/1911.11763) | assignment with a dustbin for unmatched points | stage-1 matching with dustbins for missed entries and new detections (M5) |
| [SplitDiffGrasp](https://github.com/hritam-98/SplitDiffGrasp) ("Fixed Reality, Diffused Possibility", ECCV 2026 per its repository) | multi-view encoder pretrained with cross-view contrastive alignment over depth views | M4b may adapt the recipe to instance-level fruit embeddings; no reuse of its weights is claimed |

**Positioning.** DPT joins three lines of work that have stayed separate. Global + wrist harvesting systems show that a close second camera helps reaching, but carry the target by re-detection, stale coordinates or single-target back-projection. Cross-view tracking and ego-exo correspondence handle identity across views, but ignore the kinematic chain that ties a wrist camera to a fixed one. Global data association from cell tracking supplies births, deaths and gaps for many look-alikes, but was built for a single camera. DPT's claim is narrow: calibrated, kinematically linked association between a static and a moving camera among look-alikes; a benchmark, metrics and failure-region map that measure identity handoff directly; and a decision rule that acts on the association's own uncertainty. If G0 shows that geometry suffices, the benchmark, the map, the ledger bookkeeping and the calibrated verify policy still stand.

<details>
<summary>Components, tools and datasets</summary>

[Harvey](https://arxiv.org/abs/1810.11920) (eye-in-hand only: a long-range scene view, then a close view; B10); a [robotic apple harvesting system](https://arxiv.org/abs/2203.00582) (2022) fusing two platform-mounted D435i cameras through the extrinsic transform (static multi-camera precedent); a [3D tracking comparison](https://arxiv.org/abs/2404.12963) for greenhouse robotics (B7 family); learned association solvers by [Brasó and Leal-Taixé 2020](https://arxiv.org/abs/1912.07515) and [Luna et al. 2022](https://arxiv.org/abs/2201.06311) (B12); [SAM 2](https://arxiv.org/abs/2408.00714) (M3, B7, B11) and [SuperGlue](https://arxiv.org/abs/1911.11763) (dustbin matching, B5 variant); wrist + third-person policy learning in [Look Closer](https://arxiv.org/abs/2201.07779) and [Hsu et al. 2022](https://arxiv.org/abs/2203.12677) (feature fusion, not identity); hand-eye and latency calibration in [EasyHeC](https://arxiv.org/abs/2305.01191), [AnchorHEC](https://arxiv.org/abs/2611.02884), [SyncHeC](https://arxiv.org/abs/2611.02999) and [MEMS-HEC](https://arxiv.org/abs/2612.06050) (M0 tools, non-claims); robot-aware perception in [Know Thyself](https://arxiv.org/abs/2107.09047) and cross-camera self-supervised labels in [MCSSL](https://arxiv.org/abs/2102.03442) and [Zeng et al. 2017](https://arxiv.org/abs/1609.09475) (non-claims, W2G precedents); same-fruit matching across dates in [Matos et al. 2026](https://arxiv.org/abs/2602.04722) and [Fusaro et al.](https://arxiv.org/abs/2411.07799) (M4b constellation feature); [DARP](https://arxiv.org/abs/2608.31002) (2026), a dual eye-in-hand RGB-D-IR dataset with joint states (dataset neighbour of C1, no static camera); [OrchardBench](https://arxiv.org/abs/2607.06337), an orchard simulator (optional for A2).

</details>

<details>
<summary>Concurrent-work check (run 2026-12-13, updated 2026-12-14; repeated monthly)</summary>

Queries ran on arXiv (newest first) and a web search. *Eye-in-hand eye-to-hand fruit or camera; eye-in-hand harvesting; wrist camera fruit:* CLASP, an eye-in-hand spectral-sensing strawberry system ([2606.28555](https://arxiv.org/abs/2606.28555)), AnchorHEC, SyncHeC, MEMS-HEC, Active Observation, DARP, Velasquez et al., an orchard pruning policy ([2609.24906](https://arxiv.org/abs/2609.24906)) and OrchardBench; verdict: no threat, DARP is a dataset neighbour. *Identical or look-alike objects, robot manipulation, identity:* MaskHarness-WAM, an event-linked memory for VLAs ([2612.08651](https://arxiv.org/abs/2612.08651)), a memory benchmark with look-alike distractors ([2611.30047](https://arxiv.org/abs/2611.30047)) and GraphGit (full text read); verdict: adjacent, since identity among identical objects is active in 2026 at the policy and memory level, which narrows the non-claims. *Wrist camera identity handoff; cross-view association robot wrist camera; global camera wrist camera harvesting; fixed + wrist instance association with a kinematic prior:* no matching work (corrected on 2026-12-14, below).

**Update 2026-12-14.** A second sweep, run while checking whether the camera paired with the wrist camera could be a robot head camera or a person's smart glasses instead of a fixed camera, found work this check had missed. *Adjacent:* [ConsisX](https://arxiv.org/abs/2611.30308) and [Sight](https://arxiv.org/abs/2611.39515) handle look-alike or distractor targets across environment or head views and wrist views inside a policy. *Overlap (single target):* [Ren et al. 2026](https://arxiv.org/abs/2611.00978) binds one target from a fixed to a wrist camera with a gated association test. *Also new:* [RayWrist](https://arxiv.org/abs/2612.14342) and [EyeRobot 2.0](https://arxiv.org/abs/2610.03710) (alternative designs), [MV-RoboBench](https://arxiv.org/abs/2510.19400) (evidence), [Ledger](https://arxiv.org/abs/2609.34554) (shares the name; adjacent on the memory side), and designation from a person's gaze, pointing or egocentric view, with prior art cited here from 2018 to November 2026 (table above; also intent forecasting from egocentric gaze in [GazeWAM](https://arxiv.org/abs/2612.06653), December 2026). Verdicts: adjacent for ConsisX and Sight; overlap, for one target only, for Ren et al. 2026, which triggers ADR-069 (§18). DPT's narrow claim (§3) stands; single-target fixed-to-wrist binding is now listed among the non-claims.

</details>

## 17. Ethics, safety, data and licensing

**Field work** (optional, planned; no robot goes to the farm): written permission from the farm owner before any capture, stating dates, areas, equipment (tripod camera, handheld or pole-mounted wrist camera, calibration board), what is recorded and released, and whether the farm may be named; the farm and its region are never named without permission, and GPS and other location metadata are stripped; capture outside opening hours where possible, no picking or plant damage unless permitted, damaged produce paid for; before the first season, the ethics office of the hosting institution is asked whether incidental capture of bystanders needs review.

**Privacy.** No people in frames as a rule, in all four camera views. Every frame passes an automatic person detector before upload; frames with a person are dropped or blurred and the blur is checked by hand. No audio; EXIF and location metadata stripped. Annotators appear only as pseudonymous IDs. Apart from paper authors in citations, this README names no person.

**Robot and lab safety.** These controls are planned to be in place before the first powered motion (M0.8); local lab rules and required training take precedence. Speed ≤ 0.3 m/s, ≤ 0.1 m/s within 0.1 m of the plant and ≤ 0.05 m/s for the first runs of any new trajectory family. A latching e-stop opens a contactor on the servo supply (the arm goes limp, so the drop zone is kept clear and soft); the controller stops on a missed `core` or `controller` heartbeat > 200 ms and sends no goals after a servo-bus timeout > 100 ms. New motions run first as a MuJoCo dry run with the official SO-101 model, then on hardware with the plant removed and two people present, one at the e-stop. No irreversible action unless the latest association solve is OPTIMAL and no alarm is active (M6 invariant, tested in CI). End effector: grasp-and-pull only on clip or magnet fruit whose detach force is set to 1-1.5 N (est.) and checked per batch with a force gauge, below what the arm delivers at the pick pose (measured in M0.1). On potted strawberries the closed loop ends at a verified grasp of the intended fruit (gripper closed on it, confirmed by V1) without detachment. No blades in the lab phase. Every stop, near miss or damage is logged in `docs/safety/` and reviewed at the next weekly meeting.

<details>
<summary>Workspace limits, stop responses, pinch points and optical safety</summary>

Robot zone: a taped area of about 1 m radius, nobody inside during autonomous runs. End-effector bounds: a box around the plant region below the G line of sight, and ≤ 6 mm per 20 ms tick enforced by our keep-out boxes and controller, because [LeRobot](https://github.com/huggingface/lerobot)'s default end-effector step (0.05 m) is far looser; joint steps of about 2 deg per tick (LeRobot's follower default applies no clip), URDF limits minus 5 deg, and `wrist_roll` limited by cable routing. On an overload or protection flag: stop, move slowly to the rest pose, torque off; repeated bound clipping aborts the episode; normal shutdown moves to the rest pose first, because LeRobot disables torque on disconnect by default. Pre-session checklist: e-stop test, cable and mount witness marks, workspace clear, limits loaded, watchdog alive. Pinch points: hands out during motion; safety glasses for load tests and first runs; magnets kept away from implanted medical devices and counted in and out. Optical: follow the vendor laser-safety notice for the D435i and Gemini 336 IR projectors (classification to be read from the datasheet, UNVERIFIED) and switch projectors off when not needed; the timing LED flashes at ≤ 2 Hz in a shielded box and lab members are told before tests; diffusers on LED panels; UV-A only under the v1 UV safety plan (§7). If the Lite 6 is adopted: vendor collision detection on, reduced speed and force limits, and a written risk assessment before first use.

</details>

| Output of this project | Licence (proposed) | Why |
|---|---|---|
| Code | Apache-2.0 | permissive with an express patent grant and patent-retaliation termination, preferred over MIT for released estimation and decision code ([licence metadata](https://github.com/github/choosealicense.com/tree/gh-pages/_licenses)); matches the default stack |
| Recordings, annotations, GT, calibration, CAD, figures | CC BY 4.0 | free reuse, including commercial benchmarking, with attribution |
| Weights trained only on permissive data | Apache-2.0 with a model card listing training-data licences | same terms as the code |
| Weights trained with CC BY-NC-SA data | separate checkpoint under CC BY-NC-SA 4.0, or not released | share-alike and non-commercial terms treated conservatively |

| Third-party component | Licence | Rule (planned) |
|---|---|---|
| [LeRobot](https://github.com/huggingface/lerobot), [SAM 2](https://github.com/facebookresearch/sam2), [RF-DETR](https://github.com/roboflow/rf-detr) Seg models, [AgML](https://github.com/Project-AgML/AgML) | Apache-2.0 (some RF-DETR detection-only sizes are PML 1.0) | default stack; RF-DETR Seg models only |
| [TrackEval](https://github.com/JonathonLuiten/TrackEval), [ByteTrack](https://github.com/ifzhang/ByteTrack), [mot_neural_solver](https://github.com/dvl-tum/mot_neural_solver), [MADR](https://github.com/adr/madr) template | MIT (MADR: MIT or CC0-1.0) | allowed |
| [Ultralytics](https://github.com/ultralytics/ultralytics), mot-detr, O-MaMa code | AGPL-3.0 | optional `agpl` extra only, in a separate process, never imported by `dpt` |
| [SAM 3](https://github.com/facebookresearch/sam3) | SAM License (custom) | offline only (annotation aid, B11, RQ4); released outputs only after a terms check |
| [Helios](https://github.com/PlantSimulationLab/Helios) / [PyHelios](https://github.com/PlantSimulationLab/PyHelios) | LGPL-2.1-or-later / MIT | tool only, not redistributed; bundled-asset licences checked before renders are released |
| [Laboro Tomato](https://github.com/laboroai/LaboroTomato) | CC BY-NC-SA 4.0 | optional pre-training of the separate non-commercial checkpoint only; never in HandoffBench |
| [GHAI datasets](https://github.com/AxisAg/GHAIDatasets); [DROID](https://arxiv.org/abs/2403.12945) | CC BY 4.0 | detector pre-training with attribution; DROID for the G0 shape check only, frames not redistributed, click annotations released with attribution |
| DIVOTrack data; [DINOv3](https://github.com/facebookresearch/dinov3); [nvdiffrast](https://github.com/NVlabs/nvdiffrast) | research-only agreement; custom; NVIDIA research or evaluation only | not used (DIVOTrack metric definitions are re-implemented; arm masks come from CPU ray casting) |
| Repositories without a licence file (AgriSORT, GNN-CCA code) | none | nothing copied; re-implemented from the papers |

**Responsible release.** HandoffBench ships with a datasheet ([Datasheets for Datasets](https://arxiv.org/abs/1803.09010)), each checkpoint with a model card ([Model Cards](https://arxiv.org/abs/1810.03993)) covering intended use, training-data licences, metrics per mock-up, distance and visibility bin, calibration (ECE, NEES), failure modes FM1-FM11 and out-of-scope uses; code ships with `CITATION.cff`, `CHANGELOG.md` and reproduction scripts. Before every release (part of G4): licence scan (`tools/licence_check.py`, also monthly in CI), privacy scan, datasheet or model card updated, checksum manifest and Hub revision pinned, Zenodo DOI minted, errata route through this repository's issue tracker (no personal contact details). Out of scope for every release: yield estimation, safety certification of any robot, and unsupervised operation near people.

## 18. How this project is run

**Sources of truth.** This README holds the current design (scope, modules, interfaces, plan) and changes in the same PR as the accepted ADR or gate memo that changes the plan; `docs/adr/` holds every design decision with context, alternatives and consequences; `docs/gates/` one go/no-go memo per gate and per submission; `DEVIATIONS.md` every departure from a pre-registration, dated, with a reason, written before any analysis that uses it; issues and milestones hold one issue per WP task and one milestone per gate; `docs/scoop-log.md` holds the monthly concurrent-work checks (first Monday of each month).

If the README and the code disagree, whoever notices opens an issue, resolved within a week by a README fix or an ADR. **Cadence:** Monday 15 min plan (issues from the current gate milestone, blocked items); Friday 15 min demo (one plot, number or 20 s video per active WP); a weekly dashboard from CI and MLflow (tests and acceptance tests passing, events recorded vs target, GT κ, solver and GPU timing, open risks); on the first Monday of the month the scoop check and the risk review.

**Gate reviews.** The evidence list (tags, runs, dataset revisions) is frozen one week before the gate. The memo states the pre-registered question and criteria, the evidence, the outcome, deviations, risk updates and plan changes (as ADRs); the outcome follows the pre-registered table and judgement calls are written down as such. The memo is committed and tagged within 2 working days (for G0 it is written on day 14 and the review confirms it). A missed criterion triggers the fail path in the gate table and never silently extends a gate.

**Design changes.** Open a `type:adr` issue stating the problem; draft `docs/adr/ADR-###-short-title.md` (status "proposed") in a PR using a [MADR](https://github.com/adr/madr)-style template (status, date, context, decision, alternatives, consequences, links); discuss it at the weekly meeting or in the PR; the project lead accepts or rejects it, and an accepted ADR updates this README in the same PR. Numbers are never reused; a superseded ADR stays, marked "superseded by ADR-###".

**Scoop check.** Monthly and in the week before each G4: arXiv listings newest first and a web search, using the queries of the concurrent-work check (§16), logged with date, query, hits and verdict (none, adjacent, overlap). Any work that hands identities from a fixed to a moving camera with a kinematic prior, or scores harmful vs benign swaps, triggers an ADR within one week (differentiate, move a workshop version earlier, or re-scope). **Tasks:** claim an issue by self-assigning with an expected finish date; at most two in progress per person; no update for two weeks means unassigned at the Monday plan; a PR closes its issue with acceptance checkboxes ticked and evidence linked.

**Roles.** The project lead ("project brain") keeps this README, the ADR log, gate memos, the risk register and the scoop log, and makes the final call on design changes; contributors claim issues, write code and tests, run experiments and record data; annotators label and verify GT under pseudonymous IDs; a reviewer reviews PRs and second-reads gate memos when available. Apart from paper authors in citations, this README names no person or lab. "The host lab" means whichever lab, if any, hosts the project later; this is an independent proposal, not affiliated with or endorsed by any lab or university.

## 19. Decision log and open questions

Each row will become `docs/adr/ADR-###-short-title.md` (§18). "Proposed" means the decision is used in this README but still needs sign-off or a charter change.

<details>
<summary>Decision log: ADR-001 to ADR-069</summary>

| ADR | Decision | Status | Rationale | Alternatives rejected |
|---|---|---|---|---|
| ADR-001 | Frame DPT as identity handoff among look-alikes; say the evidence shows a reaching benefit only; "to our knowledge" backed by a dated search log | accepted | avoids overclaiming; G0 is the honest test; adjacent 2026 work makes stronger wording risky | "a second camera improves harvesting" (already shown); "first" claims without a log |
| ADR-002 | Extend the non-claims list with four precedented items (§3) | proposed (charter change) | claiming precedented items invites easy rejection; the remaining claim is narrower but defensible | keep only the original non-claims |
| ADR-003 | Closest-work table with a role column; separate method-lineage table with a no-affiliation sentence; lineage described only as verified | accepted | tables are scannable; lineage must stay neutral and verifiable | prose survey; citing unverified hypothesis lists |
| ADR-004 | Hypotheses state a direction plus a minimum effect of interest; primary family P1-P6, tested by serial gatekeeping (ADR-061) | accepted (amended by ADR-061) | falsifiable tests on the right unit, powered for a halving | direction only; per-cell tests |
| ADR-005 | Every RQ drives a gate or a design decision (§2) | accepted | keeps the plan lean | RQs independent of gates |
| ADR-006 | Closed-loop success = right fruit plus repeatable grasp-and-pull of clip or magnet fruit (detach force 1-1.5 N, est., below the arm's pull measured in M0.1), or a verified grasp of the intended potted strawberry without detachment; no blades; irreversible actions only on an OPTIMAL solve with no alarm | accepted | isolates identity from detachment; pulling real strawberries may exceed the arm's force; year-round experiments; lower injury risk | real detachment on real plants; cutting end effector |
| ADR-007 | Public-repository content policy: nobody named except paper authors in citations; "the host lab" generic; field site "a local pick-your-own farm"; a non-compliant file is revised or removed before it is pushed (WP9.9); for files pushed before this README, removal and any history rewrite are the owner's decision | accepted (field wording is a proposed charter change) | no implied affiliation, no personal data | automatic history rewrite |
| ADR-008 | Quote external numbers exactly as the papers define them | accepted | avoids reviewer objections | rounded or unqualified numbers |
| ADR-009 | Exo2EgoPolicy cited with its repository title, venue marked UNVERIFIED, as related work (§16), not as method lineage | proposed | a public README should not carry an unverified venue | keep an unverified title and venue |
| ADR-010 | G0 rule: GO iff the minimum over B3, B5 of WTR in $`\mathcal{R}`$ ≥ τ = 2.5 % (band 2.0-3.0 %) under measured errors; a real-data override that can only upgrade; GO-marginal counts as GO for unlocking | accepted | near the smallest τ at which `lab_v1` detects a halving with per-test power ≥ 0.8 (0.84 at 2.5 %; joint P1-P2 power 0.71, ADR-061); $`W^{*}_{\mathrm{prop}}`$ is reported as a secondary statistic (ADR-067) | τ = 2.0 % or 3.0 %; B4 in the minimum; HS@1; injected errors |
| ADR-011 | $`\mathcal{R}`$: $`\rho \in [1, 2]`$, $`\sigma^{G}_{z}`$ 20-30 mm, measured robot errors, speeds 0.05-0.20 m/s, RGB-D wrist (RGB-only as a separate map), angle 40-80 deg between the W viewing ray at handoff and the G optical axis, G visibility ≥ 50 % | accepted | "within one diameter" read as the gap; the band brackets the published 24.72 mm at 1.5 m; the angle range follows the §5 placement and RGB-D is the planned wrist sensor | centre distance ≤ one diameter (degenerate); wrist-image spacing; RGB-D and RGB-only at equal weight; 0-60 deg |
| ADR-012 | WTR_harm counts swaps onto $`C > 0`$ fruit or with collateral damage; ledger damage scored by LS, LS_post, CE and FM5; the harmful share is measured, never assumed | accepted | no double counting; makes "a wrong ripe twin is harmless" measurable | every swap harmful; ledger corruption as harm; assumed share |
| ADR-013 | A `lab_v1` sequence is one episode with 8-10 target events, in a split-plot design with focus cells | accepted | ≥ 1,400 paired scored events in $`\mathcal{F}`$ from ≥ 20 layouts are needed (up to about 300 sequences, est.); events concentrate where geometry fails | 240 single-approach sequences; balanced full factorial |
| ADR-014 | GT never uses FK: V1 markers and V2 outside-in wrist pose; v0 printed markers with inpainting and audits; v1 UV codes only behind a gate | accepted | removes circularity; the FK-vs-GT residual doubles as the measured error | GT through FK; W-only PnP; strobed UV |
| ADR-015 | Splits by layout (60/15/25 %) with a separate fruit batch; train-split events also scored out of fold (ADR-060); train and val released at PUB1 submission, test GT after PUB1 acceptance | accepted | prevents memorisation and test tuning while allowing early inspection | random frame or sequence splits; releasing test GT at once |
| ADR-016 | Causal online scoring with a separate offline track; cross-view metrics inside TrackEval | accepted | the robot acts on causal outputs; one MIT Python backend | scoring smoothed output; a MATLAB devkit |
| ADR-017 | Event-level mixed-effects models and paired McNemar with cluster bootstrap; pre-registration as three git tags, field ranges as a procedure | accepted | right unit of analysis; public timestamps next to the code | sequence-level t-tests; OSF only; fixed field numbers |
| ADR-018 | G0 real approaches are approach-only and aimed at the G estimate; DROID for error shape only, one day | accepted | short bring-up; paired replay; Franka FK says nothing about SO-101 magnitudes | closed-loop picks in week 2; DROID magnitudes |
| ADR-019 | Offline risk-coverage from $`K_{\mathrm{look}}`$ = 2 recorded look-again segments per approach, confirmed by a small closed-loop run | accepted | paired, repeatable curves at low robot time | closed-loop-only RC; simulated looks |
| ADR-020 | M4b kill rule at G2 with a synthetic fallback | accepted | power for a 25 % reduction is only 0.29 at 2.5 % WTR on real data | real-data significance only; no kill rule |
| ADR-021 | G2 is evaluated inside $`\mathcal{F}`$ frozen at G1 (per event, ADR-060); $`\mathcal{F} \cap \mathcal{R}`$ and focus events outside $`\mathcal{F}`$ reported separately | accepted | matches the gate question and stays testable after a NO-GO | $`\mathcal{R}`$ only; whole dataset |
| ADR-022 | Synthetic data from Helios via PyHelios, AgML as fallback | accepted | crop builders, depth and label maps give exact cross-view IDs | general renderers with hand-built assets |
| ADR-023 | Calibrate $`p_{\mathrm{wrong}}`$ separately (reliability diagram, slope, Brier skill; ADR-065) | accepted (amended by ADR-065) | a calibrated $`S_i`$ does not imply a calibrated association posterior | NEES and NIS alone |
| ADR-024 | RQ4 (W2G) is reported at G3 but gates only PUB3 | accepted | avoids colliding with PUB1, closed loop and plate work in autumn 2027 | RQ4 as a G3 exit criterion |
| ADR-025 | Single-host Python runtime, no ROS 2 in v0; own capture layer; LeRobot for arm I/O, teleop and dataset writing; placo IK and a Cartesian approach, no MoveIt | accepted | LeRobot covers the SO-101; timing needs device metadata that LeRobot's camera classes do not read | ROS 2 + MoveIt 2 + rosbag2; LeRobot camera classes |
| ADR-026 | D405 primary W (UVC modules as comparison and fallback); D435i primary G, Gemini 336 alternative | accepted | close-range depth and device timestamps through one SDK; supply risk hedged | UVC-only wrist; D435i on the wrist; Gemini as primary |
| ADR-027 | Host `CLOCK_REALTIME` plus monotonic, chrony slew-only; no hardware trigger; per-camera $`\delta`$ and jitter estimated; mid-exposure stamps | accepted | SDKs map to REALTIME; the D405 has no inter-camera sync; G is static | MONOTONIC primary; hardware sync; one global $`\delta`$ |
| ADR-028 | $`X`$ and $`Y`$ by one joint bundle adjustment with bootstrap covariances | accepted | consistent $`X`$ and $`Y`$ through the shared anchor board; M2 needs covariances | separate calibrations; targetless methods as primary |
| ADR-029 | FK error measured as chain error with tiered models; Lite 6 only by a quantitative trigger after mitigations | accepted | M2 consumes the whole chain; ties a 3.0-4.4k USD (est.) spend to the quantity that matters | encoder-only model; buying the Lite 6 up front; vendor spec alone |
| ADR-030 | LeRobotDataset v3.0 copy plus lossless sidecars as the source of truth | accepted | LeRobot needs a fixed grid and drops sub-frame timing | LeRobot only; rosbag2 or MCAP; custom HDF5 |
| ADR-031 | Canonical depth is raw uint16 device units plus `depth_scale_m` as lossless 16-bit PNG in the sidecars; the LeRobot copy holds linearly quantized float32 metres | proposed (sign-off by system and evaluation owners) | an explicit unit avoids a silent 10x error and keeps the D405's 0.1 mm units; LeRobot's default log quantization is about 1.2-1.6 mm per step | 16-bit TIFF in mm; raw integers into LeRobot; default quantization |
| ADR-032 | E = `gripper_frame_link`, B = `base_link` of the pinned URDF; right perturbations, translation first; `T_a_b` naming | accepted | matches LeRobot's kinematics target frame; $`X`$ absorbs the camera offset | E = `gripper_link`; left perturbations; rotation first |
| ADR-033 | Permissive default perception stack (RF-DETR-Seg, SAM 2.1) | accepted | releasable under Apache-2.0 without copyleft | AGPL detector as default; SAM 3 online |
| ADR-034 | Ledger state as lifecycle x visibility with TENTATIVE and MISSING; "deferred" is a flag | accepted | a targeted fruit is usually arm-occluded, so one flat state cannot hold both | flat state list; a DEFERRED state |
| ADR-035 | Robust mask-and-depth to 3D Gaussian with a surface-to-centre offset; arm masks by CPU ray casting of the URDF | accepted | robust to edge pixels and arm depth; no GL context; GPU kept for networks | mean depth; sphere fitting; GPU rasterisers with restrictive licences |
| ADR-036 | Apache-2.0 code, CC BY 4.0 data, separate non-commercial checkpoints for NC-SA data | accepted | keeps NC-SA terms out of default weights | one licence for everything; MIT; CC BY-NC |
| ADR-037 | M2 exports the shared-error structure; unscented transform when $`\eta > 0.1`$ or near the image border | accepted | shared errors cancel in relative twin offsets; first order fails at close range | independent per-pair gating; always UT |
| ADR-038 | M4a calibrated covariance network; G1 checks the analytic covariance and M4a-A2 moves to G2 | accepted | the error is ray-dominated and correlated; `lab_v0` may be too small for M4a-A2 | diagonal variances; ensembles only; M4a-A2 at G1 |
| ADR-039 | SAM 2 memory only for the target and at most 2 nearest look-alikes, re-seeded by gated detections | accepted | runtime, and video segmenters drift onto look-alikes | memory for all fruit; SAM 3 online |
| ADR-040 | Wrist-only 3D estimates without the ledger prior | accepted | avoids counting the ledger twice in M5 | fusing the prior inside M3 |
| ADR-041 | M4b only after GO or GO-marginal, fused as a calibrated log-likelihood ratio | accepted | scope control; probabilistic fusion needs calibrated ratios | always train; raw cosine in the cost; reusing other weights |
| ADR-042 | Negative log-likelihood-ratio costs with a temporal-correlation discount | accepted | costs comparable across events; persistent errors not counted as independent | Mahalanobis only; independent sums |
| ADR-043 | Labelled-tracklet ILP with per-camera exclusivity, a retraction variable and nothing-after-death | accepted | exclusivity and conservation become linear; no ghost entries or double deaths | unlabelled set partitioning; MHT; learned solver |
| ADR-044 | Fuse-then-link instead of min-cost flow; G detections attached to ledger entries in M1 first | accepted | simultaneous views break flow integrality; avoids three-dimensional matching | min-cost flow; three-set assignment |
| ADR-045 | Information-form target filter without a distance switch | accepted | no hand-tuned threshold; no over-tightening from biased G frames | B8 switching; B9 EKF; wrist-only servo |
| ADR-046 | Look pose by expected separation of the confusable pair | accepted | targets the ambiguity that blocks the decision | fixed look pattern; visibility maximisation |
| ADR-047 | HiGHS LP-first, CP-SAT alternative, 50 ms asynchronous budget, greedy fallback | accepted | a design-time toy model (small, unreleased script) gave P95 of about 24-42 ms with 30 entries (about 45 ms with 40 entries) on one vCPU with integral LP relaxations (est.; indicative until M5-A5) | CP-SAT primary; commercial MIP; greedy only |
| ADR-048 | Online commit policy with a commit lag and hysteresis | accepted | the servo needs an ID now; RAL is defined against it | offline only; immediate commit |
| ADR-049 | $`p_{\mathrm{wrong}}`$ from window min-marginals with explicit calibration | accepted | same model and constraints as the decision; cheap warm-started re-solves | k-best assignments; Sinkhorn; sampling; learned classifier |
| ADR-050 | $`C_{\mathrm{harm}}(i^{\star}) = c_{\mathrm{ledger}} + \sum_k w_k C_k`$ over competing labels, in seconds-equivalent; RC threshold $`\lambda = c_{\mathrm{look}} / C_{\mathrm{harm}}`$ | accepted (amended by ADR-066) | the harm is set by the fruit actually cut; shared units make the rule interpretable | harm as an attribute of $`i^{\star}`$; one constant; dimensionless costs |
| ADR-051 | Myopic verify rule with at most $`K_{\mathrm{look}}`$ = 2 looks, then abstain, evaluated only on OPTIMAL solves | accepted (amended by ADR-066) | simple and auditable; one multiplier sweeps the RC curve | value-of-information planning; acting on FEASIBLE solves |
| ADR-052 | Indicative calendar for a start on 2027-01-04, all dates shifting with the actual start | accepted | follows the dependency chain; `lab_v1` needs about 11 weeks of recording | the background report's earlier phase plan |
| ADR-053 | G4 per paper; PUB1 to RA-L ≈ 2027-08-31 independent of G2; PUB2 defaults to the early-March-2028 venue, with November 2027 as a stretch only if G2 passes on time (final venue in the G2 memo); at most two 2027 workshop papers, each only if its gate passed on schedule | accepted | a benchmark paper should not depend on the method; no 2028 deadline is announced | one terminal G4; direct ICRA 2028; one venue now |
| ADR-054 | Count conservation as hard portal constraints with penalized slack, a post-pick check and its own metric (CE) | accepted | rules out inconsistent explanations and turns sensing failures into alarms | soft penalties; post-hoc counting; re-ranking only |
| ADR-055 | Second testbed only after GO or GO-marginal and after PUB1 submission; exactly one table by G3 | accepted | protects bandwidth (R13) | plate right after G0; GO-only unlock |
| ADR-056 | Engineering stack, CI and versioning as in §12; no self-hosted runner | accepted | fewest tools covering reproducibility; scores must be comparable across versions | conda; mypy; hosted trackers; date-based versions |
| ADR-057 | Operating model (§18) with must / should / could priorities and a fixed cut order | accepted | one current design, one auditable trail; pre-agreed cuts protect the gates | wiki or board; no priorities |
| ADR-058 | Gate fail paths fixed in advance (§10) | accepted | prevents silent scope creep | deciding at the review |
| ADR-059 | Identity-based scoring: $`g_e`$ is the detached or held fruit identified by V1 or V2 in closed loop, and the GT fruit under the committed ID at act time (FK-free masks) in approach-only mode, replay and the G0 simulator; misses ($`g_e = \varnothing`$) are reported as MR; WTR and $`W^{*}`$ count only wrong identities | accepted | misses come from localisation, not identity; counting them as wrong twins would penalise worse localisers and push $`W^{*}`$ toward GO | nearest GT fruit to the tool-centre point or to $`\hat{\mathbf x}_e`$; misses inside WTR |
| ADR-060 | Out-of-fold scoring and an event-level $`\mathcal{F}`$: learned components cross-fitted by layout in 4 folds within the train split, test layouts scored by train-only components, non-learned settings frozen on `lab_v0` and val; an event is in $`\mathcal{F}`$ if its sub-cell (whole-plot cell × $`\rho`$ level × harmful-neighbour level) has a predicted best-geometric WTR ≥ τ | accepted | P1-P6 never score events used in training or tuning, test GT stays blind, and test-only scoring would need about 4x more focus events | test-only scoring; in-sample scoring; cell-level $`\mathcal{F}`$ |
| ADR-061 | B5p (M5 stage 1 alone, identical costs) is the P2 comparator; serial gatekeeping: H2.1 as an intersection-union test of P1 and P2, each at α = 0.05, then Holm over P3-P6; ours vs B5 secondary | accepted | isolates the window effect that RQ2 asks about; per-test power 0.84 and joint power 0.71 at 2.5 % (overlap 0.75), against 0.62 per test in a six-test Holm family | P2 against B5 (changes covariance and window together); Holm over all six tests; about 2,000 events |
| ADR-062 | ILP refinements: AC3 for every label except fp, with newborn placeholders; AC5 linearised over death hypotheses and later tracklets; a reopen variable with cost $`c_{\mathrm{reopen}}`$; no commits in the target's twin cluster before verify; stage-2 costs as log-likelihood ratios against the stage-1 reference with $`\lambda_{\mathrm{clut}} = \lambda_{\mathrm{new}} + \lambda_{\mathrm{fp}}`$ | accepted | newborn identities stay exclusive, wrong commits become recoverable and visible (FM5), $`p_{\mathrm{wrong}}`$ is not deflated by early commits, and costs share one scale | AC3 exempting all births; a hard AC6 without reopen; committing the target cluster early; mixed-scale costs |
| ADR-063 | Shared errors include the G depth scale and the joint $`X`$-$`Y`$ bootstrap covariance; M5 stage 1 estimates a per-frame common correction by GLS; FK residuals follow the right-perturbation chain convention with $`X`$, $`Y`$ and measurement noise removed; $`S_i`$ adds rolling-shutter row time and $`K_W`$ reprojection error | accepted | the dominant errors are common to all entries in a frame and largely cancel in twin offsets; one convention keeps the simulator and M2 on the same error | independent per-pair gating; separate $`X`$ and $`Y`$ covariances; raw FK residuals that count $`X`$ and $`Y`$ twice |
| ADR-064 | NEES and NIS bins pass by a cluster-bootstrap rule (clusters: calibration session × layout; CI of the mean contains $`m`$, half-width ≤ $`0.25\,m`$); χ² bands only for synthetic data; NEES uses $`\Sigma_i + \Sigma^{\mathrm{gt}}`$ | accepted | samples within a session share one calibration draw, so χ² bands mis-test real covariances; GT error must not count as estimator error | χ² bands on real data; NEES with $`\Sigma_i`$ alone |
| ADR-065 | $`p_{\mathrm{wrong}}`$ calibration: $`T_c`$ and $`b_0`$ fitted with the deployed min-marginals on `synthetic_v1` plus pooled cross-fitted real events, stratified like the evaluation population; real data gated by Brier skill, slope and the error rate above λ; ECE gated on synthetic data, and the real slope bound only once ≥ 100 real wrong-target events exist | accepted | real wrong events are rare at 1-5 % base rates, where ECE alone says little | ECE ≤ 0.05 on real data; ≥ 100 wrong events per split |
| ADR-066 | Deployed verify rule adds an abstention cost $`C_{\mathrm{abs}}`$ and the measured look outcome $`P(p' \mid p)`$; the charter rule stays visible as its special case and as an ablation; the RC sweep scales the look cost by $`s`$ with $`K_{\mathrm{look}} \in \{0, 1, 2\}`$; the P6 operating point is the lowest val WTR_harm with $`\bar T \le \bar T_0 + 1\,\mathrm s`$ | proposed (charter confirmation: the charter fixes the act rule) | the charter rule never weighs looking against abstaining and assumes that looks resolve identity; a val-chosen point keeps P6 one pre-registered test | charter rule alone; value-of-information planning; choosing the P6 point on test; the largest-coverage point (it selects always-act) |
| ADR-067 | G0 refinements: secondary statistic $`W^{*}_{\mathrm{prop}}`$; RGB-D wrist only in the averaged grid (45 cells); approach angle 40-80 deg; IK-feasible pre-poses; per-episode latency offset plus per-frame jitter; human-clicked `v0_pilot` detections; $`\mathcal{R}`$ membership by the measured G depth σ (D = 2.0 m fallback); inflation from $`\sigma_z(D)`$ first, then robot errors from near-range data; code prepared while parts ship; hardware branch by the §5 Lite 6 trigger | accepted (the $`W^{*}_{\mathrm{prop}}`$ cap is an open charter question) | the rule and τ stay as chartered, while the simulator matches the rig and avoids a bias toward GO | equal RGB-D and RGB-only weight; 0-60 deg; straight 0.50 m approaches; per-frame latency draws; one inflation factor for all errors |
| ADR-068 | GT targets: G, W and V2 timing ≤ 2 ms (95 % CI half-width) by V2 motion correlation, V1 ≤ 1 frame for static fruit and event times; wrist GT pose ≤ 0.7 mm and 0.1 deg from a global-shutter V2 within 0.6 m and a multi-tag plate, else $`\Sigma_{\mathrm{GT}}`$ measured and subtracted; end-to-end $`\Sigma^{\mathrm{gt}}`$ for fruit centres | accepted | one 33 ms frame at 0.3 m/s is about 10 mm, larger than the errors being measured; GT must be about 3x tighter than the $`X`$ half-widths | LED-only timing at one frame; 2 mm and 0.5 deg wrist GT |
| ADR-069 | Concurrent-work update of 2026-12-14 (§16): differentiate. Ren et al. 2026, which binds one target from a fixed to a wrist camera, is cited under the existing non-claim "Projecting a selected target between views through calibration or FK" (§3); ConsisX and Sight are recorded as adjacent (§1, §16); the claim in §3 is unchanged | accepted | Ren et al. 2026 meets the §18 trigger for one target only; the sweep found no work that associates many look-alikes between a fixed and a moving camera with a kinematic prior, births, deaths and a calibrated verify-before-act rule | re-scoping; moving a workshop version earlier |

</details>

### Open questions

<details>
<summary>Open questions by deadline</summary>

| Must be answered | Questions |
|---|---|
| Before ordering parts (day 0) | actual start date and lab-access date; GPU model; 7.4 V vs 12 V servos; D435i vs Gemini 336 for G; V1 and V2 models; lead times and a D405 fallback; $`d_{\min}`$ per fruit set; whether a joint-compatibility variant of B5 enters G0; whether annotation is paid |
| During G0 (by day 14) | DROID per-frame wrist extrinsics (UNVERIFIED); SO-101 payload and sag with the D405; achievable joint read rate; per-frame metadata and USB 3 enumeration of the D405 and G; UVC metadata on Ubuntu 24.04; D405 exposure semantics and minimum distance; E and the mount on the actual build; G fruit-centroid depth σ at 1.5 m (D = 2.0 m fallback); IK-feasible pre-poses, reachable view spread and the W-ray-to-G-axis angle on the rig |
| Before G1 | V2 wrist-pose accuracy against 0.7 mm and 0.1 deg; GT timing at ≤ 2 ms; UV paint feasibility; whether the Hub keeps lossless depth frames; second annotator; simulator noise vs `lab_v0`; $`\Sigma_{\mathrm{floor}}`$; $`\Sigma_q`$ vs $`\Sigma_{EE}(q)`$; RF-DETR recall at about 23 px (1080p G stream); stability of κ; shutter types; gripper "acquired" signal; bin portal design; SAM 2 streaming wrapper; GT on potted plants and year-round potted strawberries; targetless calibration implementations; G update rate above 5 Hz (concurrent GPU smoke test); host compute and robot time; Hub and Zenodo limits (UNVERIFIED) |
| Before `prereg/v1-analysis` or G2 | field twin incidence and harmful prevalence; harm-table values, $`C_{\mathrm{harm}}`$ and $`C_{\mathrm{abs}}`$ elicitation; $`P(p' \mid p)`$ from look-again segments; number of real wrong-target events for calibration (ADR-065); $`c_{\mathrm{reopen}}`$; LP integrality on real windows; window and commit tuning; plant membership; CPU budget; CP-SAT vs HiGHS; acting on FEASIBLE with a small gap; conditional independence and effective sample size; power for rare harmful swaps; feasibility of ≥ 1,400 paired scored events in $`\mathcal{F}`$ (up to about 300 sequences); a faithful B4 re-implementation; the speed, angle and visibility assumptions of $`\mathcal{R}`$ |
| Before field capture | farm permission and cultivation type; ethics review of incidental capture; handheld wrist-pose accuracy |
| Before any submission or release (G4) | overlap with GraphGit, MaskHarness-WAM, ConsisX, Sight and Ren et al. 2026; Pauwels et al. 2014 full text; the hypothesis set of Bise et al. 2011; patents (US 12,004,451 and the surgical object-flow family, UNVERIFIED); Exo2EgoPolicy title and venue; venue deadlines and anonymity rules; licences of AgriSORT, GNN-CCA, SAM 3 outputs and Helios assets; capacity to score test submissions |
| Charter confirmations | how G0 transfers to the plate; GO-marginal unlocking the second testbed; whether the plate should become primary; neutral field wording; the non-claims extension; git history rewrite; whether $`W^{*}_{\mathrm{prop}} < 2.0\,\%`$ caps the G0 outcome at GO-marginal; the deployed verify rule (ADR-066) vs the charter form; a minimal tier above the 1.8k USD guideline |

</details>

## 20. Background research

An AI-assisted literature and scenario survey (December 2026) preceded this design. Its working notes are not part of the design and are not maintained; where they differ from this README, this README is authoritative. The sources the design relies on are cited in §16 and in the References. A follow-up check on 2026-12-14 asked whether the camera paired with the wrist camera could be a robot head camera or a person's smart glasses instead of a fixed camera; it led to the TL;DR's plain-terms note, the §16 update and ADR-069.

## References

Every link cited in this README, deduplicated and grouped. Papers link to arXiv, a DOI or the publisher; code links to the repository. Inclusion is not endorsement, and nothing here implies affiliation.

<details>
<summary>All links by group</summary>

**Harvesting systems and agricultural perception:** [PATHoBot](https://arxiv.org/abs/2010.16272) · [Robofruit](https://arxiv.org/abs/2301.03947) · [Detect2Grasp](https://arxiv.org/abs/2501.19395) · [Beldek 2025](https://arxiv.org/abs/2502.12406) · [CLASP](https://arxiv.org/abs/2609.18051) · [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) · [HarvestPoint-ACT](https://arxiv.org/abs/2608.18446) · [Seol 2026](https://arxiv.org/abs/2611.07293) · [Harvey sweet-pepper harvester](https://arxiv.org/abs/1810.11920) · [robotic apple harvesting system](https://arxiv.org/abs/2203.00582) · [HortiBot](https://arxiv.org/abs/2403.15306) · [Velasquez et al. 2026](https://arxiv.org/abs/2612.04687) · [Matos et al. 2026](https://arxiv.org/abs/2602.04722) · [Fusaro et al.](https://arxiv.org/abs/2411.07799) · [MOT-DETR](https://arxiv.org/abs/2311.15674) · [MinkSORT](https://arxiv.org/abs/2307.05219) · [AgriSORT](https://arxiv.org/abs/2309.13393) · [Rapado-Rincon et al. 2022](https://arxiv.org/abs/2211.02760) · [3D tracking comparison](https://arxiv.org/abs/2404.12963) · [DARP](https://arxiv.org/abs/2608.31002) · [OrchardBench](https://arxiv.org/abs/2607.06337) · [arXiv 2606.28555](https://arxiv.org/abs/2606.28555) · [arXiv 2609.24906](https://arxiv.org/abs/2609.24906)

**Tracking, association, segmentation and cross-view identity:** [DIVOTrack](https://arxiv.org/abs/2302.07676) · [Ego-Exo4D](https://arxiv.org/abs/2311.18259) · [O-MaMa](https://arxiv.org/abs/2506.06026) · [VGGT-Segmentor](https://arxiv.org/abs/2604.13596) · [MVTracker](https://arxiv.org/abs/2508.21060) · [SAM 2](https://arxiv.org/abs/2408.00714) · [SAM 3](https://arxiv.org/abs/2511.16719) · [ByteTrack](https://arxiv.org/abs/2110.06864) · [Brasó and Leal-Taixé 2020 (MPN)](https://arxiv.org/abs/1912.07515) · [Luna et al. 2022 (GNN-CCA)](https://arxiv.org/abs/2201.06311) · [SuperGlue](https://arxiv.org/abs/1911.11763) · [Leal-Taixé et al., CVPR 2012](https://is.mpg.de/publications/lealponscvpr2012) · [Altendorfer and Wirkert](https://arxiv.org/abs/1508.04124) · [Murty 1968](https://doi.org/10.1287/opre.16.3.682) · [Kohli and Torr](https://ora.ox.ac.uk/objects/uuid:26452a16-6478-4191-a1db-3aeed392488e) · [Tarlow and Adams, CVPR 2012](https://lips.cs.princeton.edu/bibliography/tarlow2012revisiting/) · [Yin and Collins, CVPR 2008](https://doi.org/10.1109/CVPR.2008.4587542) · [Bise, Yin and Kanade, ISBI 2011](https://doi.org/10.1109/ISBI.2011.5872571) · [Pauwels et al. 2014](https://doi.org/10.1109/IROS.2014.6942936) · [GraphGit](https://arxiv.org/abs/2612.13192) · [MaskHarness-WAM](https://arxiv.org/abs/2609.19974) · [arXiv 2612.08651](https://arxiv.org/abs/2612.08651) · [arXiv 2611.30047](https://arxiv.org/abs/2611.30047) · [Look Closer](https://arxiv.org/abs/2201.07779) · [Hsu et al. 2022](https://arxiv.org/abs/2203.12677) · [Exo2EgoPolicy](https://github.com/hritam-98/exo2egopolicy) · [SplitDiffGrasp](https://github.com/hritam-98/SplitDiffGrasp) · [MessyTable](https://arxiv.org/abs/2007.14878) · [ConsisX](https://arxiv.org/abs/2611.30308) · [Sight](https://arxiv.org/abs/2611.39515) · [MV-RoboBench](https://arxiv.org/abs/2510.19400) · [Ledger](https://arxiv.org/abs/2609.34554)

**Robotics, calibration, servoing and labels:** [Flandin et al. 2000](https://ieeexplore.ieee.org/document/846442) · [Lippiello et al. 2007](https://doi.org/10.1109/TRO.2006.886832) · [Cuevas-Velasquez 2018](https://arxiv.org/abs/1803.02285) · [Zarei 2025](https://arxiv.org/abs/2510.05536) · [He et al. 2022](https://arxiv.org/abs/2202.12557) · [Active Observation](https://arxiv.org/abs/2611.30658) · [Know Thyself](https://arxiv.org/abs/2107.09047) · [EasyHeC](https://arxiv.org/abs/2305.01191) · [AnchorHEC](https://arxiv.org/abs/2611.02884) · [SyncHeC](https://arxiv.org/abs/2611.02999) · [MEMS-HEC](https://arxiv.org/abs/2612.06050) · [Solà et al. (Lie theory for robotics)](https://arxiv.org/abs/1812.01537) · [Chaumette and Hutchinson, 2006](https://hal.archives-ouvertes.fr/inria-00350283) · [DROID](https://arxiv.org/abs/2403.12945) · [MCSSL](https://arxiv.org/abs/2102.03442) · [Zeng et al. 2017](https://arxiv.org/abs/1609.09475) · [LUV](https://arxiv.org/abs/2203.04566) · [Ren et al. 2026](https://arxiv.org/abs/2611.00978) · [RayWrist](https://arxiv.org/abs/2612.14342) · [EyeRobot 2.0](https://arxiv.org/abs/2610.03710)

**Uncertainty, decision and evaluation methodology:** [Kendall and Gal](https://arxiv.org/abs/1703.04977) · [β-NLL](https://arxiv.org/abs/2203.09168) · [Laves et al.](https://arxiv.org/abs/2104.12376) · [Guo et al. 2017](https://arxiv.org/abs/1706.04599) · [Geifman and El-Yaniv 2017 (selective classification)](https://arxiv.org/abs/1705.08500) · [Geifman et al. 2019 (AURC)](https://arxiv.org/abs/1805.08206) · [Datasheets for Datasets](https://arxiv.org/abs/1803.09010) · [Model Cards for Model Reporting](https://arxiv.org/abs/1810.03993) · [Unscented transform (Wikipedia)](https://en.wikipedia.org/wiki/Unscented_transform) · [JCBB (Wikipedia)](https://en.wikipedia.org/wiki/Joint_compatibility_branch_and_bound) · [Unimodular matrix (Wikipedia)](https://en.wikipedia.org/wiki/Unimodular_matrix) · [3-dimensional matching (Wikipedia)](https://en.wikipedia.org/wiki/3-dimensional_matching)

**Human designation and asking for help (out of scope, §16):** [Shafti et al. 2018](https://arxiv.org/abs/1809.08095) · [HARMONIC](https://arxiv.org/abs/1807.11154) · [Sibirtseva et al. 2018](https://arxiv.org/abs/1801.08760) · [FAM-HRI](https://arxiv.org/abs/2503.16492) · [GAMMA](https://arxiv.org/abs/2601.05336) · [Gaze2Act](https://arxiv.org/abs/2605.30282) · [EDITH](https://arxiv.org/abs/2606.10276) · [HABIT](https://arxiv.org/abs/2606.31682) · [MIGU](https://arxiv.org/abs/2609.24995) · [IAE](https://arxiv.org/abs/2610.12157) · [HEIR](https://arxiv.org/abs/2611.17238) · [GazeWAM](https://arxiv.org/abs/2612.06653) · [KnowNo](https://arxiv.org/abs/2307.01928)

**Other application scenarios (§15):** [arXiv 2509.23815](https://arxiv.org/abs/2509.23815) · [OCWM](https://arxiv.org/abs/2612.10137) · [arXiv 2602.01679](https://arxiv.org/abs/2602.01679) · [arXiv 2609.10169](https://arxiv.org/abs/2609.10169) · [arXiv 2512.14930](https://arxiv.org/abs/2512.14930) · [ARMBench](https://arxiv.org/abs/2303.16382)

**Hardware, SDKs and datasets:** [SO-101 D405 wrist mount](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Wrist_Cam_Mount_RealSense_D405) · [SO-ARM100 (SO-101 BOM and URDF)](https://github.com/TheRobotStudio/SO-ARM100) · [so101_new_calib.urdf](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf) · [SO-ARM-102 specifications (third party)](https://github.com/roboninecom/SO-ARM-102/blob/main/docs/specifications.md) · [librealsense d400-device.cpp](https://github.com/realsenseai/librealsense/blob/master/src/ds/d400/d400-device.cpp) · [librealsense rs_frame.h](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h) · [librealsense](https://github.com/realsenseai/librealsense) · [Orbbec timestamp guide](https://github.com/orbbec/OrbbecSDK_v2/blob/main/docs/tutorial/timestamp.md) · [RealSense (Wikipedia)](https://en.wikipedia.org/wiki/RealSense) · [GHAI datasets](https://github.com/AxisAg/GHAIDatasets) · [Laboro Tomato](https://github.com/laboroai/LaboroTomato) · [Helios](https://github.com/PlantSimulationLab/Helios) · [PyHelios](https://github.com/PlantSimulationLab/PyHelios) · [AgML](https://github.com/Project-AgML/AgML)

**Software, tools and baseline code:** [LeRobot video encoding parameters](https://github.com/huggingface/lerobot/blob/main/docs/source/video_encoding_parameters.mdx) · [LeRobot](https://github.com/huggingface/lerobot) · [LeRobot pyproject](https://github.com/huggingface/lerobot/blob/main/pyproject.toml) · [LeRobot RealSense camera class](https://github.com/huggingface/lerobot/blob/main/src/lerobot/cameras/realsense/camera_realsense.py) · [RF-DETR](https://github.com/roboflow/rf-detr) · [SAM 2 code](https://github.com/facebookresearch/sam2) · [SAM 3 code](https://github.com/facebookresearch/sam3) · [Detectron2](https://github.com/facebookresearch/detectron2) · [EdgeTAM](https://github.com/facebookresearch/EdgeTAM) · [DINOv2 code](https://github.com/facebookresearch/dinov2) · [DINOv3](https://github.com/facebookresearch/dinov3) · [Ultralytics](https://github.com/ultralytics/ultralytics) · [nvdiffrast](https://github.com/NVlabs/nvdiffrast) · [pytorch_kinematics](https://github.com/UM-ARM-Lab/pytorch_kinematics) · [Pinocchio](https://github.com/stack-of-tasks/pinocchio) · [placo](https://github.com/Rhoban/placo) · [ikpy](https://github.com/Phylliade/ikpy) · [HiGHS](https://github.com/ERGO-Code/HiGHS) · [TrackEval](https://github.com/JonathonLuiten/TrackEval) · [MOT-DETR code](https://github.com/drapado/mot-detr) · [AgriSORT code](https://github.com/Lio320/AgriSORT) · [ByteTrack code](https://github.com/ifzhang/ByteTrack) · [O-MaMa code](https://github.com/Maria-SanVil/O-MaMa) · [VGGT-Segmentor code](https://github.com/buaa-colalab/VGGT-S) · [mot_neural_solver](https://github.com/dvl-tum/mot_neural_solver) · [GNN-CCA code](https://github.com/elun15/GNN-Cross-Camera-Association) · [lme4](https://github.com/lme4/lme4) · [uv](https://github.com/astral-sh/uv) · [ruff](https://github.com/astral-sh/ruff) · [pre-commit](https://github.com/pre-commit/pre-commit) · [pyright](https://github.com/microsoft/pyright) · [Hydra](https://github.com/facebookresearch/hydra) · [MLflow](https://github.com/mlflow/mlflow) · [DVC](https://github.com/iterative/dvc)

**Process and licences:** [OSF](https://osf.io) · [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/) · [MADR](https://github.com/adr/madr) · [GitHub self-hosted runner security](https://github.com/github/docs/blob/main/data/reusables/actions/self-hosted-runner-security.md) · [choosealicense licence metadata](https://github.com/github/choosealicense.com/tree/gh-pages/_licenses)

</details>
