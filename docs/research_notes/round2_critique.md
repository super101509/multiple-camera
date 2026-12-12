# Round 2 critique of the synthesized design

Most facts check out. I re-checked about 35 claims against the dossiers, the fact checks and full texts fetched during this task (Robofruit, HarvestPoint-ACT, MSU 2026, Detect2Grasp, Harvey, CLASP, HortiBot, Seol, plus about 30 arXiv abstracts). Nearly every number and quote matches, including Detect2Grasp's "closest to the center", "nearby fruit rather than the intended target", "simultaneously scanning with the base and tip cameras" and "outer foliage was removed"; Robofruit's back-projection and lowest-γ rule; HarvestPoint-ACT's "conservative matching rule based on mask overlap and 3-D distance"; MSU's p95 of 27.596 mm over 124 pairs, its "on or near the end-effector" sentence and its removal of the exposure failure; Harvey's 4.3 s out of 36.9 s; and Active Observation's 94% vs 64%. Nothing is fabricated.

Four errors remain:
- **MSU timing misread.** The "~1 s" in MSU 2026 is time its early-acceptance logic already reclaims, not time it still spends waiting.
- **Wrong first author.** The Visibility Maximization Controller paper is He et al., not Newbury et al.
- **Wrong citation.** The "observation-referenced state" citation (2610.14191) is a surgical tissue-forecasting paper, not a tracker.
- **Unverified details.** The "enter/leave/gap min-cost-flow" description of the Bise-Yin-Kanade paper has not been checked; the CMU host is blocked here.

Novelty holds in its narrow form. About 15 arXiv searches turned up no evaluated many-fruit identity handoff between a static camera and a wrist camera. But the novelty table leaves out several of the closest prior systems, and the core method is thin for a CV venue: it is essentially calibrated multi-camera tracking where the moving camera's pose comes from the arm's kinematics.

The biggest weaknesses are not factual:
1. **The association step as written does not work.** A standard single-commodity flow network cannot express "the same fruit seen by both cameras at the same moment".
2. **The evaluation is circular and underpowered.** Ground-truth IDs are made with the same projection the method uses, and about 240 sequences spread over 48 cells gives about 5 per cell, against a 2-3% go/no-go threshold.
3. **"Wrong twin" is never shown to be a real failure.** If both look-alike fruits are ripe, picking the other one may do no harm.
4. **The timeline ignores the student's status.** It assumes full-time lab work from January 2027 and three papers in year 1, while the Fall-2027 PhD application deadline is probably imminent (today is 2026-12-12).

The plan also needs an ethics/safety section, a data-release plan, a compute budget, a statistics plan, and a much shorter first pitch to Prof. Yin.

Verdict: strong, honest skeleton. It needs a corrected association formulation, a redesigned evaluation, a scope cut, and a status-dependent schedule before it goes to Yin.

## Issues

### [high] modules M5 / C4 / pitch_points[0] / yin_link of M5 (sliding-window min-cost-flow across two views)
- Issue: The formulation is technically unsound as written. In a single-commodity min-cost-flow graph, each unit of flow is one temporally ordered path (one identity). A fruit seen by G and W at the same moment produces two simultaneous detections, and a 'cross-view link' edge cannot force both onto one identity: the flow will pick one tracklet or double-count. Multi-view constraints break the flow structure. Also, Bise-Yin-Kanade ISBI 2011 is described in the yin dossier only as 'a MAP formulation solved by linear programming' over tracklet hypotheses, which includes division, not min-cost flow. The 'enter, leave and gap hypotheses' detail is unverified (the ri.cmu.edu PDF is proxy-blocked, and the round-1 verifier marked it unverifiable). A CV reviewer, and Yin himself, will catch both points.
- Fix: Pick one of three fixes:
- (a) Fuse first, then link. At each time step, merge G and W detections into joint 3D fruit hypotheses using M2/M4 costs (Hungarian matching with dustbins), then run min-cost flow over time on the fused nodes.
- (b) Use Bise-style hypothesis selection: an LP/ILP over enter/leave/translate/gap/merge hypotheses, with 'same fruit, two cameras' hypotheses and exclusivity constraints.
- (c) Use a lifted or constrained formulation solved by Lagrangian relaxation.

Say explicitly which one is used and why. Describe the lineage as 'global hypothesis-selection LP for tracklet association (Bise, Yin, Kanade, ISBI 2011)', not 'min-cost flow'. Re-read the ISBI paper before claiming enter/leave/gap. Also state the online commit policy: the servo acts on the current tentative assignment and the window LP revises it. RAL must be defined against that policy.

### [high] evaluation.datasets[0] (ground truth) and H1 / RQ1 (regime map, 2-3% WTR gate)
- Issue: Two problems with the evaluation.
1. **Circular ground truth.** Cross-view IDs are made by 'ChArUco plus multi-static views, projected through FK, refined with SAM 2', which is the same kinematic projection plus SAM pipeline the method uses (M2/M3). Errors shared by the ground truth and the method (FK and hand-eye bias, SAM mask drift) become invisible, which flatters every FK-based method against appearance baselines.
2. **Too few samples per cell.** The v1 design is 3 mock-ups x 4 spacings x 2 occlusion levels x 2 lighting conditions = 48 cells across about 240 sequences, so about 5 per cell. A per-cell WTR of 2-3% cannot be estimated at that size: the binomial confidence interval spans tens of points. The pre-registered gate is therefore underpowered. Picks also move neighbouring fruit, so surveyed positions go stale after each pick, which breaks the ground truth for the ledger write-back metrics (H5).
- Fix: Ground truth:
- Make identity labels independent of FK. For example, give each artificial fruit a unique marker that only a separate GT camera can see (a fiducial on the hidden side or stem), or have humans label IDs only in handoff and re-acquisition windows, with an inter-annotator agreement score.
- Re-survey after every pick.

Statistics:
- Count handoff events, not sequences, as the unit.
- Fit the regime map as a logistic/mixed-effects regression over continuous factors (spacing/diameter, depth sigma, speed, FK error), not per-cell rates.
- Use a fractional-factorial design and run a power analysis that sets n per condition.
- Report Wilson CIs. Use paired tests (McNemar, paired bootstrap) because all baselines run on the same sequences.
- Let dense synthetic Monte Carlo carry the map, with real data as calibration checkpoints in a few cells.

### [high] problem_statement / reviewer_objections (missing objection) / metrics WTR
- Issue: The proposal never shows that a 'wrong twin' is actually harmful. If both look-alike fruits are ripe, picking the other one is often fine. A skeptical reviewer will ask why identity matters at all; the same applies even more strongly to S6 bin picking of identical parts. The evidence for frequency is weak:
- Detect2Grasp lists 'approach a nearby fruit rather than the intended target' last, under heavily noised depth. Its most frequent failure was link collision (checked in the full text).
- In its field test, approach occlusion did not occur because foliage had been removed.

The WTR closed-loop rule ('stops within 1 cm of a non-target fruit') is also ambiguous when twins are within one diameter: stopping 1 cm from the target can be within 1 cm of the twin.
- Fix: Add an objection and answer: 'Why does picking the other ripe fruit matter?' Answer it with measured consequences:
- silent identity swaps that corrupt the ledger (double attempts, missed fruit, lower harvest completeness);
- twins that differ in ripeness or defects visible only up close;
- trajectory and collision plans computed for the selected target (link to MSU's branch-strike failures and Seol's ordering);
- monitoring use cases where identity is intrinsic (S4).

Split WTR into 'benign swap' and 'harmful swap' (unripe, unreachable, collision, ledger corruption). Define closed-loop WTR by nearest-centroid assignment of the final end-effector point, or by contact, confirmed from post-hoc video. Report the base rate of twins in real plants (see the seasonality issue) to show the problem is common.

### [high] phases (P0-P4) and questions_to_ask_yin[9]
- Issue: The timeline is not feasible for one new student and ignores their status.
- P1-P2 assume full-time lab work, a robot and GPUs from January 2027. Yet Yin recruits for Fall 2027, and the student may be an external applicant. Today is 2026-12-12, so the PhD application deadline is probably days or weeks away (US CS deadlines usually fall in mid-December to mid-January; not verified here).
- Year 1 targets three papers (a workshop paper, RA-L/ICRA in September 2027, and WACV or CVPR 2028) while also building the rig, envelope study, ledger, LP, learned affinity, closed loop, 240 sequences, 2k synthetic sequences, W2G and write-back.
- P0 (4 holiday weeks) packs in a Helios/AgML setup (a C++ GPU ray tracer), four baselines, a regime plot, DROID residuals, an SO-101 build plus 20 real approaches, a video and a deck. SO-101 parts shipping alone can take weeks.
- Fix: Give two schedules:
- (A) Current SBU student or RA: roughly the plan, but cut to one paper per year.
- (B) External applicant: before admission, only a lightweight P0. Everything else starts in about August 2027.

Tell the student to confirm the SBU CS Fall-2027 deadline today and send Yin a short email now, not after a 4-week pilot.

Cut P0 to:
1. a numpy Monte Carlo regime simulator (fruit constellations plus depth/FK/hand-eye noise models from Liu 2025 and MSU);
2. B3/B5 on that simulator;
3. one regime plot;
4. a one-page pitch.

Drop the DROID residuals: those are Franka FK errors, which do not represent the SO-101. Move the go/no-go gate to the end of P1, once noise has been measured on the rig. Reorder the work:
- Year 1: benchmark v0/v1, regime map, offline LP association (RA-L/ICRA).
- Year 2: closed loop and write-back.
- Year 2-3: W2G (A1).

### [high] novelty_vs_prior and evaluation.baselines (missing closest prior work and baselines a reviewer would demand)
- Issue: The table leaves out several closest priors found in the dossiers or fetched here:
- **HortiBot** (2403.15306): an observer arm with a ZED2i and a D405 builds a world model by 'online data association' and does online fruit following during grasping. That is a kinematically posed camera plus a ledger.
- **CLASP** (2609.18051): global ZED 2 to an eye-in-hand D435 at a scan pose 140 mm away; clusters are 'tracked across frames within that scan, with the set reinitialized for each new scan'.
- **Azizkhani 2023** (2303.08947): switches from eye-to-hand to eye-in-hand at 6 cm, with fused feedback.
- **Beldek 2025**: learned fixed-plus-wrist fusion.
- **Liu et al. 2025** (COMPAG 237:110634): a dual-view fruit-localization paper, used only for numbers (agri 'Missed items').
- **A3N** (Wang et al. COMPAG 2022): global-to-local scanning.
- **Classic cooperative visual servoing**: Flandin/Chaumette/Marchand ICRA 2000; Lippiello CDC 2005 / T-RO 2007; Kermorgant ICRA 2011.
- **Li et al.**, TIE 2022: hybrid uncalibrated visual servoing for harvesting.

Baselines a reviewer will ask for are also missing:
- a learned global association solver: Brasó & Leal-Taixé, CVPR 2020 (1912.07515), and the GNN cross-camera association of 2201.06311;
- the simplest strong engineering baseline: project the G target mask into W and prompt SAM 2/3, then track with SAM memory;
- a multi-view LeRobot ACT/Diffusion Policy using G+W images (EPACT, 2509.14530, shows two-view ACT helps under occlusion).
- Fix: Add rows for HortiBot, CLASP, Azizkhani, Beldek, Liu 2025, A3N, classic cooperative visual servoing and Li et al. TIE 2022, each with a one-line difference. Key differences:
- HortiBot: no static camera and no wrist-to-ledger handoff among twins.
- CLASP: per-scan re-initialization, no persistent cross-view IDs.
- Azizkhani, Beldek and the visual-servoing papers: a single target.

Read Liu 2025 before the meeting. Add B12 (projection-prompted SAM 2/3), B13 (MPN or GNN neural association over the same G+W graph), and a closed-loop B14 (target-conditioned ACT on G+W in LeRobot). Avoid the word 'first' in C3; say 'to our knowledge'.

### [medium] RQ3 / M4 / pitch_points[4] / Hook (SplitDiffGrasp reuse)
- Issue: The SplitDiffGrasp link is overclaimed. Its MultiViewEncoder is a scene-level point transformer pretrained with cross-view contrastive alignment over K=4 depth views of the same scene, evaluated on GraspNet-1Billion, DexGraspNet-2.0, GraspClutter6D and A2. M4 needs per-instance embeddings that separate look-alike fruit across a 5-10x scale gap. A 2-3 cm strawberry at 0.8 m from a D435i yields very few depth points.

The Hook sends the target cloud to a 6-DoF object-grasp model, but fruit detachment is peduncle- or twist-based. That is not cluttered-object grasping, and the SO-101 stock gripper is not the gripper SplitDiffGrasp was trained for.

The pitch also names an undefined 'HandoffNet'.
- Fix: Reword it as: 'we adapt the cross-view contrastive pretraining recipe of SplitDiffGrasp to instance-level fruit embeddings'. Do not claim checkpoint reuse until a pilot shows it transfers. Keep the grasp hook as an optional demo with a caveat, or tie it to the peduncle/approach pose instead. Remove 'HandoffNet' or define it once.

### [medium] RQ1 gate + M4 conditional + fit with Yin's taste
- Issue: Every learned part depends on geometry failing. If the P0/P1 gate drops M4, what is left (benchmark, regime map, an LP over FK projections, arm masking) is mostly systems and evaluation. Yin's record is method-centric ML (CVPR/ECCV/NeurIPS/MICCAI), with recurring themes of uncertainty, disentanglement and label efficiency. So the most likely outcome of the honest gate is a project that fits his taste worst. A CV reviewer may also call M2+M5 'calibrated multi-camera tracking where one camera's extrinsics come from the arm's kinematics'.
- Fix: Add a learned component that is useful whatever the gate shows. For example:
- learn per-fruit heteroscedastic uncertainty (depth and occlusion covariance predicted from G image crops and visibility) and feed it into M2/M5, checked with NEES; or
- train a differentiable/neural association solver on synthetic G+W graphs.

Both fit Yin's uncertainty and disentanglement themes, and both help even where plain geometry mostly works. Keep A1 (W2G) as the explicit fallback 'ML paper'.

### [medium] alternative_directions A2 summary; scenario_cards S3 global_camera_role
- Issue: The MSU timing is misread. The design says A2 'removes the about 1 s per cycle MSU spends waiting for the arm to clear' and S3 says '(MSU waits about 1 s per cycle)'. The MSU 2026 full text says the decoupled early-acceptance mechanism is 'reclaiming approximately 1 s of otherwise idle time per cycle' compared with a naive wait. A separate intermediate via-point also saves about 1 s. The remaining wait for Arm i to clear the field of view is not quantified anywhere. S3 also still lists 'exposure 101' as a reason, although its own note (and MSU 2026) says exposure failures were eliminated.
- Fix: Rewrite as: 'MSU 2026 still acquires frames only after the arm has cleared the camera's view (its early-acceptance logic already reclaims about 1 s per cycle compared with waiting for both arms). The remaining wait is unmeasured, so we will measure it.' Remove 'exposure 101' from S3's bullet list.

### [medium] novelty_vs_prior (VMC row); M3 how; H3
- Issue: Three citation or modelling errors:
1. 'Newbury et al., Visibility Maximization Controller (2202.12557)': the arXiv first author is Kerry He (He, Newbury, Tran, Haviland, Burgess-Limerick, Kulić, Corke, Cosgun).
2. M3 cites 2610.14191 for the 'observation-referenced state', but that paper is 'Observation-Referenced Tissue Deformation Forecasting' for surgical tissue (submitted to ICRA 2027), not a tracker. Anchoring a track to its last valid observation is standard tracking practice.
3. H3 treats latency as a constant offset. SyncHeC estimates a single time offset (2.7 ms error, ±1.5 ms 95% CI, on a 7-DoF arm). LeRobot/UVC reads are software-timed and asynchronous, so jitter, not offset, will dominate on an SO-101. Detect2Grasp's tip camera is described as a 'low-cost wireless RGB camera'.
- Fix: Fixes:
1. Cite the controller as He et al. 2022.
2. Drop the 2610.14191 citation, or describe it accurately as borrowing a surgical forecasting idea.
3. In M0, measure per-frame timestamp jitter: an LED or blink test, or a fast-moving ChArUco board seen by both cameras. Report its distribution and propagate it, not just a constant delta. Prefer hardware timestamps (D4xx metadata or trigger) for G and W.

### [medium] RQ1 factors vs evaluation.datasets[0] (HandoffBench v1 design); system_overview G placement 0.6-0.9 m
- Issue: RQ1 lists range or global depth uncertainty, arm speed, measured FK error, wrist depth availability and leaf re-occlusion as drivers. But the v1 factorial varies only mock-up, spacing, leaf occlusion, lighting and target. Range, speed and FK regime are not dataset factors; they appear only as ablations.

The lab G placement of 0.6-0.9 m probably sits in the easy regime. MSU's unoccluded p95 at about 0.8 m is 2.96 mm. That figure is relative to the same camera's own unoccluded estimate, so it measures consistency, not absolute accuracy. Liu 2025 gives 3.13 mm RMSE at 30 cm and 24.72 mm at 150 cm. The predicted failure regime (about 25 mm) would therefore barely be sampled.
- Fix: Make G range (0.6 / 1.0 / 1.5 m), canopy-occlusion level and approach speed explicit factors of the dataset, using a fractional design. Log measured FK error per sequence. When citing MSU's 27.6 mm, call it the occluded-vs-unoccluded deviation of the same camera over 124 pairs, not absolute error.

### [medium] RQ4 / M7 / H4 (W2G 'hidden-fruit presence' labels)
- Issue: Training a fixed-camera image detector to report fruit that is fully hidden in G (no pixel evidence) is ill-posed. It teaches the detector to hallucinate, or to learn layout shortcuts specific to the mock-up. Only partly visible fruit (amodal extent) and ripeness have image support in G.
- Fix: Limit W2G image labels to partly visible fruit (amodal masks, size, ripeness). Turn fully hidden fruit into a spatial prior or occupancy map in the ledger that decides where to send the wrist next (link to S4 and A3), not into detector targets. Report results by visibility bin.

### [medium] scenario_cards S5 and S6
- Issue: Two scenarios rest on weak or contradicted evidence.
- **S5:** MSU 2026's own text says the two vertically stacked arms' target regions are largely separate ('in the vast majority of scenarios, Arm 1 does not enter the region assigned to Arm 2'). That undercuts duplicate targeting as a real problem in the very system cited. Active Observation (94% vs 76% reactive vs 64% fixed; dual Piper arms) is about single-target occlusion, not de-duplication.
- **S6:** in bin picking of identical parts, which instance is picked usually does not matter, so 'HS@1 among identical parts' needs a use case where it does (kitting with per-part inspection state, traceability).
- Fix: S5: either find evidence of overlapping workspaces (for example two SO-101s sharing one plant) or downgrade it to 'speculative' with no supporting claims. S6: reframe it around tasks where instance identity matters (a part that has been inspected or measured, partial assemblies, kit state), or keep it as a transfer of the ledger idea only.

### [medium] scenario_cards S1 (field site) and phases P4 / risks (seasonality)
- Issue: The lab mock-up copies tabletop strawberries; Robofruit's farm is a tabletop glasshouse (full text checked). The proposed field site is Long Island U-pick farms, whose growing system is unknown (possibly ground-level matted rows; not verified), so the camera geometry and occlusion would differ. Real twin incidence, the premise of the whole project, is only measured in P4 (2028).
- Fix: Before planning field work, check the candidate farm's growing system (tabletop or high tunnel vs matted row). Add a low-tech capture in June 2027: a tripod G camera plus a handheld or pole-mounted 'wrist' camera with a ChArUco board, no robot. Use it to measure twin incidence (neighbours within one diameter), depth noise and occlusion on real plants. Make it non-critical but early. For S2 grapes, note the late-summer-to-fall season (to verify) and LIHREC's research vineyard.

### [medium] hardware_bom / C6 / pitch_points[7] / M0 envelope (shutter factor)
- Issue: Problems with the BOM:
- **Cost:** the listed items add up to about $1.18k-$1.72k, so 'under about $1.5k' is optimistic, and only the $229.88 SO-101 BOM is verified.
- **Shutter study has no camera:** the envelope study sweeps 'rolling vs global shutter', but the BOM has no global-shutter camera.
- **Missing items:** routing and strain relief for the D405 USB3 cable on the small SO-101 wrist (cable drag also adds FK error), a host laptop or PC, and spare servos.
- **Picking may not be possible:** the stock SO-101 gripper probably cannot detach real strawberries or tomatoes. Without detachable mock fruit, 'harvest completeness' and consecutive picks cannot be measured repeatably.
- Fix: State a range (about $1.2-1.8k, excluding GPU; all prices except the SO-101 estimated). Add a global-shutter USB module, or drop the shutter factor. Add cable management and a host PC. Use magnet- or clip-attached artificial fruit so 'picks' can be repeated and reset. Keep closed-loop success as 'reach-the-right-fruit' on the SO-101 and real detachment only on the Lite 6.

### [medium] missing section: compute / latency budget (evaluation.metrics last item only)
- Issue: There is no compute plan or real-time target. The online path runs a detector, SAM 2/3 and DINOv2 on two streams plus a windowed LP. Helios needs GPU ray tracing (OptiX or Vulkan). Contrastive pretraining needs GPUs. Empire AI access is unverified. Without a target rate, closed-loop results cannot be interpreted; the scenarios dossier cites ACT running at 15 Hz on a Jetson AGX Orin as a student-scale reference.
- Fix: Add a compute section:
- which modules run online (YOLO-seg, projection, LP) and which offline (SAM 3 labelling, DINOv2 features);
- a target handoff-loop rate (for example ≥15 Hz on one RTX GPU) and per-module latency budgets;
- GPU hours for Helios rendering and pretraining;
- a fallback if lab GPUs are limited.

Ask Yin for the specific GPU type and count.

### [medium] missing section: ethics, safety and data release
- Issue: Not covered:
- **Field and public safety:** grower consent; people (U-pick customers, workers) appearing in field video; compensation for damaged produce; arm safety near people (Lite 6 in the field, and any HRC scenario).
- **Approvals and agreements:** IRB determination for S6 human data; data-use agreements for surgical datasets in S7.
- **Licence carry-over:** Laboro Tomato is CC BY-NC-SA 4.0, so detector weights trained on it carry non-commercial terms.
- **Release plan:** only a format is named (LeRobotDataset/TrackEval). There is no host, licence, datasheet, split policy or test-set policy.
- **Unconfirmed data sources:** AgriSORT's data ('Code and dataset will be soon available') and WUR's real MOT data were not confirmed as released, yet both are listed as datasets to use.
- Fix: Add a half-page plan covering:
- **Field:** written grower permission; capture outside public hours or with face blurring; a stop-and-retract safety protocol; check with the IRB on whether bystander video needs review.
- **Data:** HandoffBench on the HF Hub (LeRobotDataset) plus a Zenodo DOI; CC BY 4.0 for the data you collect; a datasheet; splits by plant arrangement or scene with a held-out test layout; release of URDF, calibration files, the synthetic generator and the TrackEval metric code.
- **Licences:** name the licence limits inherited from pretraining datasets.
- **Third-party data:** mark AgriSORT and WUR data as 'if available'.

### [low] funding_routes / pitch_points[8] / S1 & S3 local_site_or_partner
- Issue: Some arguments rest on items the task's correction list says to treat as UNVERIFIED:
- Suffolk County '$364M, 4th in NY' in the pitch;
- 'Cornell's new agricultural-robotics center with LIHREC as a field site' as a partner pillar;
- NIFA deadlines (4 Dec 2025, 15 June 2026);
- the '$1.5k rig'.

The fact checks found secondary or snippet support, but the harness rules take precedence.
- Fix: Take the Suffolk numbers out of the pitch, or put them in a footnote as 'per a secondary 2022-Census table'. Describe the Cornell centers as 'reported (Nov 2026 / Sept 2026); verify before naming people'. Drop past NIFA dates, since they add nothing. Use 'low-four-figure rig' instead of '$1.5k'.

### [low] yin_link fields (M0, M1, M3) and pitch_points[0]
- Issue: Small inaccuracies in how Yin's work is cited:
- M1's state list includes 'divide', against the design's own no-mitosis rule.
- M3 cites 'Yin and Collins ... CVPR 2007/2008' for re-detection under camera motion. Only CVPR 2008 (hybrid local/global mode-seeking, airborne video) fits; CVPR 2007 is MRF moving-object detection.
- The Sci Data 2018 dataset is Ker et al. with Yin as a co-author (author order unverified), not 'his' benchmark.
- The ISBI 2011 'enter, leave, gap' specifics are unverified.
- Fix: Remove 'divide' from M1. Cite CVPR 2008 only in M3. Write 'co-authored the Sci Data 2018 cell-tracking dataset'. Re-check the ISBI 2011 paper before the meeting and use whatever hypotheses it actually defines.

### [low] problem_statement (bullet on current practice)
- Issue: Two quotes are used slightly out of context:
- HarvestPoint-ACT is grouped under 'keeps stale global coordinates', but it has no global camera. Its stale estimate is the last wrist-derived harvest point, held in the base frame.
- Robofruit's 'targeted berry might change without a change in reality' comes from its target-scheduling discussion (selection instability when the RGB-D viewpoint changes), not from cross-camera tracking. It is still apt, but the context should be stated accurately.
- Fix: Change to 'keeps a stale base-frame estimate from the wrist camera (HarvestPoint-ACT) or the global camera (Seol 2026)'. Introduce the Robofruit quote as 'its authors note target selection becomes unstable when the viewpoint changes'.

### [low] evaluation.metrics (HS@1, RAL)
- Issue: The metrics are underspecified:
- HS@1 has no denominator for targets the wrist never detects, and no rule for detection gaps.
- RAL needs per-frame visibility ground truth (occlusion start and end) that the labelling protocol does not produce.
- 'SAM 3 plus geometry adaptation' is never defined.
- Fix: Define:
- HS@1 over all selected targets, counting never-detected targets as failures and reporting them separately;
- occlusion events from 3D ground truth plus a z-buffer or amodal-mask test against the observed depth;
- the SAM 3 plus geometry baseline in one sentence.

Also fix the commit policy used when scoring RAL (see the M5 issue).

### [low] pitch_points / questions_to_ask_yin (presentation)
- Issue: The pitch is too long for a first contact: 10 pitch points and 12 questions. It recites Yin's grant numbers back to him, which can read as presumptuous. It does not mention getting robot access through other SBU labs, although Yin's own robotics papers were simulation-heavy or done with Amazon, and his lab may have no arm.
- Fix: Write a ≤1-page English email:
- 3 bullets: the look-alike handoff problem as global data association; an honest 'we first measure when geometry suffices' plan; a benchmark plus label-efficiency fit with his lab;
- one figure (a 'wrong twin' frame pair, or the P0 regime plot);
- a request for a 20-minute meeting;
- a line on the student's status and application.

Keep 4 questions for the meeting: hardware and GPUs; paper preference (benchmark first or method first); whether agriculture is acceptable as the domain; student status and timeline. Add: 'Could I use robot hardware with Prof. Ryoo's or Prof. Chakraborty's group if your lab has none?' Drop the grant list from the pitch.

## Missing
- A technically valid association formulation for simultaneous G+W observations (fuse-then-link, a hypothesis-selection ILP, or a constrained flow), plus an explicit online commit policy for the servo
- A ground-truth protocol for cross-view IDs that does not depend on FK projection or SAM (unique fruit markers or human-labelled handoff windows), with re-survey after each pick
- A statistical analysis plan: unit of analysis, power and sample size per factor, regression-based regime map, CIs, paired tests, and pre-registered realism ranges taken from measured field distributions
- Consequence analysis for wrong-twin events (benign vs harmful swaps, ledger corruption), with a matching reviewer objection and answer
- A timeline that depends on student status, and an immediate check of the SBU CS Fall-2027 PhD application deadline (today is 2026-12-12)
- Ethics and safety: grower consent, bystander and worker privacy in field video, IRB determination, arm safety near people, produce-damage compensation, surgical data-use agreements
- A data-release plan: host (HF Hub LeRobotDataset plus Zenodo DOI), licence, datasheet, splits by scene layout, held-out test policy, released URDF, calibration files and synthetic generator, and licence limits inherited from pretraining datasets
- A compute and latency budget: online vs offline modules, target loop rate, GPU hours for Helios and pretraining
- Missing related work: HortiBot, CLASP's per-scan tracking, Azizkhani 2023, Beldek fusion, Liu et al. 2025 COMPAG dual-view localization, A3N, classic eye-in-hand/eye-to-hand cooperative visual servoing (Flandin 2000, Lippiello 2005/2007, Kermorgant 2011), Li et al. TIE 2022
- Missing baselines: projection-prompted SAM 2/3 tracking, a neural or GNN association solver (1912.07515, 2201.06311), and a target-conditioned multi-view ACT/Diffusion Policy on G+W
- An early real-plant measurement of twin incidence and depth noise (June 2027 low-tech capture) instead of waiting for 2028
- A learned component that stays useful even if the geometry gate drops M4 (e.g., learned per-fruit uncertainty or a differentiable association solver), to fit Yin's ML taste
- Detachable artificial fruit (magnet or clip) for repeatable consecutive-pick experiments on the SO-101; a global-shutter camera if the shutter factor is kept; wrist-cable management
- A plan for robot and lab access (Ryoo or Chakraborty labs, Amazon collaborators) given that Yin's prior robotics work may have relied on simulation or Amazon hardware
- A ≤1-page first-contact email and a 4-question meeting agenda in place of the 10 pitch points and 12 questions
