# Round 2 adversarial novelty judgment

## Ranking
1. Don't Pick the Twin: Kinematics-Linked Identity Handoff from a Global Camera to a Wrist Camera
2. Known Pose, Unknown Identity: Kinematics-Anchored Global Data Association between Exocentric and Eye-in-Hand Cameras (KAGA)
3. Two Eyes, One Label: Kinematically-Linked Global and Wrist Co-Teaching for Label-Efficient Harvest Perception
4. Glance, Peek, Pick: A Fixed-Camera Fruit Ledger that Spends Wrist-Camera Views for Selective Harvesting of Cluster Crops
5. Pushed by the Hand, Blown by the Wind: Kinematics-Split Diffusion for Anticipatory 4D Tracking with Global and Eye-in-Hand Cameras (SplitSway)
6. Never Blind, Never Idle: Kinematics-Gated Fusion of a Fixed and a Wrist Camera for Continuous Apple Harvesting

## Known Pose, Unknown Identity: Kinematics-Anchored Global Data Association between Exocentric and Eye-in-Hand Cameras (KAGA)
- Verdict: partially_novel; scores: {'novelty': 6, 'yin_fit': 9, 'feasibility': 4, 'impact': 6, 'publishability': 6, 'scenario_breadth': 7}
- Strongest point: It fits Prof. Yin almost perfectly. 'Cell tracking with a moving microscope whose pose you know' links Bise-Yin-Kanade LP association, Yin & Collins re-detection after occlusion, Exo2EgoPolicy (from unknown to known extrinsics) and his label-efficiency line. The problem formulation, sitting between static MTMC, moving-camera MOT and ego-exo correspondence, is crisp, and no paper found does many-instance identity association between a static camera and a kinematically posed wrist camera.
- Change to be novel: Step 1: show, before building anything, that the problem is hard. Measure wrong-fruit and ID-switch rates of the Robofruit-style back-projection baseline and the HarvestPoint-ACT conservative rule as functions of neighbour spacing, G-track depth uncertainty and arm speed.

Step 2: re-centre the method on the error source that actually dominates. That is the range- and occlusion-dependent uncertainty of the G track (about 25 mm at 1.5 m; MSU occluded-apple p95 27.6 mm, verified in the PDF), plus FK error on cheap arms. Latency should not be the lead, because it is calibrated away offline.

Step 3: make the defensible novelty LP global association with wrist-born tracks (the roughly 60% of fruit G never sees) and gap-bridging. Present calibration as an online-refinement experiment, not a core contribution. Drop the HECK citation: arXiv 2611.41721 is withdrawn.

**Major flaws**
- Missed direct prior art: Robofruit (JFR, 2301.03947) already associates the target across cameras by calibrated back-projection with lowest image-plane error and keeps the association during arm motion. The paper's 'no dedicated handoff method' premise is overstated.
- The hard problem is not demonstrated. HarvestPoint-ACT's simple conservative rule already avoids wrong-twin switches; MOT-DETR is resilient to pose noise; Detect2Grasp's wrong-fruit event appears only under artificially noised depth. No paper quantifies how often handoff errors occur, so the whole method may solve a rare event.
- The latency argument is a strawman. 87 ms is SyncHeC's reference latency, which SyncHeC estimates to about 2.7 ms error. After one offline calibration the 9-26 mm displacement shrinks to under 1 mm.
- Association-calibration EM is standard VIO practice (online temporal and extrinsic calibration with tracked features, 1808.00692). With a handful of fruit near the image centre, hand-eye rotation and translation are poorly observable, so expect degenerate or tiny gains.
- The scope is 3-4 theses: KPU, the GeoAssoc transformer, LP with birth/death/split, EM calibration, label-efficient training, a benchmark, and transfers to DROID, RH20T, factory and surgery. One new student with modest hardware cannot deliver this in 30 months, and the transfers to DROID/RH20T lack the look-alike multi-instance problem that motivates the method.
- It cites HECK (arXiv 2611.41721), which is withdrawn ('accidental public upload of an unfinished internal draft').
- The motivation reuses Detect2Grasp's approach-phase occlusion as a field problem, but the authors report it did not occur outdoors.
- 'Mitosis = cluster resolving into individual fruits' is a strained analogy. A G blob splitting at close range is a detection-granularity problem, not lineage.

**Closest existing works**
- Autonomous Strawberry Picking Robotic System (Robofruit), Parsa et al., JFR (2023) https://arxiv.org/abs/2301.03947: Fetched PDF. The top-camera 3D target is back-projected through calibration into three other cameras, and the detection with the lowest image-plane error becomes the target in each view. That association is then kept 'for any arm movement' for fine alignment. This is the geometry-only cross-camera target handoff already published in a field harvester, and KAGA does not cite it.
- Precision Harvesting in Cluttered Environments (Detect2Grasp), Koe et al. (2025) https://arxiv.org/abs/2501.19395: Global D435i plus an in-finger RGB camera; servos on the detection closest to the image centre. Fetched text: under heavily noised depth 'the manipulator would approach a nearby fruit rather than the intended target'. So the wrong-twin failure exists but is not quantified. Approach-phase occlusion 'did not occur in the outdoor setting' because outer foliage had been removed.
- HarvestPoint-ACT, Hu et al. (2026) https://arxiv.org/abs/2608.18446: Fetched text: 'neighboring fruits often look alike, so an incorrect visual match changes the policy's target'. It solves this with conservative mask-overlap plus 3D-distance matching and a stale base-frame estimate. This is a simple, working rule KAGA must beat.
- Real-time object pose recognition and tracking with an imprecisely calibrated moving RGB-D camera (Pauwels, Ivan, Ros, Vijayakumar, IROS 2014) (2014) https://researchr.org/publication/PauwelsIVV14: Seen only via search-result abstract snippets; full text not fetched. It tracks more than 100 objects plus the manipulator with an imprecisely calibrated camera, using proprioception and kinematic constraints. It is precedent for kinematics-constrained multi-object tracking under calibration error.
- Online Temporal Calibration for Monocular Visual-Inertial Systems (Qin & Shen, IROS 2018) (2018) https://arxiv.org/abs/1808.00692: Jointly optimizes the sensor time offset, extrinsic states and tracked feature locations online. KAGA's association-calibration EM (hand-eye X plus latency delta, refined from tracked landmarks) is this standard VIO practice moved to a joint-encoder/camera pair.
- MOT-DETR (Rapado-Rincon et al., COMPAG 2024) (2024) https://arxiv.org/abs/2311.15674: 3D fruit MOT from an arm camera using robot poses; resilient to moderate pose noise (HOTA -1.88, not significant on real data). This suggests that explicit FK-uncertainty propagation may buy little at realistic noise levels.
- AnchorHEC / SyncHeC (2026) https://arxiv.org/abs/2611.02884: Targetless joint wrist+fixed calibration, and spatio-temporal calibration with latency error of about 2.7 ms (https://arxiv.org/abs/2611.02999). Once run, residual latency is a few ms, which makes KAGA's '87 ms uncompensated latency' scenario a strawman.
- Learning Cross-View Object Correspondence via Cycle-Consistent Mask Prediction (CCMP, CVPR 2026) (2026) https://arxiv.org/abs/2602.18996: Ego-exo object correspondence with a cycle-consistency loss and test-time training. It is the non-metric cousin of KAGA's metric cycle loss.
- Know Thyself: Transferable Visual Control Policies Through Robot-Awareness (ICLR 2022) (2021) https://arxiv.org/abs/2107.09047: Renders the robot from its model and joint states and compares it with observed depth to handle occlusion. KAGA's FK-rendered 'occluded-by-robot' mask is an existing tool, not a contribution.
- CalibFree: calibration-free multi-camera MOT (2026) https://arxiv.org/abs/2605.09245: Cross-view identity with no calibration on pedicel-free human MOT data. It covers the opposite end of the extrinsics spectrum.
- Algorithm Design and Integration for a Robotic Apple Harvesting System (Zhang et al., IROS 2022) (2022) https://arxiv.org/abs/2203.00582: Extrinsic transform plus IoU and fuzzy fusion between two static cameras.

## Pushed by the Hand, Blown by the Wind: Kinematics-Split Diffusion for Anticipatory 4D Tracking with Global and Eye-in-Hand Cameras (SplitSway)
- Verdict: partially_novel; scores: {'novelty': 5, 'yin_fit': 8, 'feasibility': 2, 'impact': 4, 'publishability': 5, 'scenario_breadth': 6}
- Strongest point: It speaks Yin's current language: the split deterministic/stochastic latent from 'Fixed Reality, Diffused Possibility', PhysioSplat's rigid-tool versus deformable-tissue decomposition, and his anticipation work. It also offers a natural MICCAI transfer (tool-induced versus physiological tissue motion with kinematic endoscope pose).
- Change to be novel: Drop the diffusion residual and the dual-camera framing as lead claims. The publishable kernel is 'FK-exact ego-motion removal plus action-conditioned (PointWorld-style) forecasting of fruit and peduncle 3D tracks from a wrist camera under contact', with a measured link to grasp outcome.

First show that fruit displacement during approach exceeds the gripper's capture region often enough to matter. MSU 2025 counted only 14 'interference' failures against 207 occlusion failures, and MSU 2026 gives no branch-strike count.

If the stochastic part is kept, compare it against the 2610.14191 periodic residual and show multimodality actually occurs in real fan data.

**Major flaws**
- Weak 'why multi-camera'. The known-input/exogenous split needs neither two cameras nor a global view; the strongest prior (2610.14191) does it from one endoscopic view. The global camera's role (the 'wind descriptor from foliage') is speculative.
- Dynamic-baseline triangulation of peduncles between a camera 1-1.5 m away and the wrist is implausible. Peduncles are millimetre-thin, usually occluded from the far view, and below the far camera's depth resolution (about 25 mm error at 1.5 m).
- Small practical impact. In MSU 2025's 130 field videos, branch interference (14) is dwarfed by occlusion (207) and clusters (159). Greenhouses (strawberry and tomato, the cheapest testbeds) have little wind. DualLQR shows moving-target grasping works once the state is known, so the hard part is sensing, not forecasting.
- Ground truth for fruit and peduncle trajectories inside a canopy (fiducials on fruit backs, fan rig, mocap) is a large engineering project, and stiffness identification from brief contact pushes is likely ill-posed.
- Real-time diffusion (consistency-distilled, at least 10 Hz) plus a physics integrator plus point tracking on edge hardware, before closed-loop control even starts, makes this the least feasible idea for one student.
- The 'diffused possibility' analogy is loose. In SplitDiffGrasp the stochastic latent models unobserved static geometry, not exogenous temporal forcing, so reviewers will see the Yin link as branding.

**Closest existing works**
- Observation-Referenced Tissue Deformation Forecasting with Tool-Driven and Residual Dynamics (2026) https://arxiv.org/abs/2610.14191: Same known-input plus residual split: deformation is driven by the known preplanned tool trajectory, plus an optional residual. It shows observation referencing gives the largest gain and the residual helps only when motion is periodic, which suggests SplitSway's stochastic branch may add little.
- PointWorld: Scaling 3D World Models for In-The-Wild Robotic Manipulation (2026) https://arxiv.org/abs/2601.03782: A pretrained 3D world model that forecasts per-pixel 3D displacements in response to robot actions, which are represented as 3D point flows of the robot geometry. This is essentially SplitSway's 'known robot geometry drives the deterministic response' branch, at scale.
- Know Thyself: Transferable Visual Control Policies Through Robot-Awareness (ICLR 2022) (2021) https://arxiv.org/abs/2107.09047: Splits dynamics into an analytical, robot-specific module and a learned world-dynamics module. The 'robot motion is known, world response is learned' decomposition predates SplitSway.
- Learning Physics-Guided Residual Dynamics for Deformable Object Simulation (PGRD) (2026) https://arxiv.org/abs/2607.13451: Spring-mass physics backbone plus a learned residual, evaluated on real tracked 3D points. It is the deterministic version of SplitSway's hybrid dynamics.
- PhysCoRe: Physics-Corrected Residual World Models (CoRL 2026) (2026) https://arxiv.org/abs/2607.20653: Differentiable MPM with material-from-motion identification plus a residual correction network. It covers the online system identification and residual-correction ideas.
- Towards Robotic Tree Manipulation: Leveraging Graph Representations (2023) https://arxiv.org/abs/2311.07479: A GNN forward model of spring-damper tree deformation under robot contact, which is the deterministic plant-graph branch.
- Modeling Branches for Active Manipulation using Iterative Parameter Estimation (IROS 2026) (2026) https://arxiv.org/abs/2606.19314: FEM branch models with material parameters identified from observed deformation.
- OrchardWorld-Sim (2026) https://arxiv.org/abs/2612.08044: An action-conditioned latent dynamics model for apple harvesting (branch contact, detachment), simulation only.
- DualLQR (van de Ven et al.) (2024) https://arxiv.org/abs/2409.16957: Grasping oscillating apples; the state came from OptiTrack, not vision.

## Never Blind, Never Idle: Kinematics-Gated Fusion of a Fixed and a Wrist Camera for Continuous Apple Harvesting
- Verdict: partially_novel; scores: {'novelty': 4, 'yin_fit': 4, 'feasibility': 3, 'impact': 6, 'publishability': 5, 'scenario_breadth': 6}
- Strongest point: It confronts the strongest reviewer objection head-on. The proposal to measure the eye-in-hand blur and depth envelope is the only one among the six that turns MSU's untested 'eye-in-hand causes blur and depth degradation' assertion into an experiment. It also builds directly on the largest field system's own stated future work.
- Change to be novel: Strip it to the two pieces nobody has: (1) the measured wrist-camera blur and depth envelope (speed x range x exposure x shutter) for fruit, which turns MSU's assertion into data; (2) self-supervised 'arm-pass' training of proprioception-conditioned heteroscedastic reliability.

Publish these as a compact RA-L/benchmark contribution (ArmPass), and fold the rest into idea 5 as its global-view gating. Do not claim arm masking, factor-graph fusion or online delta/X estimation as contributions.

**Major flaws**
- Poor fit with Yin. It is a field-robotics systems paper (factor graphs, servo control, vacuum detachment, cycle-time attribution) aimed at ICRA/T-RO/COMPAG, while Yin publishes method-centric CV/ML. It needs apple-specific hardware (a vacuum end-effector, an apple fruiting wall, an orchard partner) that his lab does not have.
- Mismatched motivation. MSU's occluded-apple error (p95 27.6 mm) comes from canopy occlusion of paired views, not from the arm occluding the camera. MSU's early acceptance already reclaims the ~1 s, and the idea itself concedes the cycle-time gains may be modest.
- Most 'contributions' are existing components: joint-state robot masks (Know Thyself, Isaac ROS), dual-view EKF fusion (2510.05536), online extrinsic and time-offset states (VIO practice), gripper-in-camera calibration (EasyHeC/CtRNet).
- The arm-pass self-supervision assumes the canopy is static 50-500 ms around the arm's passage. But the arm brushes branches and shifts apples (an MSU failure mode), so the 'clean' frame is not ground truth for the corrupted one.
- The online drift-estimation claim rests on unmeasured drift: field vibration drift is unquantified in every dossier, so injected perturbations may look artificial to reviewers.
- It requires mocap or surveyed-probe ground truth plus a Lite 6/xArm with vacuum, at $8-15k excluding mocap. Its field pilot depends on an unverified Cornell/orchard partnership.

**Closest existing works**
- A Modular Dual-Arm Apple Harvesting Robot with Enhanced Field Performance (Zhu et al., MSU) (2026) https://arxiv.org/abs/2606.14089: Fetched PDF. The arm traversing the fixed camera's view is documented; asynchronous early acceptance reclaims about 1 s per cycle; the discussion says an end-effector camera 'would enable visual servoing during the final approach'.

Table 4 numbers are correct (occluded MAE 8.882 mm, p95 27.596 mm), but they measure canopy occlusion on 124 paired instances, not arm occlusion.

MSU 2026 also states it eliminated the camera-exposure failures.
- Correlation-Aware Dual-View Pose and Velocity Estimation for Dynamic Robotic Manipulation (Zarei et al.) (2025) https://arxiv.org/abs/2510.05536: Eye-in-hand plus eye-to-hand fusion with adaptive EKFs on Lie groups on an xArm, tracking a moving target. This is the generic dual-view fusion core.
- Know Thyself (ICLR 2022), plus the NVIDIA Isaac ROS cuMotion robot segmenter (2021) https://arxiv.org/abs/2107.09047: The robot is rendered from joint states and its pixels masked or depth-tested. The Isaac ROS segmenter (https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_cumotion/isaac_ros_cumotion_robot_segmenter/index.html, seen in search results) ships joint-state robot masking for depth. The 'kinematic corruption renderer' is commodity apart from the blur dilation.
- Hybrid Multi-camera Visual Servoing to Moving Target (Cuevas-Velasquez et al., IROS 2018) (2018) https://arxiv.org/abs/1803.02285: Eye-to-hand plus eye-in-hand with rule-based switching on distance and occlusion.
- Design, Modeling, and Redundancy Resolution of Soft Robot for Effective Harvesting (Azizkhani et al.) (2023) https://arxiv.org/abs/2303.08947: Fixed 6 cm switch from eye-to-hand to fused eye-in-hand plus eye-to-hand; notes the gripper hides the berry from the fixed camera.
- Multi-vision-based Picking Point Localisation of Target Fruit for Harvesting Robots (Beldek et al.) (2025) https://arxiv.org/abs/2502.12406: Learned fixed+wrist fusion with mocap ground truth (24.02 to 4.40 mm).
- Active Observation for Robust Visual Servoing in Robotic Manipulation (CASE 2026) (2026) https://arxiv.org/abs/2611.30658: Addresses approach-phase occlusion with an observer arm; argues eye-in-hand is sensitive to hand-eye calibration.
- Real-time object pose recognition and tracking with an imprecisely calibrated moving RGB-D camera (Pauwels et al., IROS 2014) (2014) https://researchr.org/publication/PauwelsIVV14: Search-snippet level only. Continuous joint tracking of the arm and objects under imprecise calibration using proprioception and kinematic constraints.
- Online Temporal Calibration for Monocular Visual-Inertial Systems (2018) https://arxiv.org/abs/1808.00692: Online time-offset and extrinsic estimation inside the estimator. The proposed delta and X factor states are standard.
- Visibility Maximization Controller for Robotic Manipulation (2022) https://arxiv.org/abs/2202.12557: Avoids self-occlusion of an eye-to-hand camera by reshaping motion.

## Glance, Peek, Pick: A Fixed-Camera Fruit Ledger that Spends Wrist-Camera Views for Selective Harvesting of Cluster Crops
- Verdict: partially_novel; scores: {'novelty': 5, 'yin_fit': 6, 'feasibility': 3, 'impact': 5, 'publishability': 5, 'scenario_breadth': 5}
- Strongest point: It recognises that in cluster crops looking and picking share the same arm-time budget, and that each pick changes what is visible. The plant-level, across-picks loop (ledger write-back, ledger-staleness and completeness metrics) is not covered by single-target NBV, CLASP or HarvestPoint-ACT.
- Change to be novel: Cut it to one falsifiable claim. 'A fixed camera's persistent multi-fruit memory, written back after each pick, reduces wrong-target picks and repeat scans versus wrist-only rerank-after-each-attempt (HarvestPoint-ACT) and global-snapshot ordering (Seol).' Measure ledger staleness and wrong-target rate.

Drop the SplitDiffGrasp diffusion belief and the amortised value-of-view regressor until a simple visibility-based VoI baseline has been shown insufficient. Mechanical Search must be cited and beaten conceptually: pricing de-occlusion in seconds across many targets is the only new axis.

**Major flaws**
- An everything-system: ledger, kinematic handoff, a multi-view diffusion belief, an amortised VoI/VoP regressor trained by rendering in simulation, a receding-horizon planner, a scissor or two-jaw gripper, post-pick verification, a benchmark and field trials. Each piece is a paper and the integration risk is high for one student.
- The plausible outcome is a null or small result. The idea itself admits the planner reduces to Seol-style ordering when peeks do not pay. The Pareto-front 'informative null' framing will not survive CoRL or ICRA review.
- Value of information from SplitDiffGrasp sample dispersion is uncalibrated, and that encoder was trained on DexGraspNet/GraspNet clutter, not fruit. 'Pick as de-occlusion' needs a model of how neighbours move when a fruit is picked, which is not available.
- Its key components already exist: occlusion-aware reranking after each attempt (HarvestPoint-ACT), removal-for-visibility (Mechanical Search), generative-prior NBV (ATAP, MVP), attempt/abstain (UNCLE-Grasp, RCDH). The novelty is the integration only.
- Seasonal dependence on real fruiting plants plus cutting hardware. It also overlaps heavily with idea 5's handoff, which it needs as a prerequisite.

**Closest existing works**
- HarvestPoint-ACT (Hu et al.) (2026) https://arxiv.org/abs/2608.18446: Fetched text: 'A scheduler ranks fruits by occlusion and travel cost and reranks them after each attempt', with target persistence. This is occlusion-aware ordering with re-planning after each pick, done wrist-only.
- CLASP blueberry cluster picking robot (2026) https://arxiv.org/abs/2609.18051: Eye-to-hand cluster detection and target selection, plus eye-in-hand refinement and harvest verification (92%; 40.3% of clusters visible globally). This is the global-select, wrist-peek-and-verify loop without value-of-information pricing.
- Mechanical Search: Multi-Step Retrieval of a Target Object Occluded by Clutter (2019) https://arxiv.org/abs/1903.01588: Sequential removal of occluders to reveal a target, with learned policies. The 'pick as de-occlusion action' concept predates the ledger.
- Imagine then Verify (ATAP) (2026) https://arxiv.org/abs/2609.23504: A generative shape prior plus uncertainty-aware NBV that minimises expected entropy over hypothesised hidden affordances. This is the value-of-view core, for a single target.
- UNCLE-Grasp (2026) https://arxiv.org/abs/2601.14492: An attempt-or-abstain decision for leaf-occluded strawberries from dispersion across shape completions. This is the abstain action driven by completion samples.
- Do Not Cut When Uncertain: Rejectable and Calibrated Decision Heads for VLA Policies in Robotic Harvesting (2026) https://arxiv.org/abs/2609.35039: A calibrated reject/abstain interface for harvesting under occlusion.
- Seol et al., GA-based harvest ordering with global + end-effector cameras (2026) https://arxiv.org/abs/2611.07293: Global-camera ordering plus end-effector close-range execution (70.7%, 40 vs 55 collisions).
- MAAP: Multi-Agent Active Perception for Collaborative Manipulation (2026) https://arxiv.org/abs/2609.21929: Wrist cameras on working arms used as active viewpoints that complement a fixed camera.
- Active perception for robotic harvesting: tomatoes hidden within clusters (Cañadas-Aránega et al.) (2026) https://arxiv.org/abs/2609.18738: Eye-in-hand NBV that recovers hidden cluster tomatoes.

## Don't Pick the Twin: Kinematics-Linked Identity Handoff from a Global Camera to a Wrist Camera
- Verdict: partially_novel; scores: {'novelty': 6, 'yin_fit': 8, 'feasibility': 8, 'impact': 6, 'publishability': 6, 'scenario_breadth': 7}
- Strongest point: It delivers concrete, falsifiable deliverables quickly at very low cost (about $1.5k; benchmark plus HS@1/RAL/WTR metrics by month 3; RA-L/ICRA by September 2027), on a gap every dossier independently flagged: no synchronized global+wrist fruit dataset with cross-view IDs, and no handoff or re-acquisition metrics. Its pilot honestly plots central-detection versus FK projection against calibration noise and fruit spacing, which is exactly the experiment that decides whether the method matters.
- Change to be novel: Make the benchmark and the hard regime the contribution, and make the learned matcher earn its place. Add a Robofruit-style back-projection baseline and a HarvestPoint-ACT-style conservative rule.

Design HandoffBench so the hard cases are real and frequent: twins within one fruit diameter, G tracks occluded or at range (25 mm depth error at 1.5 m), wrist RGB without depth, measured SO-101 backlash, leaf re-occlusion mid-approach. Report the regime map honestly.

Add wrist-born tracks (fruit G never saw) and LP gap-bridging (from idea 1), so the method does more than project-and-match. Replace the withdrawn HECK citation.

**Major flaws**
- The central risk is that a well-calibrated geometry-only matcher saturates HS@1. Robofruit's back-projection works in a JFR system, HarvestPoint-ACT's rule already avoids wrong switches, and MOT-DETR is pose-noise resilient. If so, HandoffNet's delta is small and the paper collapses to 'a dataset plus metrics'. The idea acknowledges this but has no fallback method contribution.
- Difficulty is partly manufactured. Using SO-101 FK error, software-timed USB sync and injected 0-150 ms latency as the regime where geometry fails invites the reviewer response 'use a better arm or calibrate (SyncHeC is ~2.7 ms)'.
- It misses Robofruit (2301.03947), the closest published cross-camera target association, and cites HECK (2611.41721), which is withdrawn.
- The benchmark is small and artificial (about 240 approach sequences on mock-ups with grocery produce). That is good for a workshop or RA-L, thin for NeurIPS D&B or CVPR, and the 'wrong twin' incidence in real crops is still unmeasured.
- Arm-render gating and Mahalanobis plus Sinkhorn are standard components. The method novelty is incremental on its own.

**Closest existing works**
- Autonomous Strawberry Picking Robotic System (Robofruit) (2023) https://arxiv.org/abs/2301.03947: Back-projection of the top-camera target into the other cameras, taking the lowest-error detection, with the association maintained during arm motion. This is exactly baseline B3 (FK/calibration projection plus nearest match), already in a JFR system, and it must be cited and run.
- HarvestPoint-ACT (2026) https://arxiv.org/abs/2608.18446: Identifies look-alike neighbours as the cause of target switches and uses a conservative mask-overlap plus 3D-distance rule with a stale estimate. It is a strong simple baseline for HS and WTR.
- Detect2Grasp (Koe et al.) (2025) https://arxiv.org/abs/2501.19395: Servos on the centre-most wrist detection; records approaching a nearby fruit under noisy depth; future work calls for scanning from base and tip cameras simultaneously.
- Seol et al. ordering with global + end-effector cameras (2026) https://arxiv.org/abs/2611.07293: Global coordinates are retained throughout execution, with no re-association.
- How to rewrite the stars: constellations of fruits (Matos et al.) (2026) https://arxiv.org/abs/2602.04722: Sparse 3D-centroid constellation descriptors for matching fruit across videos, offline. HandoffNet's constellation token comes from here.
- Horticultural Temporal Fruit Monitoring via 3D Instance Segmentation and Re-Identification (Fusaro et al.) (2026) https://arxiv.org/abs/2411.07799: Learned 3D fruit re-identification descriptors across time.
- A comparison between single-stage and two-stage 3D tracking algorithms for greenhouse robotics (2024) https://arxiv.org/abs/2404.12963: 3D-SORT versus MOT-DETR for associating fruit across robot-arm viewpoints with one arm camera.
- MOT-DETR (2024) https://arxiv.org/abs/2311.15674: Arm-camera 3D MOT robust to moderate pose noise. This predicts that the geometry-only baseline will already be strong.
- CCMP (CVPR 2026) / VGGT-Segmentor (2026) https://arxiv.org/abs/2602.18996: Ego-exo single-query correspondence without kinematics (VGGT-Segmentor 67.7/68.0 IoU, https://arxiv.org/abs/2604.13596). Zero-shot baselines.
- MVTracker (ICCV 2025) (2025) https://arxiv.org/abs/2508.21060: Multi-view 3D point tracking with known static poses.

## Two Eyes, One Label: Kinematically-Linked Global and Wrist Co-Teaching for Label-Efficient Harvest Perception
- Verdict: partially_novel; scores: {'novelty': 4, 'yin_fit': 9, 'feasibility': 9, 'impact': 5, 'publishability': 5, 'scenario_breadth': 7}
- Strongest point: It has the best fit with Yin's dominant line (SemiDAViL, Quest-for-Clone TTA, pseudo-label contrastive segmentation, active-learning cell counting): 'VLM guidance replaced by kinematic geometry'. It is the most feasible: scripted sweeps, mostly offline ML on lab GPUs, about $1.5k of hardware, no closed-loop dependency.
- Change to be novel: Stop claiming 'no prior work uses two simultaneous cameras as mutual teachers'. MCSSL, Zeng et al. 2017, the kinematics-label papers and 2604.05354 cover the concept.

The defensible slice is W2G: a moving close-range wrist camera continually teaching a fixed monitoring camera amodal presence, small or hidden fruit, and ripeness it cannot resolve, with propagated kinematic uncertainty and an active-label queue. Benchmark it against SAM 3 zero-shot and a SAM 3 plus geometry adaptation baseline. Position it as the label-efficiency chapter of the handoff thesis, not a standalone CVPR paper.

**Major flaws**
- The concept is largely precedented: cross-camera geometric pseudo-labels (MCSSL), robot self-annotation via multi-view and kinematics (Zeng 2017, Mitash 2017, 1902.04810, 1904.00952, 2201.07665) and cooperative-view pseudo-labels (CVPR 2026). Its novelty claim as written is false.
- G2W targets the easy problem. A close-up wrist view of 1-3 large fruit is where detectors already work, so wrist AP gains from global labels will be small. The valuable direction (W2G) depends on the wrist actually visiting hidden fruit.
- SAM 3 concept prompts and open-vocabulary detectors may already reach near-ceiling on strawberries and tomatoes in a lab. Lab 'domains' (artificial plants, grocery produce, one strong lamp) give little domain shift, so the label-budget curves may be flat.
- Stale motivation: the '101 exposure failures' come from MSU 2025. MSU 2026 explicitly reports eliminating camera-exposure failures.
- The downstream link is weak. Better detectors with a simple Hungarian tracker do not demonstrate a multi-camera handoff contribution. CVPR main reviewers will see a pseudo-labelling engineering paper; WACV or RA-L is the realistic ceiling.

**Closest existing works**
- Custom Object Detection via Multi-Camera Self-Supervised Learning (MCSSL) (2021) https://arxiv.org/abs/2102.03442: Associates boxes across overlapping static cameras via epipolar geometry plus tracking and reID, generates cross-camera pseudo-labels, and adds a reID-like consistency loss to fine-tune detectors. This is the 'cross-view geometric pseudo-labels train detectors' core, minus the moving kinematic camera and the scale gap.
- Multi-view Self-supervised Deep Learning for 6D Pose Estimation in the Amazon Picking Challenge (Zeng et al., ICRA 2017) (2016) https://arxiv.org/abs/1609.09475: A robot collects multi-view RGB-D and self-generates a large labelled segmentation dataset without manual labelling. This is the classic 'robot as its own annotator'.
- Self-Supervised Surgical Tool Segmentation using Kinematic Information (ICRA 2019) (2019) https://arxiv.org/abs/1902.04810: Uses robot kinematics to generate training labels while optimising around unknown hand-eye calibration and an imprecise kinematic model. This is the kinematics-plus-uncertain-calibration label source.
- Robot-Supervised Learning for Object Segmentation (2019) https://arxiv.org/abs/1904.00952: Kinematics-based foreground segmentation lets the robot annotate its own training data.
- Semi-automatic 3D Object Keypoint Annotation and Detection for the Masses (2022) https://arxiv.org/abs/2201.07665: A wrist-mounted camera on an arm with known poses: label once in 3D, project to all frames, train detectors.
- A Self-supervised Learning System for Object Detection using Physics Simulation and Multi-view Pose Estimation (Mitash et al., IROS 2017) (2017) https://arxiv.org/abs/1703.03347: Self-training on real images labelled by robust multi-view pose estimation (needs CAD models).
- Enhancing annotations for 5D apple pose estimation through 3DGS (van de Ven et al.) (2025) https://arxiv.org/abs/2512.20148: 3DGS reconstruction plus annotation projection: 105 manual labels became 28,191.
- Self-Supervised Uncalibrated Multi-View Video Anonymization in the Operating Room (2026) https://arxiv.org/abs/2602.02850: Retrieves single-view false negatives using multi-view and temporal consistency for self-supervised detector adaptation.
- Unsupervised Multi-agent and Single-agent Perception from Cooperative Views (CVPR 2026) (2026) https://arxiv.org/abs/2604.05354: Cooperative views give unsupervised pseudo-label guidance for single-view 3D detection. The 'other view teaches this view' concept appears at CVPR 2026.
- DropClick (ICRA 2026) (2026) https://arxiv.org/abs/2609.03680: One-click agricultural pseudo-labels from 5 training images. A strong label-efficient seed baseline.

## Best grafts
- From KAGA (idea 1): replace frame-level Sinkhorn with sliding-window min-cost-flow (LP) tracklet association. Add explicit birth hypotheses for wrist-born fruit (about 60% of clusters are invisible globally, per CLASP), death hypotheses for picked or dropped fruit, and gap-bridging across robot-occlusion intervals. This gives the handoff method a non-trivial contribution beyond project-and-match and makes the Bise-Yin-Kanade lineage literal. Keep online hand-eye and latency refinement only as a stretch experiment under injected drift, citing VIO online temporal calibration (arXiv 1808.00692) as the precedent.
- From Never Blind (idea 3): run the wrist blur and depth envelope study in month 1 (end-effector speed x range x exposure x rolling vs global shutter). This answers MSU's untested 'eye-in-hand blur and depth degradation' assertion with data. Also use proprioception-conditioned gating (FK-rendered arm mask plus image-plane flow) to keep global tracks alive while the arm passes through the view. Present it as an engineering component with Know Thyself and the Isaac ROS segmenter as precedent, not as a claimed contribution.
- From Two Eyes (idea 6): add a label-efficiency chapter built on wrist-to-global pseudo-labels (amodal presence, small or hidden fruit, ripeness for the fixed camera) and an active-label queue for cycle-inconsistent instances. This is the SemiDAViL / Quest-for-Clone / active-learning-cell-counting hook Yin will expect, and it also cuts HandoffBench labelling cost. Benchmark against SAM 3 zero-shot.
- From Glance, Peek, Pick (idea 4): add ledger write-back after every pick (neighbour displacement, newly revealed IDs), plus wrong-target rate, ledger staleness and harvest completeness as headline metrics alongside HS@1, RAL and WTR. Compare against HarvestPoint-ACT's rerank-after-each-attempt rule.
- From SplitSway (idea 2): use FK-exact wrist ego-motion removal and an observation-referenced target state (anchor each track to its last valid observation, as in arXiv 2610.14191) inside the re-acquisition predictor. This is cheap and directly improves the Re-acquisition Latency metric.
- Mandatory baseline fixes for the winner: add a Robofruit-style baseline (arXiv 2301.03947: calibrated back-projection, lowest image-plane error, association held during arm motion) and a HarvestPoint-ACT-style conservative mask-overlap plus 3D-distance rule. Drop the withdrawn HECK citation (arXiv 2611.41721) and use AnchorHEC, SyncHeC and MEMS-HEC as calibration baselines instead.
- Go/no-go gate in the 2-week pilot: measure wrong-twin and ID-switch frequency of the geometry-only baselines as a function of neighbour spacing, global-track depth uncertainty (range- and occlusion-dependent: about 25 mm at 1.5 m; MSU occluded p95 27.6 mm) and arm speed. Pitch the learned matcher only for the regimes where these baselines measurably fail. Otherwise lead with the benchmark and regime map.
- Embedding: pretrain HandoffNet's appearance and constellation encoder with SplitDiffGrasp's MultiViewEncoder cross-view contrastive objective on real, FK-aligned global/wrist pairs, with AMiF-style hard negatives (neighbouring look-alike fruit). This ties the method to two of Yin's recent papers.
