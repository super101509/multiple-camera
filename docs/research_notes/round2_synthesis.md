## title
Don't Pick the Twin: Kinematically-Linked Global Data Association of Look-Alike Fruit between a Fixed Camera and a Wrist Camera

## one_liner
A fixed RGB-D camera keeps a plant-level identity ledger of every fruit. The arm's joint encoders, hand-eye transform and their measured uncertainty link that ledger to a moving wrist camera. A sliding-window min-cost-flow association (in the Bise-Yin-Kanade lineage) does five things: hands the chosen fruit's identity to the wrist view, re-acquires it after leaf or arm occlusion, creates tracks for fruit only the wrist can see, retires picked fruit, and writes the post-pick scene back to the ledger. The project also ships HandoffBench-Fruit, handoff metrics (HS@1, RAL, WTR, ledger staleness, harvest completeness), and an honest regime map of where geometry-only back-projection breaks.

## problem_statement
Harvesting robots are converging on a fixed or base 'global' camera plus a close-range wrist or finger camera, because each camera fails where the other succeeds.
- Detect2Grasp (https://arxiv.org/abs/2501.19395): reaching with the base camera alone gave 0% success (n=15, 6.8 cm error). Adding a small RGB camera between the fingers gave 87.5% in the lab (n=40) and 85.0% in the field (n=20, 10.98 s). A distal D405 gave 60%.
- Beldek 2025 (https://arxiv.org/abs/2502.12406): fusing a fixed and a wrist camera cut picking-point error from 24.02 to 4.40 mm and raised success from 77.7% to 88.8%, with motion-capture ground truth.
- RGB-D fruit-centre error grows from 3.13 mm at 30 cm to 24.72 mm at 150 cm (Liu 2025, as reported in CLASP, https://arxiv.org/abs/2609.18051). In the other direction, CLASP's global camera saw only 29/72 = 40.3% of blueberry clusters.
- MSU's 2026 apple robot (https://arxiv.org/abs/2606.14089) uses one fixed ToF camera (80.0% over 1,738 cycles, 7.53 s). It documents arm-induced occlusion, blur and RGB-D desynchronization. Its own discussion says an end-effector camera 'would enable visual servoing during the final approach', and it lists close-range visual servoing as future work.

What is missing is not a second camera but identity. In dense look-alike fruit, the system must keep the identity of the fruit chosen in the global view until contact.
- Current practice re-detects and servos on the most central wrist detection (Detect2Grasp, which notes that under noisy depth the arm 'would approach a nearby fruit rather than the intended target').
- Or it keeps stale global coordinates (Seol 2026, https://arxiv.org/abs/2611.07293; HarvestPoint-ACT, https://arxiv.org/abs/2608.18446, which names salient neighbours and target loss as causes of drift or stalling).
- Or it back-projects one target once between rigidly co-mounted cameras (Robofruit, https://arxiv.org/abs/2301.03947). Robofruit's authors write that 'by changing the viewpoint of the RGB-D camera, the targeted berry might change without a change in reality'.

No evaluated method, dataset or metric was found for many-instance identity handoff between a STATIC camera and a kinematically posed MOVING wrist camera. That includes fruit only the wrist sees, fruit removed by picking, and gaps while the arm blocks the fixed view. Calibrated geometry may already be good enough in easy regimes (MOT-DETR is resilient to moderate pose noise, https://arxiv.org/abs/2311.15674). So the project first MEASURES where geometry-only handoff fails, and adds learned components only there.

## research_questions
- RQ1 (regime map). Geometry-only handoff rules are: Robofruit-style calibrated back-projection with lowest image-plane error held during motion; the HarvestPoint-ACT-style conservative mask-overlap plus 3D-distance rule; and FK projection with fixed covariance plus Hungarian matching. For each, how do the wrong-twin rate and the ID-switch rate depend on these factors? Neighbour spacing relative to fruit diameter; fixed-camera depth uncertainty (range and canopy occlusion; about 25 mm at 1.5 m, MSU occluded p95 27.6 mm); arm speed; the MEASURED FK and hand-eye error of a low-cost arm; wrist RGB with or without depth; and leaf re-occlusion during the approach.
- RQ2 (association). In the regimes where RQ1 shows failure, does a kinematically-linked sliding-window min-cost-flow association reduce wrong-twin rate and re-acquisition latency compared with frame-level matching? The association uses uncertainty-propagated costs, birth hypotheses for wrist-born fruit, death hypotheses for picked or dropped fruit, and gap-bridging across arm-occlusion intervals.
- RQ3 (learned affinity). Where geometry is ambiguous, does a cross-view affinity (appearance plus fruit-constellation embedding) add measurable value beyond geometry? It would be pretrained with a SplitDiffGrasp-style cross-view contrastive objective on real FK-aligned global/wrist pairs, with neighbouring look-alike fruit as AMiF-style hard negatives.
- RQ4 (label efficiency, W2G). Can the close-range wrist camera teach the fixed camera amodal presence, small or hidden fruit, and ripeness through cross-view pseudo-labels and an active-label queue for cycle-inconsistent instances? Can it beat SAM 3 zero-shot and a SAM 3 plus geometry-adaptation baseline at equal human-label budget?
- RQ5 (closed loop and sensing envelope). Does better handoff produce fewer wrong-fruit touches and higher harvest completeness on a real arm across consecutive picks, with ledger write-back? And what is the measured wrist blur and depth envelope (end-effector speed x range x exposure x rolling vs global shutter)? The latter answers MSU's unmeasured eye-in-hand blur argument with data.

## hypotheses
- H1 (pre-registered go/no-go gate in the pilot). Prediction: geometry-only baselines reach near-ceiling HS@1 when neighbours are more than about one fruit diameter apart and fixed-camera depth error is small; WTR rises when twins sit within one diameter and fixed-camera depth uncertainty is around 25 mm (long range or canopy occlusion). If the best geometry baseline's WTR stays below a pre-set threshold (for example 2-3%) in every realistic cell, the learned matcher is dropped. The project then leads with the benchmark, the regime map, and LP births and deaths.
- H2. Compared with frame-level Hungarian or Sinkhorn, sliding-window LP association with birth, death and gap-bridging hypotheses reduces ID switches across arm-occlusion gaps and lowers RAL. The gain should be largest on cluster crops, where most fruit is invisible to the fixed camera (CLASP: 40.3% visible).
- H3. Propagated covariance (hand-eye, encoders, latency, global depth) beats fixed isotropic covariance when low-cost-arm FK error or global depth noise dominates. After SyncHeC-class calibration (about 2.7 ms residual latency error), latency compensation contributes little: 2.7 ms at 0.3 m/s is about 0.8 mm. This is a prediction to verify, not a claim.
- H4. At equal human-label budget, W2G pseudo-labels improve fixed-camera recall on partly hidden fruit over SAM 3 zero-shot. If SAM 3 is near-ceiling on lab produce, report it and redirect labelling to the field subset and to hidden-fruit cases.
- H5. On later picks in the same plant, ledger write-back after each pick (remove the picked ID, update displaced neighbours, add newly revealed fruit) lowers wrong-target rate and ledger staleness compared with HarvestPoint-ACT's rerank-after-each-attempt rule.
- H6. The wrist blur and depth envelope shows a speed-by-range region where wrist detections are reliable. Gating the association on a blur score keeps HS within that region without slowing the approach outside it.

## system_overview
 SENSORS (three, timestamped on one host clock):
- G = GLOBAL fixed RGB-D camera (RealSense D435i or Orbbec Gemini 336) on a tripod or mast. It sits 0.6-0.9 m from the plant in the lab and up to about 1.5 m in the field, and sees the whole plant and the arm.
- W = WRIST camera on the end effector: a RealSense D405 close-range RGB-D on the official SO-101 mount, or a small UVC RGB module between the fingers (Detect2Grasp style).
- J = joint encoders plus URDF, the 'third sensor' that links G and W through T_g<-w(t) = T_g<-base * FK(q_{t-delta}) * X. Here X is the hand-eye transform and delta the image-to-joint latency.

OFFLINE BLOCK (M0):
- ChArUco plus easy_handeye2, and targetless AnchorHEC / SyncHeC / MEMS-HEC as alternatives.
- Outputs: T_g<-base, X, delta, the covariances Sigma_X and sigma_delta, a measured FK-error map of the arm, and the wrist blur/depth envelope table.

ONLINE PIPELINE (arrows show data flow):
(1) G frames -> detector plus SAM 2/3 masks -> 3D Gaussian per fruit N(mu_k, Sigma_k(range, occlusion)) -> ARM-AWARE GATING. The URDF is rendered at q_t into G; tracks under the arm mask switch to 'occluded-by-arm' instead of being deleted, and image-plane flow is checked.
    -> FRUIT LEDGER L (M1). Per ID: 3D state, ripeness, state in {visible, arm-occluded, leaf-occluded, unseen-by-G (wrist-born), picked}, history.
(2) L + J + calibration -> KINEMATIC PROJECTION PRIOR (M2). Each ledger entry is projected into the current W frame with Sigma_proj = J_mu Sigma_k J_mu^T + J_q Sigma_q J_q^T + J_X Sigma_X J_X^T + sigma_delta^2 (J_t v_ee)(J_t v_ee)^T. Output per entry: a 2D ellipse, predicted depth, and in-frustum and visibility probabilities.
(3) W frames -> detector plus SAM 2 video memory -> FK ego-motion removal and an observation-referenced state, i.e. each track anchored to its last valid observation (M3). This gives wrist detections with D405 depth or FK triangulation, plus a blur score from the M0 envelope.
(4) Prior (2) + wrist detections (3) -> AFFINITY (M4). Mahalanobis and depth residuals are always used. The learned appearance plus constellation embedding is used only in regimes flagged by the RQ1 map.
(5) Affinities over a sliding window of about 1-2 s -> MIN-COST-FLOW LP (M5). Nodes are tracklets from G and from W. Edges:
    - cross-view links;
    - temporal links;
    - gap-bridging links across arm-occlusion or leaf-occlusion intervals;
    - source edges (births: wrist-born fruit) and sink edges (deaths: picked, dropped, or permanently out of view).
    Output: globally consistent IDs across both cameras.
(6) IDs -> TARGET FILTER (M6). An information filter fuses G and W (W dominates below about 30 cm; G keeps the target alive when W loses it). A re-acquisition predictor drives position-based servoing through SO-101 IK, which stops 1 cm from the fruit or grasps.
(7) PICK EVENT -> LEDGER WRITE-BACK (M6). The picked ID is removed, displaced neighbours are re-associated, newly revealed fruit are added, and the next target is selected from L.

SIDE CHANNELS:
(8) LABEL ENGINE (M7). The W2G pseudo-label generator passes confident wrist observations back through FK into G frames as amodal masks, hidden-fruit presence and ripeness. Cross-view cycle-inconsistent instances go to an ACTIVE-LABEL QUEUE for a human, and the G detector is retrained.
(9) STRETCH (M8). Online refinement of X and delta from task observations under injected drift.
(10) HOOK. The fused G+W point cloud of the handed-off target is passed to SplitDiffGrasp for grasp synthesis.

EVALUATION TAP:
- Every stage logs to the HandoffBench format (LeRobotDataset plus TrackEval), scored by HS@1/HS@k, RAL, WTR, ledger staleness, harvest completeness, CVIDF1/HOTA/AssA, and contact error. 

## modules
### M0 Rig, synchronization, calibration and wrist blur/depth envelope
WHAT: A reproducible low-cost rig (SO-101 or Lite 6, a fixed D435i/Gemini 336, a wrist D405 or finger UVC) with host-clock timestamps, extrinsics, hand-eye X and latency delta with uncertainties, a measured FK-error map, and a month-1 blur and depth envelope study.
HOW: Calibrate G-to-base with ChArUco (OpenCV/Kalibr) and X with easy_handeye2 (Tsai-Lenz/Park). Use AnchorHEC (https://arxiv.org/abs/2611.02884), SyncHeC (https://arxiv.org/abs/2611.02999) and MEMS-HEC (https://arxiv.org/abs/2612.06050) as calibration baselines, and bootstrap the residuals to get Sigma_X and sigma_delta. Measure FK error against fixed-camera ChArUco on the gripper. For the envelope, sweep end-effector speed x range (5-40 cm) x exposure x shutter and record detection recall, mask IoU and depth error. Note that LeRobot camera reads are software-timed and asynchronous, so separate USB3 controllers are needed, and hardware trigger where the D4xx supports it.
YIN: It gives the dataset the rigor of his Sci Data 2018 cell-tracking benchmark tradition. The envelope study turns the field's 'eye-in-hand blurs' assertion (MSU) into measured data, a style Yin can defend in review.

### M1 Fixed-camera fruit ledger with arm-aware gating
WHAT: A persistent plant-level map of fruit identities with explicit states (visible, arm-occluded, leaf-occluded, wrist-born/unseen-by-G, picked), so the fixed camera keeps tracks alive while the arm passes through its view.
HOW: A YOLO-seg detector (Laboro Tomato / GHAI strawberry / Helios renders, plus rig frames) feeds SAM 2/3 masks, then 3D Gaussians whose depth-noise model is fitted on the rig as a function of range and occlusion. The URDF is rendered at q_t into G (pyrender/nvdiffrast) plus an image-plane flow check. This is an engineering component with precedent in Know Thyself (https://arxiv.org/abs/2107.09047) and the Isaac ROS robot segmenter (https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_cumotion/isaac_ros_cumotion_robot_segmenter/index.html), and is not claimed as novel.
YIN: The state machine of a cell-tracking system (enter, leave, occluded, divide or disappear) applied to fruit. The ledger is the 'lineage table' of the plant.

### M2 Kinematic projection prior with propagated uncertainty
WHAT: For every ledger entry: a predicted 2D ellipse, depth and visibility probability in the current wrist frame, with first-order uncertainty from global depth, encoders, hand-eye and latency.
HOW: T_g<-w(t) = T_g<-base * FK(q_{t-delta}) * X, with Sigma_proj = J_mu Sigma_k J_mu^T + J_q Sigma_q J_q^T + J_X Sigma_X J_X^T + sigma_delta^2 (J_t v_ee)(J_t v_ee)^T. Validate calibration of the covariance with the NIS/NEES test on HandoffBench.
YIN: The known-but-noisy-extrinsics counterpart to Exo2EgoPolicy (ECCV 2026, 'Pose-Aligned Cross-View Policy Learning'), which aligns exo and ego views under unknown extrinsics for one hand-object pair.

### M3 Ego-motion-compensated wrist tracking
WHAT: Wrist-view tracklets that stay stable during fast approach, with an observation-referenced target state for re-acquisition.
HOW: Use SAM 2 video memory plus the detector. Remove FK-exact wrist ego-motion before temporal linking. Anchor each track to its last valid observation (the observation-referenced state from https://arxiv.org/abs/2610.14191). Use D405 depth, or triangulate over consecutive wrist frames from FK poses when only RGB is available. Down-weight frames using the blur score calibrated in the M0 envelope.
YIN: Yin and Collins's tracking and re-detection under large camera motion (CVPR 2007/2008), now with the camera motion known from kinematics instead of estimated.

### M4 Cross-view affinity (geometry first; learned part conditional on the RQ1 gate)
WHAT: Pairwise affinities between projected ledger entries and wrist detections. Geometric terms (Mahalanobis and depth residuals) are always on. A learned appearance plus constellation embedding is added only where the regime map shows geometry failing.
HOW: Appearance comes from a DINOv2 mask-pooled embedding. The constellation embedding encodes relative 3D offsets to the k nearest fruit in the base frame, after Matos et al. (https://arxiv.org/abs/2602.04722), and is used online across a 5-10x scale gap. Pretrain with the SplitDiffGrasp MultiViewEncoder-style cross-view contrastive objective on real FK-aligned G/W pairs plus Helios pairs. Use AMiF-style hard negatives (neighbouring look-alike fruit). Frame-level Sinkhorn with dustbins is kept only as an ablation baseline and is not claimed.
YIN: SplitDiffGrasp (ECCV 2026) cross-view contrastive pretraining; AMiF (CVPR 2025) contrastive plus OT alignment with hard negatives; CCDNet (camouflaged targets among distractors), with look-alike twins as the distractors.

### M5 Sliding-window min-cost-flow global association across two views
WHAT: The core method: globally consistent fruit identities across G and W over a short window, with births (wrist-born fruit), deaths (picked, dropped or out of view) and gap-bridging across arm or leaf occlusion.
HOW: Build a flow graph over G and W tracklets in a 1-2 s sliding window. Costs come from M2/M4, and birth and death costs depend on visibility probability, pick events and the frustum. Solve the LP or min-cost flow per window (with warm start) and commit the decisions that lie outside the window overlap. Compare against frame-level Hungarian/Sinkhorn and against offline whole-sequence LP (oracle window).
YIN: A direct extension of Bise, Yin and Kanade, 'Reliable Cell Tracking by Global Data Association' (ISBI 2011, https://www.ri.cmu.edu/pub_files/2011/0/ISBI2011_BISE_Final.pdf): tracklet linking by global LP with enter, leave and gap hypotheses, now across a fixed and a kinematically posed moving camera.

### M6 Target filter, re-acquisition and ledger write-back
WHAT: A fused target estimate that drives the servo. The global camera keeps the target alive while the wrist loses it. After each pick the ledger is updated (picked ID retired, displaced neighbours re-associated, newly revealed fruit added).
HOW: Information-filter fusion that is W-dominant below about 30 cm and G-dominant elsewhere. The re-acquisition predictor uses M3's observation-referenced state. Position-based servoing runs through SO-101/Lite 6 IK. After a pick, a short G re-scan plus LP re-association updates the ledger. Baseline: HarvestPoint-ACT's rerank-after-each-attempt rule.
YIN: Tracking through occlusion plus lineage bookkeeping. Wrong-target rate, ledger staleness and harvest completeness make his 'track the right instance over time' expertise measurable at task level.

### M7 W2G label engine with active-label queue
WHAT: The wrist camera teaches the fixed camera: confident close-range observations are projected through FK into fixed-camera frames as amodal masks, hidden-fruit presence and ripeness labels. Cycle-inconsistent instances go to a human.
HOW: Generate pseudo-labels with propagated kinematic uncertainty as soft weights. Train a G detector or amodal segmenter with semi-supervised consistency. Run an active queue ranked by cross-view disagreement. Benchmark against SAM 3 zero-shot, SAM 3 plus geometry adaptation, a DropClick seed (https://arxiv.org/abs/2609.03680) and MCSSL-style static-camera pseudo-labels (https://arxiv.org/abs/2102.03442). Also cut HandoffBench labelling cost by labelling 3D once and projecting it.
YIN: SemiDAViL (CVPR 2025), Quest for Clone (MICCAI 2024), Forget More (ECCV 2024) and active-learning cell counting (MICCAI 2021): Yin's dominant label-efficiency line, with kinematic geometry in place of VLM or semi-supervised guidance.

### M8 (stretch) Online hand-eye and latency refinement
WHAT: Continuous re-estimation of X and delta from task observations, used only as a robustness experiment under injected drift (a bumped camera, a loosened wrist mount).
HOW: EM between M5 associations and calibration parameters, following VIO online temporal and extrinsic calibration (Qin and Shen, https://arxiv.org/abs/1808.00692). Report observability limits honestly: with only a few central fruit, rotation is weakly observable.
YIN: Optional. It reflects the real-deployment concerns of his NRI smart-factory HRC work (camera-robot systems that drift over long shifts).

### Hook: hand-off to SplitDiffGrasp
WHAT: The fused G+W point cloud plus RGB context of the correctly handed-off target is passed to SplitDiffGrasp for grasp synthesis on the CORRECT fruit.
HOW: Export the target-centred point cloud in the format SplitDiffGrasp expects at inference (one observed point cloud plus RGB context). Grasp quality is evaluated only in the closed-loop demo, not as a contribution.
YIN: Direct continuation of 'Fixed Reality, Diffused Possibility' (ECCV 2026; github.com/hritam-98/SplitDiffGrasp). It keeps that code base alive in the lab after Basak's graduation.

## contributions
- C1 HandoffBench-Fruit: synchronized fixed RGB-D plus wrist RGB-D/RGB streams with joint states, calibration, measured latency, surveyed 3D fruit positions, cross-view consistent fruit IDs, and labelled handoff, occlusion, birth and pick events. Lab v1 target: about 240 approach sequences across strawberry and cherry-tomato mock-ups x spacing x leaf occlusion x lighting; plus a small field subset; plus about 2k Helios/AgML synthetic paired sequences. Released in LeRobotDataset and TrackEval formats. Our search found no public dataset of this kind (medium confidence). PATHoBot's hardware carries both a fixed D435i array and an arm-tip L515, but no released cross-view-ID labels were found.
- C2 Metrics, as an open TrackEval extension: Handoff Success (HS@1, HS@k), Re-acquisition Latency (RAL median, P90, failure rate), Wrong-Twin Rate (WTR), ledger staleness, and harvest completeness, alongside CVIDF1/CVMA, IDF1 and HOTA/AssA. Current harvest papers report success rates only; handoff and re-acquisition metrics are not standardized anywhere we found.
- C3 The regime map: the first measured characterization of when geometry-only static-to-wrist association suffices and when it fails. It uses honest baselines (Robofruit-style back-projection, a HarvestPoint-ACT-style conservative rule, a MOT-DETR-style 3D MOT) and is plotted against neighbour spacing, global depth uncertainty, arm speed, measured FK and hand-eye error, wrist depth availability and leaf re-occlusion.
- C4 Kinematically-linked sliding-window min-cost-flow association across a fixed and a moving camera. It combines uncertainty-propagated costs, wrist-born births, pick-event deaths, gap-bridging across arm occlusion, and ledger write-back, with a learned cross-view affinity added only where C3 shows geometry fails.
- C5 The W2G label-efficiency engine (the wrist camera teaches the fixed camera hidden-fruit presence, amodal masks and ripeness, through an active-label queue). It is benchmarked against SAM 3 zero-shot and positioned against MCSSL and robot self-labelling precedents.
- C6 A measured wrist blur and depth envelope, plus a closed-loop 'reach and pick the right fruit' evaluation on a rig costing under about $1.5k, including consecutive-pick completeness.
- Explicitly NOT claimed as contributions: FK-rendered arm masking, Mahalanobis gating, Sinkhorn/optimal transport, hand-eye or latency calibration, the constellation descriptor itself, and the general idea of cross-view or kinematic pseudo-labels.

## novelty_vs_prior
- Robofruit, autonomous strawberry picking (https://arxiv.org/abs/2301.03947) -> All of its cameras (a top D435i plus three bottom RGB cameras 25 mm apart) are on the picking head, so their relative extrinsics are constant. It back-projects ONE target and picks the detection with the lowest image-plane error at the home pose, then holds that association during motion. We address a STATIC camera plus a kinematically posed MOVING camera, many look-alike instances, births, deaths, re-acquisition and multi-pick ledgers. Robofruit-style back-projection is a mandatory baseline.
- HarvestPoint-ACT (https://arxiv.org/abs/2608.18446) -> Wrist-only D405 policy. It handles look-alike neighbours with a conservative mask-overlap plus 3D-distance rule and a stale base-frame estimate, and reranks after each attempt. It has no fixed camera to keep the target alive and no cross-view identity. Its rule and its rerank are both baselines.
- Detect2Grasp (https://arxiv.org/abs/2501.19395) -> A base D435i on a pan-tilt plus a finger RGB camera. It servos on the most central wrist detection, notes approaching a nearby fruit under noisy depth, and suggests scanning from base and tip cameras simultaneously as future work. It has no identity handoff or handoff metric. We implement that future-work direction with identity guarantees.
- Seol et al. 2026 (https://arxiv.org/abs/2611.07293) -> Global plus end-effector cameras for ordering. Global coordinates are retained during execution with no re-association. That is our 'stale-global' baseline.
- Zhang et al. IROS 2022 (https://arxiv.org/abs/2203.00582) -> Two FIXED cameras fused by an extrinsic transform plus IoU (F1 90.5 to 93.92%). There is no moving camera, no time-varying pose and no tracking through the approach.
- Cuevas-Velasquez et al. IROS 2018 (https://arxiv.org/abs/1803.02285) -> Eye-to-hand plus eye-in-hand servoing with a rule-based distance 'Master' switch for ONE target. We do many-instance identity association with uncertainty and births and deaths, and their rule is a baseline.
- Zarei et al. 2025 (https://arxiv.org/abs/2510.05536) -> Adaptive dual-view EKFs fuse eye-in-hand and eye-to-hand cameras for one moving target. There is no identity reasoning among look-alikes and no birth/death or occlusion-gap association. A fixed-covariance dual-view EKF is a baseline.
- MOT-DETR (https://arxiv.org/abs/2311.15674), 3D-SORT vs MOT-DETR (https://arxiv.org/abs/2404.12963), MinkSORT (https://arxiv.org/abs/2307.05219) -> 3D fruit MOT across viewpoints of a SINGLE arm camera, resilient to moderate pose noise. They predict that geometry-only association may be strong, which is why RQ1 measures that first. They are our wrist-only baseline family.
- Matos et al., fruit constellations (https://arxiv.org/abs/2602.04722) -> Offline constellation matching across videos and dates. We use constellations online, inside a kinematic prior, across two simultaneous cameras with a 5-10x scale gap, and only where geometry is ambiguous.
- Fusaro et al. (https://arxiv.org/abs/2411.07799) -> Learned 3D fruit re-identification across time in point clouds, with no kinematic link between simultaneous far and near cameras.
- Ego-exo correspondence: CCMP (https://arxiv.org/abs/2602.18996), VGGT-Segmentor (https://arxiv.org/abs/2604.13596), O-MaMa (https://arxiv.org/abs/2506.06026) -> Single-query cross-view mask matching without robot kinematics. They are used as zero-shot appearance baselines.
- DIVOTrack (https://arxiv.org/abs/2302.07676) and CalibFree (https://arxiv.org/abs/2605.09245) -> Cross-view MOT of pedestrians with moving or uncalibrated cameras. No kinematic chain links the cameras, and there are no manipulation events such as picks.
- MVTracker (https://arxiv.org/abs/2508.21060) -> Multi-view 3D point tracking that needs known STATIC camera poses. It tracks points, not instance identities, and is untested with a kinematically posed wrist camera.
- Active Observation for visual servoing, CASE 2026 (https://arxiv.org/abs/2611.30658) -> A second arm carries an observer camera (94% vs 64% with a fixed camera) for one target. We use a cheap static camera plus identity reasoning over many targets.
- Newbury et al., Visibility Maximization Controller (https://arxiv.org/abs/2202.12557) -> Reshapes arm motion to avoid self-occlusion of an eye-to-hand camera. We keep the trajectory task-optimal and let the wrist cover what the arm hides. A VMC-style global-only controller is a closed-loop stretch baseline.
- Pauwels et al., IROS 2014 (https://researchr.org/publication/PauwelsIVV14) -> Seen at snippet level only. It reports kinematics-constrained tracking of many objects with an imprecisely calibrated moving RGB-D camera, so it is cited as precedent for kinematic constraints under calibration error. Our differences: a static+wrist pair, look-alike identity, births/deaths/picks, and handoff metrics. The full text must be read before any claim about it is finalized.
- AnchorHEC (https://arxiv.org/abs/2611.02884), SyncHeC (https://arxiv.org/abs/2611.02999), MEMS-HEC (https://arxiv.org/abs/2612.06050) -> Once-per-session calibration of wrist and fixed cameras (SyncHeC latency error about 2.7 ms against an 87 ms reference). We USE them as calibration and baselines; we do not claim calibration. The withdrawn HECK preprint is not cited.
- Know Thyself (https://arxiv.org/abs/2107.09047) and the Isaac ROS robot segmenter -> Precedent for rendering the robot from joint states to handle self-occlusion. Our arm-aware gating reuses this idea and is not claimed.
- Label precedents: MCSSL (https://arxiv.org/abs/2102.03442), Zeng et al. 2017 (https://arxiv.org/abs/1609.09475), kinematic surgical-tool labels (https://arxiv.org/abs/1902.04810), robot-supervised segmentation (https://arxiv.org/abs/1904.00952), 3D keypoint annotation (https://arxiv.org/abs/2201.07665), Mitash et al. (https://arxiv.org/abs/1703.03347), cooperative-view pseudo-labels (https://arxiv.org/abs/2604.05354), van de Ven 3DGS label propagation (https://arxiv.org/abs/2512.20148, 105 labels to 28,191) -> The 'other view teaches this view' concept is established. Our slice is W2G specifically: a moving close-range wrist camera continually teaching a FIXED monitoring camera hidden-fruit presence, amodal extent and ripeness, with propagated kinematic uncertainty and an active queue. It is benchmarked against SAM 3 zero-shot.
- Mechanical Search (https://arxiv.org/abs/1903.01588) -> Cited if pick-as-de-occlusion (picking reveals hidden fruit) is discussed. We only track what picks reveal; we do not plan de-occluding actions.

## evaluation
### datasets
- HandoffBench-Fruit v0 (pilot, about 20-80 sequences) and v1 (about 240 lab approach sequences). Design: 3 mock-ups (artificial tabletop strawberry; grocery cherry-tomato trusses clipped to artificial plants; real potted strawberry plants) x 4 spacing/density levels (including twins within one fruit diameter) x 2 leaf-occlusion levels x 2 lighting conditions x several target choices. Surveyed 3D ground truth uses ChArUco plus multi-static views, projected through FK, refined with SAM 2, with 10% of frames checked by humans.
- HandoffBench-Fruit field subset: a short capture at Long Island strawberry farms in the late-May to early-July window, if a grower agrees. It measures the real incidence of twins and occlusion (unknown today).
- Synthetic: Helios with AgML's HeliosDataGenerator. Paired renders from one fixed camera plus wrist poses along approach trajectories, about 2k sequences with perfect cross-view IDs. Check ID consistency across cameras in week 1.
- Simulation and transfer: OrchardBench (https://arxiv.org/abs/2607.06337) with an added fixed camera for an apple transfer test; Gazebo ur_with_cam_gazebo for closed-loop simulation.
- Calibration-noise realism: DROID (https://arxiv.org/abs/2403.12945; 2 exterior ZED 2 plus a wrist ZED Mini, post-hoc calibrations) and RH20T, used to measure real FK-to-pixel residuals.
- Detector and amodal pretraining: Laboro Tomato, GHAI strawberry, MinneApple (https://arxiv.org/abs/1909.06441).
- Wrist-only tracking baselines and pretraining: WUR tomato MOT / MOT-DETR (https://arxiv.org/abs/2311.15674) and the AgriSORT table-grape benchmark (https://arxiv.org/abs/2309.13393, recorded by a wrist D435i).
- 3D association sanity checks: Fuji-SfM (Zenodo 3712808).
### baselines
- B1 Central-detection wrist servoing (Detect2Grasp style).
- B2 Stale-global: freeze the global 3D target and project it through FK (Seol 2026; HarvestPoint-ACT stale-estimate behaviour).
- B3 Robofruit-style back-projection: project the global target into the wrist view, take the lowest image-plane error, hold the association during motion.
- B4 HarvestPoint-ACT-style conservative rule (mask overlap plus 3D distance) with rerank after each attempt.
- B5 FK projection with fixed isotropic covariance plus Hungarian, and the same plus frame-level Sinkhorn with dustbins.
- B6 Appearance-only: DINOv2 mask matching (O-MaMa style); CCMP or VGGT-Segmentor zero-shot if their code runs on our frames.
- B7 Wrist-only 3D MOT: MOT-DETR / MinkSORT / AgriSORT, and SAM 2 plus ByteTrack.
- B8 Rule-based distance switch from global to wrist (Cuevas-Velasquez 2018).
- B9 Fixed-covariance dual-view EKF (Zarei 2025 style), single target.
- B10 Harvey-style single wrist camera: move to a scan pose, select, then approach (https://arxiv.org/abs/1810.11920).
- B11 (closed-loop stretch) VMC-style visibility-maximizing global-only controller.
- Oracle upper bound: careful ChArUco calibration, slow trajectories, ground-truth IDs.
- Calibration baselines: easy_handeye2, AnchorHEC, SyncHeC, MEMS-HEC.
- Label-chapter baselines: SAM 3 zero-shot; SAM 3 plus geometry adaptation; DropClick seed; MCSSL-style static-camera pseudo-labels; van de Ven-style 3D label propagation.
### metrics
- Handoff Success HS@1: the first wrist detection of the true target receives the globally selected ID, and no other fruit does. HS@k: correct within k frames.
- Re-acquisition Latency (RAL): for each ground-truth occlusion event, the time from reappearance to the correct ID. Reported as median and P90 in ms, plus the failure rate above 2 s.
- Wrong-Twin Rate (WTR): the final target ID is on a different fruit (offline), or the end effector stops within 1 cm of a non-target fruit (closed loop).
- Ledger staleness: the fraction of ledger entries whose state or position is wrong after each pick. Harvest completeness: the fraction of ripe fruit picked per plant. Wrong-target rate across consecutive picks.
- CVIDF1 and CVMA (DIVOTrack); IDF1 (https://arxiv.org/abs/1609.01775); HOTA/DetA/AssA (https://arxiv.org/abs/2009.07736) via TrackEval, per camera and joint; ID switches at handoff.
- 3D target error at contact (mm) against surveyed ground truth.
- Closed loop: reach-correct-fruit and pick success (%), approach time and cycle time (s).
- Label efficiency: fixed-camera AP and recall on partly hidden fruit vs the number of human labels; active-queue precision.
- Wrist envelope: detection recall, mask IoU and depth error vs speed, range, exposure and shutter.
- Per-frame compute latency on an RTX-class GPU (optionally Jetson).
### ablations
- Remove the kinematic prior (appearance plus constellation only).
- Propagated covariance vs fixed isotropic covariance.
- Frame-level Hungarian/Sinkhorn vs sliding-window LP; window length; offline whole-sequence LP as oracle.
- No birth hypotheses (wrist-born fruit forced into existing IDs); no gap-bridging; no death/pick events.
- No ledger write-back vs HarvestPoint-ACT-style rerank.
- No FK ego-motion removal; no observation-referenced state (effect on RAL).
- No constellation embedding; no appearance embedding; contrastive pretraining on/off; hard negatives (neighbouring twins) on/off; synthetic-only vs synthetic plus real.
- Arm-aware gating in G on/off (does the ledger survive the arm passing through?).
- MEASURED errors first. Then injected hand-eye noise (1-5 deg, 5-20 mm), FK error scaled 0.5-2x, and desynchronization of 0-150 ms (robustness only, after SyncHeC-class calibration).
- Fixed-camera range (0.6 vs 1.5 m) and canopy occlusion as drivers of global depth uncertainty.
- Neighbour spacing and density (number of twins within one diameter); leaf-occlusion level.
- Wrist sensor: D405 RGB-D vs finger UVC RGB with FK triangulation.
- Approach speed vs blur gating, inside and outside the measured envelope.

## phases
### P0 Pilot and go/no-go gate (before and around the first meeting) (Dec 14 2026 - Jan 10 2027) -> None. Internal go/no-go decision on whether to pitch the learned matcher or lead with benchmark plus regime map.
- Helios/AgML strawberry plants with one fixed camera and about 20 synthetic approach trajectories per plant.
- B1, B3 (Robofruit-style), B4 (HarvestPoint-ACT-style) and B5 implemented, with HS@1 and WTR scripts.
- Regime plot: WTR and ID switches vs neighbour spacing, global depth noise (5-30 mm), arm speed and hand-eye noise, with the crossover shown honestly whatever the values.
- Real FK-to-pixel residuals from about 50 DROID episodes. If an SO-101 is available: 20 real approaches on 8 artificial strawberries, hand-labelled IDs.
- A 20 s 'wrong twin' video, and a 5-slide deck for Prof. Yin.
### P1 Rig, envelope, ledger and HandoffBench v0 (Months 1-3 (Jan-Mar 2027)) -> Workshop paper at a 2027 robotics or agricultural-vision workshop (benchmark v0, metrics, regime map, blur envelope). Check calls and deadlines; none verified.
- M0 rig with sync and calibration (easy_handeye2 plus AnchorHEC/SyncHeC/MEMS-HEC comparison) and a measured SO-101 FK-error map.
- Wrist blur and depth envelope study (speed x range x exposure x shutter).
- M1 ledger with arm-aware gating, M2 projection prior, M3 ego-motion-compensated wrist tracking.
- HandoffBench v0 (about 60-80 sequences) with all geometry baselines and a first regime map.
- TrackEval extension for HS@1/HS@k, RAL, WTR.
### P2 Association method and HandoffBench v1 (Months 4-9 (Apr-Sep 2027)) -> RA-L submission with the ICRA 2028 presentation option (the ICRA deadline is typically mid-September; verify).
- M5 sliding-window min-cost-flow association with births, deaths and gap-bridging.
- M4 learned affinity, only if the P0/P1 gate shows geometry failing; SplitDiffGrasp-style contrastive pretraining with AMiF-style hard negatives.
- M6 target filter and re-acquisition, and closed-loop reach-the-right-fruit on SO-101 (Lite 6 if available).
- HandoffBench v1 (about 240 lab sequences plus about 2k synthetic) released in LeRobotDataset/TrackEval formats.
### P3 Label engine, write-back and consecutive picks (Months 7-12 (Jul-Dec 2027)) -> W2G label-efficiency paper to WACV or RA-L, or a combined method paper to CVPR 2028 if results are strong (deadlines unverified).
- M7 W2G label engine plus active-label queue, benchmarked against SAM 3 zero-shot, SAM 3 plus geometry adaptation and DropClick.
- M6 ledger write-back across consecutive picks; harvest completeness and ledger staleness.
- SplitDiffGrasp hook demo on the handed-off target.
- Thesis-proposal-ready narrative: benchmark, regime map, association, labels.
### P4 Field data, transfer and journal (Months 13-24 (Jan-Dec 2028)) -> Journal (JFR or COMPAG type) for the field system, plus a dataset paper to a NeurIPS-style Datasets and Benchmarks track (verify the current track name and dates).
- Field subset at Long Island strawberry farms (late-May to early-July window; grower permission needed) and, if a partner agrees, vineyard clusters on the North Fork.
- Apple transfer in OrchardBench plus a foam-wall mock-up; optional contact with the Cornell orchard-robotics center.
- Stretch M8 online calibration refinement under injected drift.
- Transfer study on an HRC/bin-picking or surgical multi-view dataset.
- Dataset paper and a journal article.

## hardware_bom
- SO-101 leader + follower arm parts | Low-cost 6-DoF arm (follower) plus teleop leader for demonstrations and data collection | 229.88 | Official BOM total verified via the TheRobotStudio GitHub (resources dossier). Excludes 3D printing and tools.
- 3D printing (filament or service) | Arm parts and camera mounts (official D405 and UVC wrist mounts exist) | 50-100 | Estimate.
- Intel/RealSense D405 | Wrist close-range RGB-D (W) | about 270 | Price unverified. RealSense was spun out of Intel in July 2025, and Cognex agreed to acquire it in Sept 2026, so check supply. A Detect2Grasp-style finger UVC module is the fallback.
- Small UVC RGB module (x2) | Finger/wrist RGB alternative (Detect2Grasp's finger camera beat a distal D405: 87.5% vs 60%) | about 20-40 each | Unverified estimate.
- RealSense D435i or Orbbec Gemini 336 | Fixed global RGB-D camera (G) | about 230-400 | Unverified. A second unit is optional for multi-static ground-truth surveying.
- USB3 PCIe card with separate controllers | Avoid frame drops; keep at most 2 cameras per controller | about 50-80 | Estimate. PATHoBot needed a dedicated PCIe card; LeRobot reads are software-timed.
- Tripod/mast, clamps, aluminium extrusion frame | Rigid fixed-camera mount and plant stand | about 80 | Estimate.
- Rigid ChArUco board | Extrinsic, hand-eye and latency calibration; ground-truth surveying | about 30-80 | Estimate.
- Artificial strawberries and tomato trusses, potted strawberry plants, LED grow light | Year-round lab mock-ups with controllable twin spacing and leaf occlusion | about 100-200 | Estimate.
- Lab GPU workstation (existing) or shared cluster | Training, Helios rendering, per-frame inference | 0 if lab-provided | Ask Prof. Yin. Empire AI access is unverified.
- Tier 2 (optional): UFactory Lite 6 | Stiffer arm for closed-loop field tests (the Detect2Grasp arm) | about 3,500-4,000 | Unverified price. Buy only if SO-101 FK error makes closed-loop results uninformative.
- Field kit: battery pack, laptop cart, shade cloth | One-season field capture | about 100-200 | Estimate.

## risks
- Geometry saturates (the central risk). Robofruit-style back-projection or the HarvestPoint-ACT rule may already reach near-ceiling HS@1. Mitigation: the P0 gate. If WTR is low everywhere realistic, lead with C1-C3 plus the LP births/deaths/write-back (still needed for wrist-born fruit and multi-pick ledgers) and the W2G chapter; drop the learned matcher.
- Difficulty seen as manufactured (cheap-arm FK error, software sync, injected latency). Mitigation: headline results use MEASURED errors after SyncHeC-class calibration. Injected noise is robustness only. Twin incidence and global depth uncertainty are measured on real plants and a field subset.
- Lab realism (artificial plants, grocery produce, one lamp) makes label curves flat and SAM 3 near-ceiling. Mitigation: potted real plants, field subset, focus W2G on hidden and partly occluded fruit, report flat results honestly.
- SO-101 backlash or FK error too large for closed loop. Mitigation: treat it as a realistic low-cost regime in the map; upgrade to a Lite 6 (tier 2) for closed-loop results.
- Wrist blur at harvest speed. Mitigation: the month-1 envelope study and blur-score gating; a global-shutter option if needed.
- Small benchmark (about 240 sequences) is thin for CVPR or a datasets track. Mitigation: target a workshop and RA-L first; grow with synthetic and field data.
- Field access and seasonality (strawberry window roughly late May to early July; grower permission). Mitigation: year-round indoor plan; field data is an add-on, not on the critical path.
- Advisor-lab resources unknown after Basak's graduation (hardware, robot, SplitDiffGrasp support). Mitigation: a sub-$1.5k rig; ask in the first meeting.
- Camera supply changes after the RealSense acquisition. Mitigation: Orbbec and UVC alternatives.
- Scooping risk from fast-moving 2026 work (e.g., Velasquez et al. https://arxiv.org/abs/2612.04687, in-hand camera plus ToF for the approach, 83% in the lab). Mitigation: re-check arXiv monthly and stay focused on the measured many-instance identity handoff.
- Federal funding uncertainty (an NSF cut proposed in the FY2027 request; continuing resolution). Mitigation: low-cost design and a mix of internal and federal routes.

## reviewer_objections_and_answers
- 'Just calibrate well; geometry already solves this (Robofruit; MOT-DETR is pose-noise resilient).' -> We agree it might, and we test it. Robofruit-style back-projection, the HarvestPoint-ACT rule and MOT-DETR-style MOT are baselines. The regime map reports where they succeed. Learned parts are used only where measured failures occur: twins within one diameter combined with global depth uncertainty of about 25 mm at range or under canopy occlusion. Even when geometry is sufficient, wrist-born fruit (about 60% of clusters invisible globally in CLASP), pick events and arm-occlusion gaps still need the LP association.
- 'Latency is solved: SyncHeC reports about 2.7 ms error.' -> Agreed, so latency is not our lead. We calibrate with SyncHeC-class methods; 2.7 ms at 0.3 m/s is under 1 mm. Injected desynchronization appears only as a robustness ablation. The dominant error sources we study are global depth and occlusion uncertainty, wrist RGB without depth, measured low-cost FK error, twin spacing and leaf re-occlusion.
- 'Arm masking and Mahalanobis plus Sinkhorn are standard.' -> Correct, and we do not claim them. They are cited (Know Thyself, Isaac ROS segmenter, SuperGlue-style OT) and used as components or baselines. The contributions are the benchmark and metrics, the regime map, and the kinematically-linked LP association with births, deaths, picks and ledger write-back.
- 'Detect2Grasp already reaches 85-87.5% with a finger camera alone.' -> In its field test, approach-phase occlusion did not occur because the outer foliage had been removed. The authors note that with noisy depth the arm would approach a nearby fruit. Their future work suggests scanning from base and tip cameras simultaneously, which is our setting.
- 'MSU argues eye-in-hand cameras blur and lose depth.' -> MSU asserts this but does not measure it. Its 2026 paper also says an end-effector camera would enable final-approach visual servoing, and lists that as future work. Our envelope study measures blur and depth versus speed and range, and the association gates on it.
- 'Why not wrist-only with active viewpoints (Harvey) or an observer arm (Active Observation)?' -> Both are baselines or comparisons. Harvey's single wrist camera must scan; its detection stage takes about 4.3 s of a 36.9 s cycle. An observer arm doubles the arm hardware. A static camera is cheap, monitors the whole plant, and keeps the ledger across picks.
- 'Cross-view pseudo-labelling is old (MCSSL, Zeng 2017, kinematic self-labelling).' -> Cited. Our slice is specifically W2G: a moving close-range camera continually teaching a fixed monitoring camera hidden-fruit presence and ripeness, with propagated uncertainty and an active queue, benchmarked against SAM 3. It is positioned as the label-efficiency chapter, not the main novelty.
- 'The benchmark is small and artificial.' -> It is targeted at a workshop and RA-L first. It controls twin spacing and occlusion systematically, which field data cannot. It adds a field subset to measure real twin incidence, synthetic pairs with perfect IDs, and an OrchardBench transfer.
- 'Dual-view fusion exists (Zarei 2025; Cuevas-Velasquez 2018).' -> Those fuse or switch views for ONE target and have no identity reasoning among look-alikes. Both are baselines.
- 'Is this robotics or vision?' -> Both. The core is a tracking and data-association problem (CV), evaluated with closed-loop task metrics (robotics). This is why RA-L/ICRA is the first target and CVPR only if the method contribution is strong.

# ALTERNATIVES
- A1 Two Eyes, One Label: wrist-to-global (W2G) label-efficient perception as the first paper: Spin M7 out as a standalone CV paper. Scripted arm sweeps let a close-range wrist camera generate pseudo-labels (amodal extent, hidden-fruit presence, ripeness) for a fixed monitoring camera, using FK with propagated uncertainty and an active-label queue for cycle-inconsistent instances. Benchmark against SAM 3 zero-shot, SAM 3 plus geometry adaptation, DropClick, and MCSSL-style pseudo-labels. Cite the established precedents explicitly (MCSSL https://arxiv.org/abs/2102.03442, Zeng 2017 https://arxiv.org/abs/1609.09475, https://arxiv.org/abs/1902.04810, https://arxiv.org/abs/1904.00952, https://arxiv.org/abs/2201.07665, Mitash https://arxiv.org/abs/1703.03347, https://arxiv.org/abs/2604.05354, van de Ven https://arxiv.org/abs/2512.20148). It is mostly offline ML with no closed-loop dependency. The judge scored it novelty 4, Yin fit 9, feasibility 9. || WHEN: Choose it if Prof. Yin wants a CV-first, label-efficiency paper aligned with SemiDAViL / Quest for Clone / active-learning cell counting, if lab robot hardware is limited at the start, or if the P0 gate shows geometry-only handoff already saturates. Realistic ceiling: WACV, RA-L or a workshop, not CVPR main.
- A2 ArmPass: keep the fixed camera alive while the arm passes, for continuous apple harvesting: Focus on an MSU-style apple fruiting wall. First a wrist blur and depth envelope study, then proprioception-conditioned gating (FK-rendered arm mask plus image-plane flow) so fixed-camera tracks survive the arm's passage. This removes the about 1 s per cycle MSU spends waiting for the arm to clear. The wrist camera takes over final-approach servoing, which is MSU 2026's own stated future work (https://arxiv.org/abs/2606.14089). Evaluate in OrchardBench (https://arxiv.org/abs/2607.06337) plus a foam-wall mock-up. Arm masking itself is precedented (Know Thyself https://arxiv.org/abs/2107.09047), so the contribution must be the measured envelope, the cycle-time and reliability gains, and the handoff. The judge ranked this idea last as a standalone (low novelty, apple-partner dependent). || WHEN: Choose it if a real apple partner materializes (for example contact with the Cornell orchard-robotics center) or Prof. Yin prefers a systems and field-impact paper with clear cycle-time numbers over a CV benchmark. Avoid it if there is no orchard access.
- A3 Glance, Peek, Pick: a fixed-camera fruit ledger that spends wrist views on cluster crops, with a SplitDiffGrasp belief: A planning-flavoured extension. The fixed camera keeps a plant-level ledger. A generative belief over hidden fruit (a SplitDiffGrasp-style stochastic/deterministic latent) decides where the wrist camera should 'peek' before committing to a pick. Ledger write-back after every pick tracks displaced and newly revealed fruit. Headline metrics are wrong-target rate, ledger staleness and harvest completeness, compared with HarvestPoint-ACT's rerank-after-each-attempt rule. Cite Mechanical Search (https://arxiv.org/abs/1903.01588) for pick-as-de-occlusion, and Cañadas-Aránega et al. (https://arxiv.org/abs/2609.18738) for NBV recovery of hidden tomatoes. The judge rated feasibility low, with a high chance of marginal measured gains. || WHEN: Choose it if Prof. Yin wants to continue the generative/diffusion grasping line from SplitDiffGrasp and the student is comfortable with planning and control, ideally as year-2 work after the handoff benchmark exists.

# SCENARIO CARDS

## S1 Protected-culture strawberry and cherry-tomato truss picking (look-alike twins) [PRIMARY (thesis core; year-round lab, seasonal field)]
  setting: Tabletop strawberry and cherry-tomato trusses in a lab mock-up (artificial and potted plants), later a high tunnel or U-pick field on Long Island. Fixed camera on a tripod or mast 0.6-0.9 m from the plant; SO-101 or Lite 6 arm.
  target_objects: Ripe strawberries and cherry tomatoes that look alike and sit within about one fruit diameter of each other, partly hidden by leaves and trusses.
  global_camera_role: Owns the plant-level identity ledger (3D Gaussians, ripeness, states), selects the target, watches the arm (arm-aware gating), keeps the target alive while the wrist loses it, and updates the ledger after each pick.
  wrist_camera_role: Owns the final approach below about 30 cm: fine 3D localization (D405) or close-range RGB (finger UVC). It disambiguates twins, gives birth to fruit hidden from the fixed view, and supplies close-up labels to the fixed camera (W2G).
  task_flow: 1. G scans the plant and builds the ledger.
2. Select the ripe target ID.
3. The arm approaches, and the kinematic prior projects all ledger entries into W.
4. Handoff happens at W's first detection of the target, under LP association.
5. Re-acquisition after leaf or arm occlusion.
6. Contact, then pick.
7. Pick event, then ledger write-back (picked ID retired, neighbours re-associated, revealed fruit added).
8. Next target.
  why_multi_camera_here: - Detect2Grasp (https://arxiv.org/abs/2501.19395): base-camera-only reaching 0% (n=15, 6.8 cm error) vs 87.5% lab (n=40) and 85.0% field (n=20) with a finger RGB camera; a distal D405 gave 60%.
- RGB-D centre error is 3.13 mm at 30 cm vs 24.72 mm at 150 cm (Liu 2025 via CLASP), so neighbours cannot be separated from afar.
- HarvestPoint-ACT (wrist only): 88% overall, but 75% in the heaviest occlusion bin; salient neighbours cause drift or stalls.
- Robofruit (https://arxiv.org/abs/2301.03947) notes the targeted berry 'might change without a change in reality' when the viewpoint changes.
  key_metrics: HS@1/HS@k, WTR, RAL (median/P90), ledger staleness, harvest completeness, contact error (mm), closed-loop pick success and cycle time.
  local_site_or_partner: Stony Brook lab (year-round mock-ups). Long Island U-pick strawberry farms in roughly the late-May to early-July window (grower permission needed; none contacted yet). Cornell's new Center for Agricultural Robotics and Intelligence (headquartered in Geneva; LIHREC in Riverhead is one of its three field sites) as a possible collaborator; LIHREC itself has no strawberry trials.
  yin_alignment: Global data association (Bise-Yin-Kanade ISBI 2011) with births, deaths and gaps; tracking under camera motion (Yin and Collins); the many-object, known-but-noisy-extrinsics counterpart of Exo2EgoPolicy; feeds SplitDiffGrasp the right fruit; AMiF hard negatives; CCDNet-style distractors.
  feasibility_notes: High. Tier-1 rig about $1-1.5k (only the SO-101 BOM of $229.88 is verified; other prices are estimates). The lab work needs no field access. The field subset is optional and seasonal. The main risk is geometry saturation, handled by the P0 gate.

## S2 Cluster crops where the fixed camera misses most fruit (blueberry, table and wine grape) [Secondary (strongest case for wrist-born tracks and W2G)]
  setting: Bushes or vines with dense clusters; the fixed camera on a cart or mast, the wrist camera on the arm. Lab mock-ups with artificial clusters, then a vineyard if a partner agrees.
  target_objects: Berry clusters and individual berries, mostly hidden from the fixed camera behind the visible cluster surface and foliage.
  global_camera_role: Bush- or vine-level cluster ledger and coarse targeting; keeps the cluster identity across arm passes and across picks.
  wrist_camera_role: Reveals clusters the fixed camera never saw (births), separates individual look-alike berries, and returns amodal and hidden-fruit labels to the fixed camera.
  task_flow: 1. G maps the visible clusters.
2. The arm sweeps or approaches.
3. W gives birth to hidden clusters through LP source edges and links them into the ledger.
4. Select and pick.
5. Write back to the ledger.
6. Periodic W2G retraining improves G's hidden-cluster recall.
  why_multi_camera_here: - CLASP (https://arxiv.org/abs/2609.18051): only 29/72 = 40.3% of blueberry clusters were in the global camera's view, while 23/25 = 92% were grasped once targeted.
- Fixed sensors fail on tomatoes hidden behind the visible cluster surface; NBV recovery reaches recall 82.8% (Cañadas-Aránega, https://arxiv.org/abs/2609.18738).
- GDA-YOLO11: success falls from 92.59% to 22.22% as occlusion rises, and single-view amodal masks add only about 3.5 points (https://arxiv.org/abs/2602.23953).
  key_metrics: Birth recall (wrist-born fruit correctly added), HS@1, WTR, ledger completeness, fixed-camera hidden-fruit recall after W2G vs human-label budget.
  local_site_or_partner: North Fork of Long Island AVA vineyards (Wikipedia gives 158.5 sq mi; vineyard acreage figures conflict, so do not quote them). LIHREC's research grape vineyard (Riverhead). Public data: AgriSORT table-grape benchmark (wrist D435i).
  yin_alignment: Birth and death hypotheses in global data association, as in his cell-tracking LP. Label-efficient learning (SemiDAViL, active-learning cell counting) through W2G. Do not use a 'cluster split = mitosis' analogy.
  feasibility_notes: Medium. Lab mock-ups are easy; vineyard access needs a partner and the grape season (late summer to fall; verify). Thin grape stems and sunlight stress depth sensing (Robofruit also reports depth problems for thin stems and in sunlight).

## S3 Apple fruiting wall with a fixed ToF camera plus an end-effector camera (MSU-style) [Secondary (transfer; high reviewer relevance)]
  setting: A planar fruiting-wall orchard. The fixed camera is about 1 m from the canopy (as in MSU 2026), the arm moves through its view. Simulation in OrchardBench plus a foam-wall lab mock-up.
  target_objects: Apples in a canopy with branches and leaves; neighbouring apples of similar colour and size.
  global_camera_role: Wall-level ledger and target ordering. Keeps tracks alive while the arm passes, instead of waiting for the arm to clear (MSU waits about 1 s per cycle).
  wrist_camera_role: Final-approach visual servoing and close-range localization refinement, which is MSU 2026's stated future work. It verifies identity before vacuum or gripper contact.
  task_flow: 1. G detects and orders apples.
2. The arm approaches; G gates on the arm mask.
3. Handoff to W.
4. W refines the pose and checks the twin.
5. Pick; on early acceptance, the next target starts immediately.
6. Write back to the ledger (displaced neighbours).
  why_multi_camera_here: - MSU 2025 (https://arxiv.org/abs/2506.05714): perception failures (occlusion 207, cluster 159, exposure 101) outnumbered vacuum failures (80).
- MSU 2026 (https://arxiv.org/abs/2606.14089): 80.0% over 1,738 cycles at 7.53 s with one fixed Percipio ToF camera. Early acceptance saves about 1 s. Its discussion says an end-effector camera would enable final-approach servoing.
- Its occluded fruit-centre error p95 is 27.6 mm (canopy occlusion, 124 paired instances).
- Zhang IROS 2022 (https://arxiv.org/abs/2203.00582): two static cameras raised F1 from 90.5% to 93.92%.
  key_metrics: HS@1, WTR, RAL during arm passage, cycle time saved by not waiting for arm clearance, contact error.
  local_site_or_partner: Cornell's $7.5M USDA SCRI Center of Excellence for Orchard Robotics (Karkee), as a contact, not a funder. OrchardBench (https://arxiv.org/abs/2607.06337) for simulation.
  yin_alignment: Tracking through occlusion under camera motion; robot-camera systems from his NRI smart-factory work (as an investigator).
  feasibility_notes: Medium-low for real orchards (seasonal, needs a partner); high in simulation. Note: MSU 2026 reports eliminating the earlier exposure failures, so do not use 'exposure 101' as current motivation.

## S4 Greenhouse and vertical-farm monitoring with wrist-to-global (W2G) teaching [Secondary (lowest risk, year-round; strongest label-efficiency fit)]
  setting: Indoor vertical farm or greenhouse bench with fixed monitoring cameras and an arm that periodically visits plants for close-up views or interventions.
  target_objects: Fruit, flowers and leaves tracked over days (ripening, growth), including organs hidden from the fixed view.
  global_camera_role: Continuous monitoring of every plant; long-term identity ledger across days; ripeness and phenotype estimation.
  wrist_camera_role: Scheduled close-up visits that resolve hidden or small organs and provide pseudo-labels (amodal presence, ripeness) to retrain the fixed camera; picks when ripe.
  task_flow: 1. G monitors continuously.
2. The ledger flags uncertain or cycle-inconsistent entries.
3. The arm visits them with W.
4. W2G pseudo-labels go back to G, and the active queue goes to a human.
5. G is retrained.
6. Repeat daily; the identity ledger persists across days.
  why_multi_camera_here: - Stony Brook's own vertical-farm cobot work (Mahalingam et al., ICRA 2024, https://arxiv.org/abs/2310.15385) used only an eye-in-hand D415, with no global camera.
- 3D label propagation turned 105 manual labels into 28,191 (van de Ven, https://arxiv.org/abs/2512.20148).
- MOT-DETR's synthetic data raised HOTA from 13.05 to 59.63 (https://arxiv.org/abs/2311.15674), so label supply is a bottleneck.
  key_metrics: Fixed-camera AP and recall on hidden or small organs vs number of human labels; long-term IDF1/HOTA across days; active-queue precision.
  local_site_or_partner: The Stony Brook vertical-farm cobot group (the Ramakrishnan / Chakraborty authors of 2310.15385) with CubicAcres; the Stony Brook micro-farm. Both are to be approached; no contact made.
  yin_alignment: Very strong: cell-lineage tracking over long time-lapse, active-learning cell counting, SemiDAViL, Quest for Clone, and his Sci Data 2018 tracking dataset.
  feasibility_notes: High. Year-round, shares hardware with S1, and needs no field season. Risk: SAM 3 may be near-ceiling on easy indoor produce, so focus on hidden organs.

## S5 Multi-arm harvesting with a shared fixed camera (identity de-duplication) [Exploratory (extension of the ledger)]
  setting: Two arms (for example two SO-101 followers, or a dual-arm platform) working the same plant or wall under one shared fixed camera, each arm with its own wrist camera.
  target_objects: The same look-alike fruit, possibly visible to both wrist cameras and the fixed camera at once.
  global_camera_role: A shared ledger that assigns fruit IDs to arms and prevents two arms targeting the same fruit; it watches both arms (two arm masks).
  wrist_camera_role: Each wrist camera hands off and confirms its assigned ID. Observations from both wrists are fused into the shared LP (two moving cameras plus one static camera).
  task_flow: 1. G builds the ledger.
2. Assign IDs to arms.
3. Both arms approach concurrently, with handoff per wrist.
4. The shared LP resolves duplicates and conflicts.
5. Picks are written back so the other arm sees the change.
  why_multi_camera_here: - MSU 2026 (https://arxiv.org/abs/2606.14089) is a modular DUAL-arm system served by one fixed camera, with arm-induced occlusion of that camera documented.
- Active Observation (https://arxiv.org/abs/2611.30658) shows a second arm's viewpoint raises servoing success from 64% to 94% for one target. Many-instance de-duplication across arms remains unmeasured.
  key_metrics: Duplicate-target rate, WTR per arm, throughput (fruit per minute), ledger staleness under concurrent picks.
  local_site_or_partner: Stony Brook lab (a second SO-101 follower is low-cost; the exact price comes from the official BOM). No external partner needed.
  yin_alignment: Global multi-camera data association. His multi-camera surveillance-era work with Porikli is only medium-confidence, so do not lean on it.
  feasibility_notes: Medium. Cheap hardware, but control and safety of two arms adds engineering. Best as a year-2 extension once S1 works.

## S6 Factory human-robot collaboration and bin picking of look-alike parts [Transfer (grant breadth; Yin's NRI line)]
  setting: Assembly work cell with a static overhead or side camera and a robot with a wrist camera; bins of identical screws, connectors or parts; human workers sharing the space.
  target_objects: Identical parts in bins or kits; tools; worker hands (tracked for safety and handover).
  global_camera_role: Work-cell ledger of part instances and kit state; tracks workers and the arm; selects which identical part to pick.
  wrist_camera_role: Final grasp localization and identity confirmation among identical parts; verifies kit and assembly state after placement.
  task_flow: 1. G tracks parts, workers and the arm.
2. Select a part ID.
3. Hand off to the wrist camera.
4. Pick and place.
5. Update the ledger and kit state.
6. Hand over to the worker, with G tracking the hand.
  why_multi_camera_here: - Yin's NSF NRI smart-factory HRC project (NRI-1830479, acknowledged in https://arxiv.org/abs/1908.07519; Yin as an investigator) motivates static plus robot sensing.
- His group's 2020 fog-computing assembly recognizer used two cameras (top and side) but recognized from the top camera only (about 95% on 10 operations), so the views were not fused: a gap to fill.
- Public multi-view data: Assembly101 (8 static plus 4 egocentric views, 4,321 videos; https://arxiv.org/abs/2203.14712) and HA-ViD (3,222 multi-view videos, NeurIPS 2023 D&B; https://arxiv.org/abs/2307.05721).
  key_metrics: HS@1 and WTR among identical parts, pick success, handover success, worker-tracking IDF1.
  local_site_or_partner: Lab work cell; public datasets (Assembly101, HA-ViD) for offline evaluation. Possible links to Yin's former NRI collaborators (Leu, Wiens, Gao); ask Yin.
  yin_alignment: Direct continuation of his NRI smart-factory and worker-activity work (Tao, Leu, Yin), so it gives ready grant text for an FRR proposal.
  feasibility_notes: High for offline evaluation on public data; medium for the real work cell. The HRC field is crowded, so position it as a transfer of the handoff method, not as a main thrust.

## S7 Surgical and lab-automation transfer (kinematically posed camera plus a static view) [Transfer (biomedical breadth; low hardware)]
  setting: Robotic surgery: an endoscope or instrument-mounted camera with known robot kinematics, plus a static room or overhead camera. Or lab automation: a fixed deck camera plus a gripper camera handling identical tubes or plates.
  target_objects: Look-alike surgical instruments or tissue landmarks; identical tubes, vials or well plates.
  global_camera_role: Room- or deck-level identity ledger of instruments and labware; monitors the robot.
  wrist_camera_role: Close-up localization and identity confirmation at the manipulation point: the endoscope or gripper camera.
  task_flow: 1. The static view tracks all instances.
2. The robot moves with known kinematics.
3. Hand off identity to the close-up camera.
4. Manipulate.
5. Update the ledger.
  why_multi_camera_here: - Hein et al. (MedIA 2023, https://arxiv.org/abs/2305.03535) recorded static plus head-mounted multi-view RGB-D of spine surgery; their best instrument-pose method used 5 cameras.
- Track2Map (https://arxiv.org/abs/2607.08408) notes surgical pipelines often depend on camera-trajectory priors from robot kinematics.
- Lab automation with vision correction reaches 98.5% placement accuracy (Fontenot et al., https://arxiv.org/abs/2512.06038).
  key_metrics: Cross-view IDF1/HOTA, HS@1 for the instrument or labware handoff, pose error.
  local_site_or_partner: Public datasets first (Hein et al. spine data; StereoMIS, as used by Track2Map). No clinical partner identified; ask Yin about BMI connections.
  yin_alignment: His Biomedical Informatics appointment; PhysioSplat (MICCAI 2026) and D4Recon (MICCAI 2025) surgical reconstruction; MICCAI area-chair roles (2026). Kinematically posed cameras link the harvest and surgery lines.
  feasibility_notes: Low hardware cost with public data, but real robot and clinical access (for example a da Vinci Research Kit) is a barrier. Best as a one-chapter transfer experiment.

# pitch_points_for_yin
- Fruit handoff is global data association with a moving, kinematically posed camera. It extends Bise-Yin-Kanade's LP tracklet linking (enter, leave, gap) across a fixed camera and a wrist camera, with births for fruit only the wrist sees and deaths for picked fruit.
- The gap in three numbers. Base-camera-only reaching: 0% (n=15) vs 85-87.5% with a finger camera (Detect2Grasp). The global camera sees only 40.3% of blueberry clusters (CLASP). MSU's 2026 apple robot (80.0% over 1,738 cycles) names end-effector visual servoing as future work. Yet no evaluated many-instance static-to-wrist identity handoff, metric or dataset was found.
- We are honest about the closest prior work. Robofruit already back-projects one target between co-mounted cameras, and MOT-DETR is robust to moderate pose noise. So month 1 MEASURES where geometry-only handoff fails (twin spacing, range and occlusion depth error, arm speed, measured FK error), and learned parts are added only there. The pilot plot will show the crossover, whatever it is.
- It is the robot-side, many-object counterpart of Exo2EgoPolicy (ECCV 2026). There, extrinsics are unknown and there is one hand-object pair. Here, extrinsics are known but noisy (FK, hand-eye, latency) and identity among look-alike twins must be preserved.
- It keeps the SplitDiffGrasp line alive after Basak's graduation. HandoffNet's embedding reuses the MultiViewEncoder cross-view contrastive pretraining on real global/wrist pairs, with AMiF-style twin hard negatives, and the handed-off target point cloud is exactly SplitDiffGrasp's inference input.
- A built-in label-efficiency chapter (W2G plus an active-label queue, benchmarked against SAM 3 zero-shot) maps onto SemiDAViL, Quest for Clone and active-learning cell counting.
- Benchmark-first, in the spirit of his Sci Data 2018 tracking dataset: HandoffBench-Fruit plus new metrics (Handoff Success, Re-acquisition Latency, Wrong-Twin Rate, ledger staleness, harvest completeness) as a TrackEval extension.
- Cheap and fast: a rig under about $1.5k (SO-101 BOM verified at $229.88), benchmark v0 and regime map by about month 3, an RA-L/ICRA 2028 submission around September 2027 (verify the deadline).
- Local and fundable: Long Island specialty crops (Suffolk about $364M in farm sales, 4th in NY), Cornell's new agricultural-robotics center with LIHREC as a field site, Stony Brook's own vertical-farm cobot group, and NSF FRR (27-501, no deadline) as a natural vehicle.
- Transfers beyond agriculture: smart-factory HRC with look-alike parts (his NRI line), and surgical or lab-automation scenes with kinematically posed cameras (his BMI and MICCAI line).

# questions_to_ask_yin
- What robot hardware and cameras does the lab have now (arm model, RealSense units, GPUs)? Is the setup used for Exo2EgoPolicy or SplitDiffGrasp real-robot experiments still available?
- Would you prefer the first paper to lead with the benchmark plus regime map (RA-L/ICRA style) or hold out for a method paper (CVPR style)? What result in the 2-week pilot would convince you either way?
- Is the Bise-Yin-Kanade LP association code (or a successor from your cell-tracking work) available to build on, and would you like the cross-view version framed as a direct extension?
- Can I reuse SplitDiffGrasp's MultiViewEncoder checkpoints and training code for cross-view contrastive pretraining on real global/wrist pairs? Does it run on D405-quality point clouds?
- Would you want the W2G label-efficiency chapter as the first, safer paper (WACV or RA-L), before the handoff method?
- Are you open to agriculture as the primary domain, or would you rather the same method be framed around factory HRC or surgical scenes, with agriculture as one application?
- Do you have contacts with Stony Brook's vertical-farm cobot group (Ramakrishnan and colleagues), the new Cornell agricultural-robotics center, or Long Island growers? Should I approach them, or would you prefer to?
- Does the fruit-constellation descriptor (configuration of sparse 3D points) fit the scope of your RI: Small Shape Configuration Learning grant, or is that a stretch?
- What compute can a student use (lab GPUs, the university cluster, Empire AI)?
- What position and timeline are realistic for me: a research assistant now, and the Fall-2027 PhD cycle your homepage mentions? What would you need to see from me by when?
- Which venues do you prefer for robotics-flavoured work from your group (ICRA/IROS/RA-L vs CVPR/ECCV vs WACV)?
- Would you consider an NSF FRR proposal (possibly with a USDA NIFA angle via the joint DCL, if it still applies) around this project, and would preliminary results from the benchmark help?

# funding_routes
- NSF Foundational Research in Robotics (FRR), solicitation NSF 27-501, issued Nov 2026 with no deadline (rolling); https://www.nsf.gov/funding/opportunities/frr-foundational-research-robotics/nsf27-501. FRR absorbed the topics of the sunset NRI program (sunset letter NSF 22-081). The often-quoted '20-30 awards' figure comes only from aggregators; check the solicitation text before quoting it.
- NSF-USDA/NIFA DCL NSF 24-080 (April 2024; https://www.nsf.gov/pubs/2024/nsf24080/nsf24080.pdf): agricultural-robotics proposals submitted to FRR with the title prefix 'NIFA:'; NSF reviews them, and those chosen for NIFA funding are moved to NIFA. FLAG: whether this carries over unchanged under NSF 27-501 is unconfirmed.
- USDA NIFA AFRI priority code A1521, 'Engineering for Agricultural Production and Processing' (Agriculture Systems and Technology; robotics and mechanization among its goals). Its FY2026 deadline (4 Dec 2025) has passed; FY2027 dates will be set in the FY2027 notices. FLAG: details were seen only through search results; NIFA pages were not read directly.
- USDA Specialty Crop Research Initiative (SCRI): exists and funds specialty-crop automation (Cornell's $7.5M orchard-robotics center is an SCRI award). The FY26 pre-application deadline (15 June 2026) is closed. FLAG: FY27 dates unverified. Realistically a large multi-institution route, so join via a partner rather than lead.
- Partners, not funders: Cornell's Center for Agricultural Robotics and Intelligence (announced Nov 2026; co-led by Yu Jiang and Hadas Kress-Gazit; headquartered in Geneva; LIHREC in Riverhead is one of three field sites), and Cornell's SCRI Center of Excellence for Orchard Robotics (Karkee). Both are useful for letters, data and field access.
- Prof. Yin's current acknowledged support (for student RA funding questions only, cite numbers not program names): NSF CMMI-2246673, NSF CAIF-2331769, SUNY AI Platform Award, and NSF RI: Small 'Shape Configuration Learning and Its Applications' (2024-2027, with Haibin Ling; whether this project fits its scope must be confirmed by Yin).
- Internal seed: a Stony Brook CT preprint by Yin's group acknowledges 'Stony Brook AI Innovation Institute Awards', so AI3 seed funding exists in some form. FLAG: current calls and eligibility unverified.
- USDA-NIFA/NSF AI institutes in agriculture (AIFARMS, AgAID, AIIRA): established 2020-21 with about $20M each over initial five-year awards. Renewal status as of Dec 2026 is unclear, so do not count on them as a route.
- FLAG (unverified, do not promise): Empire AI compute access; New York State agricultural programs.
- Macro caveat: the FY2027 President's budget request proposed a large NSF cut (reported as over 50%). Final FY2027 appropriations were unknown as of the 11 Dec 2026 continuing-resolution deadline, so treat every federal timeline as uncertain and keep the project low-cost.

# facts_to_avoid_or_flag
- Do NOT say 'no cross-camera target association exists'. Robofruit (https://arxiv.org/abs/2301.03947) back-projects the top-camera target into its bottom cameras and holds it during motion. Say instead: its cameras are all co-mounted on the picking head, it handles one target, and it associates once at the home pose. No evaluated many-instance static-to-wrist handoff with metrics was found.
- The dataset gap is medium confidence, and PATHoBot's hardware has both a fixed D435i array and an arm-tip L515 on a UR5e. Do not say no robot has both camera types; say no released synchronized dataset with cross-view fruit IDs was found.
- Latency: 87 ms is SyncHeC's REFERENCE latency. After calibration the error is about 2.7 ms. Do not make latency the lead problem.
- HECK (arXiv 2611.41721) is withdrawn. Do not cite it; use AnchorHEC, SyncHeC and MEMS-HEC. Do not repeat the dossier's 'AnchorHEC is the first' wording, which the paper itself does not claim.
- Do not claim FK-rendered arm masking, Mahalanobis gating or Sinkhorn/OT as contributions (precedent: Know Thyself, the Isaac ROS segmenter, SuperGlue-style OT).
- Do not use the 'mitosis = cluster split' analogy.
- MSU 2026 (Zhu et al., arXiv 2606.14089): ONE frame-fixed Percipio ToF camera at about 1 m. Its eye-in-hand blur and depth-degradation argument is asserted, not measured. It also names end-effector visual servoing as future work, so use it as both counter-argument and motivation.
- MSU 2025's '101 exposure failures' is stale: MSU 2026 reports eliminating camera-exposure failures. Branch interference accounted for only 14 vacuum failures.
- MSU occluded p95 of 27.6 mm refers to canopy occlusion on 124 paired instances, not to arm occlusion.
- Detect2Grasp: global = D435i on a pan-tilt on a TerraSentia+ base; eye-in-hand = AKK BA2 RGB camera between the fingers; arm = Lite 6; D405 near the gripper = 60%. Its corrupted-depth number is internally inconsistent (46.7% table vs 73.3% text), so never quote it. Approach-phase occlusion did not occur in its outdoor test because outer foliage had been removed.
- MOT-DETR is resilient to moderate pose noise (about -1.88 HOTA, not significant on real data). That supports the geometry baseline, so do not present pose noise as fatal.
- Beldek's 24.02 to 4.40 mm and 77.7 to 88.8% used motion-capture ground truth. The blackberry robot's sub-mm numbers came from a MicronTracker. DualLQR's 99% used OptiTrack, not vision.
- Venue fixes: Häni and Isler 'Visual Servoing in Orchard Settings' = IROS 2016; 3D Move To See = IROS 2019; Burusa semantic NBV = Biosystems Engineering 2024; A3N = Wang et al. COMPAG 193:106716 (2022); RVT = CoRL 2023, RVT-2 = RSS 2024; StreamVGGT = preprint; Kalib uses SpatialTracker (IROS 2025); HA-ViD = NeurIPS 2023 Datasets and Benchmarks; PATHoBot = ICRA 2021. Mobile ALOHA has a top camera. EasyHeC++ and SAM2Act venues are unverified.
- Waseda 'view collapse' is induced by adversarial training, not a generic property of multi-view VLAs. The kiwifruit '1,456' figure is fruit counted.
- Unverified, do not build arguments on them: commercial camera specs (BetterPick, Four Growers, Root AI), Monash 62.8/70.8% figures, SWEEPER performance numbers, Ringdahl +8%/+116%, Barth 2016, all hardware prices except the SO-101 BOM ($229.88), and all venue deadlines.
- Pauwels et al. IROS 2014 was seen only at search-snippet level. Read the full text before making any claim about how it differs.
- Bise, Yin and Kanade ISBI 2011: the citation host was unreachable in round 1. Re-check the exact citation before the meeting.
- Yin's title: 'SUNY Empire Innovation Associate Professor, Departments of Computer Science and Biomedical Informatics, Stony Brook University; faculty member of the AI Innovation Institute (AI3)'. Do NOT write 'AI3 core faculty'.
- Yin's service: AC for MICCAI 2026 and ECCV 2026 (homepage, Jan 2026), plus older roles. Do NOT mention CVPR 2027, WACV 2027 or AAAI 2027 AC roles; none were found.
- The CVPR 2009 Best Doctoral Spotlight and the MICCAI 2012 Young Scientist Award are described on his bio as awards to his GROUP. Do not phrase them as personal awards.
- NRI 1830479 (smart-factory HRC): say Yin was an 'investigator' on a past project, not 'PI', and not current funding.
- The 2020 fog-computing assembly paper used two cameras (top and side) but recognized from the top camera only. Do not call it multi-view fusion; say his group built and deployed a real-time multi-camera capture system.
- Exo2EgoPolicy: ECCV title 'Exo2EgoPolicy: Pose-Aligned Cross-View Policy Learning'; the project page title differs. PhysioSplat is MICCAI 2026, oral status unverified. UA-Pose is not Yin's paper.
- Porikli and Yin, 'Temporally Static Region Detection in Multi-Camera Systems' (PETS 2007): medium confidence only. Do not lean on it.
- Yin has no agriculture papers; precision agriculture appears only as a one-line mention in his 2019 'Vision + X' seminar. Do not claim prior agricultural work by him.
- Hritam Basak graduated in May 2026 and joined Amazon Robotics. Do not assume he is available in the lab. Re-read Yin's homepage recruiting notice (Fall 2027, including robotics) right before contacting him.
- Cite the CMMI-2246673 and CAIF-2331769 award numbers only; their program names were not verified.
- Cornell's new agricultural-robotics center is headquartered in Geneva; LIHREC is one of its three field sites. LIHREC (68 acres, research grape vineyard, about 20,000 sq ft of greenhouse) has no strawberry trials; Cornell's berry-variety trials run on growers' farms.
- Suffolk County: about $364M in farm sales (2022 Census, via a secondary table), 4th in NY by sales, 1st for nursery/greenhouse/floriculture/sod. Do NOT call it the leading agricultural county by sales. Long Island vineyard-acreage figures conflict (1,987 vs about 3,000), so do not quote them.
- H-2A: about 400,000 POSITIONS certified in FY2025 (398,258), not workers admitted.
- RealSense: spun out of Intel in July 2025 ($50M Series A). Cognex agreed to acquire it in Sept 2026; completion is reported only by secondary sources and price figures are inconsistent.
- Funding facts: the FRR '20-30 awards' figure is aggregator-only; DCL 24-080 carryover under 27-501 is unconfirmed; AFRI A1521's official title is 'Engineering for Agricultural Production and Processing', with FY27 dates TBD; the renewal status of the agricultural AI institutes is unclear.
- Mahalingam et al. (ICRA 2024, Stony Brook vertical farm) used a single eye-in-hand D415 with no global camera. Cite the first author as Mahalingam.
- Velasquez, Grimm and Davidson (arXiv 2612.04687, Dec 2026: in-hand camera plus ToF for the approach, 83% full-cycle success in the lab) is very recent; cite it carefully as concurrent work.
- Dataset-track naming in the dossiers is inconsistent. Verify the current NeurIPS Datasets and Benchmarks track name and dates before naming it as a target.
