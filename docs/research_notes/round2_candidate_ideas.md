# Round 2 candidate ideas (6, from 3 independent lenses)

## [method-first] Known Pose, Unknown Identity: Kinematics-Anchored Global Data Association between Exocentric and Eye-in-Hand Cameras (KAGA)
Use the robot's forward kinematics, with its hand-eye and latency errors modelled explicitly, as a geometric prior for cell-tracking-style global data association. A fixed global camera and a moving wrist camera then keep one consistent identity for every near-identical fruit from planning to contact. The confident cross-view matches are in turn used to re-estimate hand-eye calibration and camera-joint latency online.

**Problem.** Harvesters that pair a global (eye-to-hand) camera with an eye-in-hand camera hand the target over with ad-hoc rules [agri: handoff finding and section 5; robotview: harvesting finding]. Detect2Grasp re-detects in the wrist view and servos on the wrist detection. Seol 2026 freezes the global coordinates. Zhang IROS 2022 matches by IoU after an extrinsic transform, but only between two static cameras. In clusters of look-alike fruit, these rules mis-assign targets and cannot recover identity after leaves or the arm occlude the target.

Formal task. Given:
- a static camera G;
- a wrist camera W with pose T_GW(t) = T_G<-B * FK(q(t+delta)) * X, known only up to the hand-eye error X and the camera-joint latency delta;
- N near-identical objects with births (fruit hidden from G), deaths (picked, dropped or out of view) and long occlusions.
Estimate identity-consistent 3D tracks across both views and over time, together with (X, delta).

Why existing settings don't cover it. The problem sits between three settings, and none uses known kinematics [robotview (b) and Open problem 1]:
- static calibrated MTMC (TrackTacular, GMT, AI City);
- moving-camera cross-view MOT (DIVOTrack, MMCT, FusionTrack);
- ego-exo correspondence with unknown pose (DOMR 49.7/55.2, VGGT-Segmentor 67.7/68.0 IoU).

Missing data and metrics:
- No dataset has synchronized global and wrist streams with FK and cross-view fruit IDs [agri open problems; resources GAP; robotview benchmark finding].
- Handoff accuracy and re-acquisition latency are not standardized metrics [resources METRICS].
- Within-camera fruit MOT is itself weak: MinkSORT HOTA 44.77; WUR tracking accuracy at most 71.47% [agri; resources].

**Why multi-camera.** Neither camera alone can keep the identity of a look-alike target from plan to contact.

Global camera only:
- Detect2Grasp base-camera-only reaching: 0% success (n=15), 6.8 cm error.
- CLASP's global camera saw only 40.3% (29/72) of blueberry clusters. The other ~60% must be 'born' in the wrist view.
- MSU 2025, 130 field videos: perception failures were occlusion 207, cluster 159 and exposure 101, versus 80 vacuum failures.
- MSU 2026: the arm occludes the fixed ToF camera, blurs its RGB, corrupts depth near the arm and desynchronizes RGB-D, so the system waits ~1 s per cycle. Its discussion says a camera on or near the end-effector would enable final-approach visual servoing.
- Global depth error grows from 3.13 mm at 30 cm to 24.72 mm at 150 cm (Liu 2025 via CLASP), too coarse to separate neighbours at grasp scale.

Wrist camera only:
- HarvestPoint-ACT policies drift or stall when the target leaves the wrist view or a salient neighbour captures the policy.
- Wrist RGB alone gives no distance cue.
- Hsu et al. (ICLR 2022): the hand view helps only when it sees enough of the scene.

Both together:
- Detect2Grasp in-gripper RGB: 87.5% (lab), 85.0% (field, 10.98 s).
- Beldek fusion: picking-point error 24.02 -> 4.40 mm, success 77.7 -> 88.8%.
Those gains depend on handing the RIGHT fruit over, which no system does explicitly.

Unlike ego-exo pairs, this pair's relative pose is known from FK up to a small, structured error. That makes it the ideal setting for geometry-gated association.

**Key insight.** In a robot, the cross-view geometry is neither unknown (as in ego-exo) nor static (as in MTMC). It is a known, time-varying function of the joint angles with a small, structured error: a hand-eye perturbation X in SE(3), plus a latency delta whose effect scales with end-effector velocity.

Propagating exactly that structured error into each view turns cross-view association into Mahalanobis-gated global data association. This is the MAP/LP tracklet linking with birth and death hypotheses that Yin used for near-identical cells.

Conversely, every confident cross-view match is a free calibration measurement. Association and calibration can therefore be solved jointly in an EM loop. Metric cycle-closure error (G->W->G, in mm) then provides free supervision for label-efficient training.

**Method components**
- Camera roles and data flow:
- G: platform- or mast-fixed RGB-D at about 1 m (MSU-style ToF, or a D435i/Gemini-class camera). It detects and tracks all fruit at 15-30 Hz and keeps a persistent 3D track memory M in the robot base frame.
- W: a small RGB camera between the gripper fingers (the Detect2Grasp-style collocated design; a D405 is optional). Used from pre-grasp, about 30-40 cm, down to contact.
- Joint states q(t) logged at 100 Hz or more with timestamps.
- Output: an identity-locked target state with covariance, sent to the servo controller and the pick scheduler.
- Per-view front-end:
- Detector plus SAM 2 instance masks (SAM 3 concept prompts optional).
- A CCDNet-style camouflage- and distractor-aware head for small green fruit in the far G view.
- DINOv2 or fine-tuned mask embeddings.
- 3D lifting in G with a range-dependent depth-noise model sigma(z), anchored on 3.13 mm at 30 cm and 24.72 mm at 150 cm.
- Kinematic Projection Uncertainty (KPU):
- Unscented propagation of the track covariance Sigma_i, the hand-eye perturbation xi_X in se(3), the latency delta (with sigma_delta) and joint-encoder noise through T_GW(t) into W pixels. Each G track becomes a 2D Gaussian (u_i, S_i) in the wrist image.
- The latency term scales with end-effector velocity J(q)q_dot, so gates widen automatically during fast motion and tighten at the pre-grasp pause.
- A URDF+FK-rendered robot mask in G marks pixels and depth corrupted by the arm as 'occluded-by-robot', not 'lost'. This directly handles MSU's arm-induced occlusion.
- GeoAssoc transformer:
- Tokens are G tracks (3D position, appearance, a 'constellation' descriptor of the k nearest neighbours' relative 3D layout, visibility history) and W detections (mask embedding, optional wrist depth, motion-parallax triangulation from successive FK poses).
- Cross-attention logits get a geometry bias of -1/2 * Mahalanobis(d_j; u_i, S_i).
- Gated appearance, geometry and motion streams, in the style of AM-Net.
- Output: a Sinkhorn soft assignment with dustbins for births (fruit invisible to G) and exits.
- Global data association layer:
- Sliding-window min-cost flow (LP) over tracklets from both views, following the Bise-Yin-Kanade MAP formulation.
- Hypotheses: intra-view link, cross-view link, birth, death (picked or dropped), gap-bridging through the robot-occlusion intervals predicted by the FK mask, and split (a cluster seen as one blob in G resolving into several fruit at close range, the analogue of mitosis).
- Edge costs come from GeoAssoc. Training is end-to-end through a differentiable Sinkhorn or perturbed-LP relaxation; the LP is solved exactly at test time on 5-10 Hz windows.
- Association-calibration EM (online self-calibration):
- High-confidence cross-view matches give reprojection residuals r_ij(X, delta).
- Robust Gauss-Newton on SE(3) x R, with a prior from an offline initialization (easy_handeye2, AnchorHEC or HECK; SyncHeC-style latency init).
- A CUSUM drift detector on the residuals triggers re-estimation.
- The updated (X, delta, covariance) feed back into KPU, so tighter calibration gives sharper gates and better association.
- Target-state fusion and scheduling:
- An information filter fuses G depth (range-dependent sigma) with W triangulation or depth for the identity-locked target, and exports mean and covariance to the IBVS/servo controller.
- G pre-selects and keeps tracking the next target while W servos on the current one (pipelining instead of waiting for the arm to clear the view).
- Label-efficient training:
- (a) Synthetic paired G+W renders from Helios/AgML with perfect IDs and randomized X, delta, blur and occlusion. MOT-DETR's evidence for this: HOTA 59.63 with synthetic plus real data vs 13.05 with real only.
- (b) On unlabeled real sequences, metric cycle-consistency losses G->W->G and forward-backward in time, with closure error measured in mm.
- (c) Kinematically verified pseudo-labels (low Mahalanobis distance plus high appearance agreement) to adapt both detectors to a new crop, orchard or lighting, using SemiDAViL / Quest-for-Clone-style test-time adaptation.
- (d) InfoNCE with hard-negative mining on look-alike neighbouring fruit (AMiF-style).
- Losses: assignment NLL (synthetic), InfoNCE, cycle-closure loss, calibration-residual loss, pseudo-label detection loss.

**Contributions**
- Problem formulation: 'kinematically-linked multi-object tracking' (KL-MOT), with an explicit error model (hand-eye X, latency delta, depth sigma(z)). It bridges static MTMC and unknown-pose ego-exo correspondence.
- The KAGA method: KPU geometric prior, the GeoAssoc transformer, and LP global association with birth, death, split and robot-occlusion hypotheses.
- Association-calibration EM: online hand-eye and latency refinement driven by the tracked task objects themselves, evaluated against offline AnchorHEC, SyncHeC and HECK.
- Label-efficient learning from metric cross-view cycles and kinematically verified pseudo-labels, with label-budget-vs-accuracy curves.
- The MultiCam-Harvest benchmark: synchronized global + wrist streams with joint states, timestamps, calibration, cross-view 3D fruit IDs, occlusion labels and pick outcomes. It covers indoor potted or artificial strawberry and cherry tomato plants, a short field set, and a Helios synthetic split. New metrics: handoff accuracy, re-acquisition latency, and ID switches at handoff, reported with CVIDF1/CVMA, HOTA/AssA and IDF1.
- Transfer and generality:
- the same model on DROID and RH20T (calibrated wrist + external cameras);
- factory HRC tracking of identical parts;
- a pose-unknown degraded mode on ego-exo data (Hein et al. surgical static + head-mounted cameras; Assembly101), linking back to Exo2EgoPolicy.

**Connection to Yin**
- Bise, Yin & Kanade, 'Reliable Cell Tracking by Global Data Association' (ISBI 2011): its MAP/LP tracklet linking is the backbone of KAGA's association layer. Births = fruit hidden from G, deaths = picked or dropped fruit, mitosis = a cluster resolving into individual fruit. Pitch line: 'fruit tracking across views is cell tracking with a moving microscope whose pose you know.'
- Yin & Collins, CVPR 2008 (tracking and re-detection after occlusion under a moving airborne camera): this is the wrist camera's failure mode under leaves. KAGA's gap-bridging and the new re-acquisition-latency metric operationalize it.
- Exo2EgoPolicy (ECCV 2026, 'Pose-Aligned Cross-View Policy Learning') disentangles pose from UNKNOWN extrinsics. KAGA is the robot-side 'known up to calibration' counterpart, and its no-FK degraded mode reuses exo/ego pose reasoning. One framework thus spans unknown to known extrinsics.
- Label-efficiency line: SemiDAViL (CVPR 2025), 'Forget More to Learn More' (ECCV 2024), 'Quest for Clone' test-time adaptation (MICCAI 2024) and active-learning cell counting (MICCAI 2021). Uses: kinematically verified cross-view pseudo-labels, test-time adaptation to new orchards and lighting, and active labelling of the most uncertain associations.
- CCDNet (Liao & Yin, arXiv 2603.29228), camouflage- and distractor-aware small-target detection: the far-view detector for small green fruit among leaves and look-alike distractors.
- AMiF (Zou & Yin, CVPR 2025): contrastive and optimal-transport alignment with hard-negative mining. Here the hard negatives are look-alike neighbouring fruit, and Sinkhorn/OT does the assignment.
- AM-Net (Karim, Qin & Yin, arXiv 2209.07922) and DSTA (arXiv 2106.10197): multi-stream spatio-temporal attention fusion, the template for GeoAssoc's appearance, geometry and motion streams.
- NSF NRI 'Intelligent Human-Robot Collaboration for Smart Factory' (NRI-1830479, acknowledged in arXiv 1908.07519): the factory transfer (static cell cameras plus a robot wrist camera tracking identical parts) answers that project's stated 'limited one-to-one sensing' challenge.
- Sci Data 2018 phase-contrast tracking dataset: precedent in Yin's group for releasing a tracking benchmark, which motivates MultiCam-Harvest.

**Closest prior work**
- Detect2Grasp: Precision Harvesting in Cluttered Environments (Koe et al. 2025) (https://arxiv.org/abs/2501.19395): Global D435i on a pan-tilt plus a small RGB camera between the fingers. It re-detects in the wrist view and servos with no cross-view identity. The authors name approach-phase occlusion as a failure mode and suggest multiple perspectives as future work. KAGA adds identity-preserving handoff, occlusion recovery and online calibration.
- Algorithm Design and Integration for a Robotic Apple Harvesting System (Zhang et al., IROS 2022; DualCamFusion) (https://arxiv.org/abs/2203.00582): Two STATIC platform cameras matched by extrinsic transform plus IoU/fuzzy fusion (F1 90.5 -> 93.92%). No moving camera, no temporal association, and no latency or calibration uncertainty. It is our geometry-only baseline.
- Seol et al. 2026, ordering optimization with global + end-effector cameras (https://arxiv.org/abs/2611.07293): Keeps the global-camera coordinates for planning and does not re-associate fruit between cameras.
- HortiBot (IROS 2024) (https://arxiv.org/abs/2403.15306): Online data association across views from a dedicated third 'head' arm with stereo cameras. It is a single moving sensor head: no static-to-wrist identity handoff and no calibration or latency error model, and it needs an extra arm.
- WUR multi-view 3D MOT / MinkSORT / MOT-DETR (Rapado-Rincón et al.) (https://arxiv.org/abs/2311.15674): 3D MOT from ONE eye-in-hand camera with robot poses (MinkSORT HOTA 44.77; MOT-DETR 59.63 with synthetic data; resilient to moderate pose noise). No second camera and no cross-camera handoff. See also https://arxiv.org/abs/2211.02760 and https://arxiv.org/abs/2307.05219.
- Transformer-Based Spatio-Temporal Association of Apple Fruitlets (2025) (https://arxiv.org/abs/2503.03200): Self/cross-attention over fruitlet shape and position across days and camera poses (F1 92.4%). Offline, from stereo images on different days, with no kinematic uncertainty model and no live global-to-wrist handoff. Its encoder is a candidate GeoAssoc component.
- Horticultural Temporal Fruit Monitoring via 3D Instance Segmentation and Re-Identification (Fusaro et al., CEA 2026) (https://arxiv.org/abs/2411.07799): Learned 3D fruit descriptors with attention-based probabilistic matching across time on point clouds. Not cross-camera and not real-time during a reach.
- Ego-exo object correspondence: VGGT-Segmentor / V2-SAM / cycle-consistent mask prediction with test-time training (https://arxiv.org/abs/2604.13596): Relative pose is unknown; these use appearance and learned geometry (67.7/68.0 IoU on Ego-Exo4D) and non-metric cycles. KAGA replaces the learned pose with FK plus explicit uncertainty and uses metric cycles; these methods serve as appearance modules and baselines. See https://arxiv.org/abs/2511.20886 and https://arxiv.org/abs/2602.18996.
- DIVOTrack (IJCV 2023) and CalibFree (2026) (https://arxiv.org/abs/2302.07676): Cross-view MOT with moving (DIVOTrack) or uncalibrated (CalibFree, https://arxiv.org/abs/2605.09245) cameras on pedestrians. No kinematic chain links the cameras.
- MVTracker (ICCV 2025) (https://arxiv.org/abs/2508.21060): Feed-forward multi-view 3D point tracking that needs known STATIC camera poses. Point-level rather than identity-level, and untested with a kinematically posed moving camera.
- AnchorHEC / SyncHeC / HECK (late-2026 calibration) (https://arxiv.org/abs/2611.02884): Offline or once-per-session targetless calibration of wrist and fixed cameras (SyncHeC also estimates latency, against an 87 ms reference; HECK uses depth plus robot kinematics). None is coupled to tracking or uses task objects online; they serve as KAGA-EM's initializers and baselines. See https://arxiv.org/abs/2611.02999 and https://arxiv.org/abs/2611.41721.
- Hybrid Multi-camera Visual Servoing to Moving Target (Cuevas-Velasquez et al., IROS 2018) (https://arxiv.org/abs/1803.02285): A rule-based 'Master' switches between eye-to-hand and eye-in-hand cameras by distance. It does no identity reasoning among multiple look-alike targets.
- Reliable Cell Tracking by Global Data Association (Bise, Yin, Kanade, ISBI 2011) (https://www.ri.cmu.edu/pub_files/2011/0/ISBI2011_BISE_Final.pdf): Single static microscope. KAGA extends its LP association to two cameras linked by uncertain kinematics, with calibration estimated inside the loop.

**Risks**
- Novelty risk. arXiv searches on 2026-12-12 found no work on kinematics-anchored identity association between a static and a wrist camera. Queries: 'eye-in-hand eye-to-hand', 'wrist camera cross-view', 'fruit data association camera', 'dual camera harvesting', 'self-calibrating multi-object tracking', 'ego-exo object correspondence robot', 'fruit re-identification', 'end-effector camera fruit localization'. The closest are HortiBot's single-head association, the fruitlet association transformer, V2-SAM/CCMP (ego-exo) and calibration-only work (AnchorHEC, SyncHeC, HECK). Mitigation: stake the claim early with a workshop paper and a dataset release.
- Wrist motion blur and latency (the MSU objection). Predict blur from FK velocity times exposure and down-weight those frames. Model latency explicitly and estimate it online. Never require wrist depth; use FK motion-parallax triangulation instead.
- Appearance-identical fruit. Rely on the constellation descriptor, metric geometry gates and hard-negative mining, not appearance alone; AgriSORT dropped appearance for this reason.
- Little real labelled data. Synthetic paired views (MOT-DETR: 13.05 -> 59.63 HOTA with synthetic data), artificial plants for exact repeatability, cycle self-supervision.
- Calibration drift may be small in practice. MOT-DETR was resilient to moderate pose noise (HOTA -1.88, not significant on real data). Mitigation: focus evaluation on the close-range, high-speed regime where latency dominates, and report curves under controlled perturbations rather than claiming field drift magnitudes, which are unmeasured.
- No agriculture data or partners in Yin's lab, and seasonality. Use the indoor year-round rig and the Stony Brook hydroponic micro-farm. Approach the Stony Brook vertical-farm cobot group (Containerized Vertical Farming Using Cobots, ICRA 2024) for shared hardware.
- Real-time budget. Run association only on W regions of interest at 5-10 Hz, G detection at 15 Hz, and a small LP window.

## [method-first] Pushed by the Hand, Blown by the Wind: Kinematics-Split Diffusion for Anticipatory 4D Tracking with Global and Eye-in-Hand Cameras (SplitSway)
Forecast where the fruit's cut point will be over the next 100-500 ms by splitting its motion into two parts. The robot-induced part is deterministic and physics-informed, because the arm's geometry and motion are known from forward kinematics. The exogenous part (wind, rebound) is stochastic and modelled by diffusion. The global camera observes the branch-scale cause and the wrist camera the millimetre-scale effect, fused through exact kinematic ego-motion removal.

**Problem.** During the final approach the target is not static:
- branches struck during approach shift the apple before contact (MSU 2026 field failures);
- wind and oscillation move fruit (Häni & Isler, IROS 2016; DualLQR; Mehta citrus servoing under fruit motion).

Sensing degrades at exactly that moment:
- the arm occludes and corrupts the global camera (MSU 2026);
- the wrist view is dominated by its own ego-motion, and wrist RGB has no distance cue (HarvestPoint-ACT).

Controllers today servo on the latest detection or use motion capture; DualLQR's 99% on oscillating apples used OptiTrack, not vision.

Gaps (from the dossiers):
- Closed-loop tracking of the moving fruit and peduncle during contact is only partly solved [agri: open problems, fruit and branch motion].
- NeRF/3DGS in agriculture serve counting and phenotyping, rarely the closed-loop pick [agri section 6].
- Dynamics-from-video methods (GS-Dynamics, Embodied Gaussians) use static multi-camera rigs [robotview: GS finding].
- Using the moving wrist-static baseline for 3D tracking of deforming targets is untested; MVTracker assumes static posed cameras [robotview: open problems, dynamic baseline geometry].
- Real-time multi-camera reconstruction of branches and leaves that deform when touched is open [yin open problems].

Task. Given synchronized G and W video, joint states, and the planned arm trajectory, output a calibrated predictive distribution over the 3D trajectory of the fruit pose and cut point for horizons of 0.1-0.5 s. It must be robust to arm occlusion in G and to ego-motion and blur in W.

**Why multi-camera.** The cause and the effect of the target's motion are visible to different cameras.

The cause is the branch lever, the arm-canopy contact region, and coherent foliage motion that reveals wind. The global camera at about 1-1.5 m sees all of this in context, until the arm occludes it. Even then, an FK-rendered arm mask tells us exactly which part is hidden.

The effect is the fruit and peduncle displacement. The wrist camera measures it at close range, where depth error is about 3 mm at 30 cm, versus about 25 mm at 150 cm for the global camera (Liu 2025 via CLASP).

Single-camera limits:
- Wrist-only: the target's motion is confounded with the camera's own motion, and wrist RGB has no distance cue (HarvestPoint-ACT).
- Global-only: occlusion was the top perception failure (207 of the MSU 2025 field failures), and the arm corrupts the fixed camera exactly during approach (MSU 2026).
- Detect2Grasp base-only reaching: 0% success (n=15, 6.8 cm error).
- Beldek fusion cut picking-point error from 24.02 to 4.40 mm, but on static targets.

With FK, the pair becomes a dynamic-baseline stereo rig with exactly removable wrist ego-motion. That enables triangulating thin peduncles neither depth sensor resolves well; Robofruit reports D435i limits on small fruit. Robotview lists this as untested.

**Key insight.** In the robot's own workspace, motion has two sources with different epistemic status. What the robot does to the plant is a KNOWN input: arm and gripper geometry and velocity come from FK and the URDF. Wind and elastic rebound are UNKNOWN.

This is Yin's 'Fixed Reality, Diffused Possibility' split, moved from static geometry to dynamics:
- a deterministic, physics-informed response to the known push, with plant stiffness identified online from that known excitation;
- plus a diffusion-modelled residual for exogenous sway.

Forward kinematics also removes the wrist ego-motion exactly and gives a dynamic stereo baseline. The global camera can therefore estimate the cause while the wrist camera measures the effect, in one metric frame.

**Method components**
- Camera roles:
- G: fixed RGB-D at about 1-1.5 m, observing the whole branch, the arm-canopy contact region and surrounding foliage (the wind cue).
- W: wrist RGB (D405 optional), observing fruit and peduncle from about 40 cm to contact.
- Known inputs: joint states q(t) and the planned trajectory q(t:t+H).
- Outputs: K samples of future cut-point and fruit-pose trajectories, summarized as mean, covariance and modes.
- Kinematic observation model:
- Causal per-view point tracking (TAPNext / CoTracker3 online mode) on query points seeded on the fruit, peduncle and supporting branch from detector + SAM 2 masks.
- Exact wrist ego-motion removal via T_GW(t) = T_G<-B * FK(q(t+delta)) * X, with delta and X from online calibration or a SyncHeC-style initialization.
- Dynamic-baseline triangulation of thin peduncles between G and W rays.
- An exposure-integrated likelihood that integrates the FK camera trajectory over the shutter interval, in the spirit of RoMo-GS's analytic exposure integration. Blurred wrist frames then contribute calibrated evidence instead of being discarded, which answers the MSU blur objection.
- Robot-as-known-geometry field. URDF capsules or an SDF, posed by FK, provide:
- (i) arm-occlusion masks in G, so occluded points are flagged 'occluded-by-robot' and propagated by the dynamics model rather than dropped;
- (ii) the contact boundary condition (gripper-plant proximity and penetration) that drives the deterministic branch. This is the analogue of PhysioSplat's collision-repulsion term, with a rigid field that is known rather than segmented.
- Deterministic branch ('Fixed Reality'):
- A sparse plant graph: branch nodes, the peduncle, and the fruit as a pendulum-like rigid body.
- A GNN / position-based-dynamics integrator conditioned on robot contact.
- Physics regularizers adapted from PhysioSplat's deformable-body module: elastic-rod/ARAP strain, robot-plant collision repulsion, peduncle-length preservation.
- Online system identification of stiffness, damping and attachment from the observed response to the KNOWN push.
- Observation-referenced outputs (each node anchored to its last valid observation, as in the 2026 surgical forecasting work).
- Stochastic branch ('Diffused Possibility'):
- A conditional diffusion / flow-matching model over residual node trajectories for horizon H.
- Conditioned on the deterministic rollout, the recent residual history, and a wind descriptor pooled from coherent foliage motion in G.
- SE(3)-conditioned on the robot and camera pose, as in Exo2EgoPolicy's viewpoint-conditioned latent diffusion.
- Consistency-distilled to 2-4 sampling steps for at least 10 Hz.
- K samples give the predictive distribution of the cut point.
- Disentanglement training:
- Segments with the arm far from the canopy train only the stochastic branch (pure exogenous motion).
- Fan-off lab segments train only the deterministic branch.
- An HSIC independence penalty between the residual and robot-contact features stops the stochastic branch from explaining robot-induced motion.
- G and W point clouds are encoded with SplitDiffGrasp's MultiViewEncoder, re-pretrained with cross-view contrastive alignment on FK-aligned real G/W pairs instead of K=4 synthetic depth views.
- Supervision:
- Self-supervised forecasting on unlabeled real data: future frames arrive for free, so track-reprojection losses in both G and W at t+Delta.
- Simulation pretraining in OrchardBench (moving foliage, plus an added global camera) with domain-randomized stiffness and wind spectra.
- A lab rig with a programmable fan and fiducials on fruit backs and peduncles for metric ground truth.
- Losses: multi-view reprojection, diffusion denoising, physics residuals, HSIC, and a forward-backward cycle consistency on forecasts (J-AAN-style).
- Anticipatory, uncertainty-aware control interface:
- The predicted cut-point distribution feeds a feed-forward visual servo or MPC (DualLQR-style moving-target tracking, but vision-based).
- The controller slows or abstains when forecast covariance exceeds the gripper's capture region.

**Contributions**
- Formulation of kinematics-split 4D forecasting: target motion decomposed into a known-input deterministic part and an exogenous stochastic part, observed by a static camera plus a kinematically posed wrist camera.
- A kinematic observation model with exact wrist ego-motion removal, an exposure-integrated wrist likelihood, dynamic-baseline peduncle triangulation, and FK-rendered arm-occlusion handling in the global view.
- SplitSway dynamics: a physics-informed deterministic branch with online system identification from known pushes, plus a consistency-distilled diffusion residual, with disentanglement regularizers.
- The PushSway benchmark: synchronized G + W + joint states under controlled robot pushes and controlled fan wind, with fiducial and simulation ground truth for fruit and peduncle trajectories. Metrics cover probabilistic forecasting and push/sway component separation.
- Closed-loop anticipatory picking on the rig and in the field, plus two transfers:
- robotic surgery: tool-induced vs physiological tissue motion, with endoscope pose from kinematics;
- factory HRC handover: robot-induced vs human-induced object motion.

**Connection to Yin**
- 'Fixed Reality, Diffused Possibility' (ECCV 2026; SplitDiffGrasp code): the same deterministic/stochastic split, moved from static geometry to dynamics. We reuse its MultiViewEncoder (pretrained with cross-view contrastive alignment over K=4 depth views) for FK-aligned real G/W point clouds, and adapt its Global/Local Conditional Diffusion to the residual dynamics.
- PhysioSplat (MICCAI 2026):
- Its rigid-tool vs deformable-tissue decomposition (PSGD) maps to an FK-known rigid robot field vs a deformable canopy.
- Its physics terms (ARAP strain, collision repulsion, volume preservation) map to elastic-rod strain, robot-plant repulsion and peduncle-length preservation.
- The surgical transfer returns to PhysioSplat's home domain, with kinematics replacing learned tool segmentation.
- D4Recon (MICCAI 2025): dual-stage spatial+temporal deformation and dual-scale depth guidance, the template for the deformation module and G-depth guidance.
- Exo2EgoPolicy (ECCV 2026): SE(3) viewpoint-conditioned latent diffusion, reused to condition the residual diffusion on robot/camera SE(3).
- Anticipation line with Leu and Qin: J-AAN (TCSVT; self-knowledge distillation and cycle consistency) and DSTA accident anticipation (arXiv 2106.10197). They supply the forecasting motif and the forward-backward cycle loss on trajectories.
- NSF NRI smart-factory HRC project (NRI-1830479): the HRC handover transfer, where the static cell camera sees the human (stochastic) and the wrist camera sees the object.
- UA-Pose (CVPR 2025; Basak with the Amazon collaborators, Yin not an author): uncertainty-aware pose estimation with online completion, a group-adjacent building block for fruit pose.

**Closest prior work**
- Observation-Referenced Tissue Deformation Forecasting with Tool-Driven and Residual Dynamics (arXiv, Oct 2026) (https://arxiv.org/abs/2610.14191): Closest in spirit: deformation driven by the known future tool trajectory, plus an optional PERIODIC harmonic residual. It uses scene-specific differentiable PBD fitted per clip, from a single endoscopic view. SplitSway is an amortized learned model with a moving wrist + static camera pair and a non-periodic diffusion residual, aimed at closed-loop picking. We adopt its observation referencing and use it as the surgical-transfer baseline.
- SurgReact: From Actions to Reactions, instrument-conditioned tissue geometry for surgical world modeling (arXiv, Nov 2026) (https://arxiv.org/abs/2611.39936): Predicts instrument-conditioned tissue pointmaps for video generation. Deterministic, with no exogenous stochastic term and no multi-camera kinematic fusion.
- OrchardWorld-Sim (arXiv 2026) (https://arxiv.org/abs/2612.08044): A 15.4M-parameter latent-dynamics model in simulation that predicts harvest OUTCOMES (detachment AUROC 0.778, branch contact) to rank actions. It is simulation-only and does no metric trajectory forecasting or real global+wrist fusion. It is complementary: our forecasts could feed its utility model.
- GS-Dynamics: Dynamic 3D Gaussian Tracking for Graph-Based Neural Dynamics Modeling (CoRL 2024) (https://arxiv.org/abs/2410.18912): Action-conditioned GNN dynamics learned from multi-view RGB of robot interaction. Static camera rigs, offline, deterministic, with no exogenous forcing.
- PhysTwin (2025) (https://arxiv.org/abs/2503.17973): Spring-mass + Gaussian-splat physical twins built by multi-stage inverse optimization from sparse videos. Offline per object, with no moving kinematic camera and no stochastic exogenous term.
- Embodied Gaussians (2024) and 3DGSim (2025) (https://arxiv.org/abs/2406.10788): Physics/particle + Gaussian world models corrected or learned from static multi-camera rigs (3DGSim: https://arxiv.org/abs/2503.24009). Deterministic, with no wrist camera and no anticipatory cut-point output.
- VPM: Learning the 4D World through Point Trajectory Forecasting (arXiv 2026) (https://arxiv.org/abs/2610.28594): A camera-conditioned multi-view world model that forecasts video and persistent point trajectories. Generic, with no known-input/exogenous split and no FK-posed moving camera; it serves as our unsplit forecasting baseline.
- MVTracker (ICCV 2025) (https://arxiv.org/abs/2508.21060): Multi-view 3D point tracking that requires static known poses. It tracks but does not forecast or model dynamics; it serves as a front-end baseline.
- 4D Reconstruction from Sparse Dynamic Cameras (arXiv 2026) (https://arxiv.org/abs/2606.04593): Three independently moving cameras plus one fixed camera, with poses estimated by feature matching. Offline reconstruction and no forecasting. SplitSway gets poses from FK and forecasts online.
- DualLQR: grasping oscillating apples (IAS-19, 2024) (https://arxiv.org/abs/2409.16957): 99% grasp success, but the apple state came from OptiTrack, not vision. The authors note the robot can block the view and more sensing is needed near the fruit. SplitSway supplies that vision-based state plus a forecast.
- Visual Servoing in Orchard Settings (Häni & Isler, IROS 2016) (https://arxiv.org/abs/2208.11538): Eye-in-hand servoing that converges under wind and partial occlusion. Reactive only, with no global camera and no forecast of contact-induced motion.
- Track2Map (arXiv 2026) (https://arxiv.org/abs/2607.08408): Online deformable GS SLAM on StereoMIS. It notes that surgical pipelines often depend on camera-trajectory priors from robot kinematics, which supports our kinematic-pose surgical transfer. It reconstructs but does not forecast tool-induced vs physiological motion.

**Risks**
- Novelty/overlap risk. arXiv searches on 2026-12-12:
- Queries: 'fruit motion prediction harvesting', 'tissue motion forecasting surgical', 'robot-induced deformation prediction camera', 'multi-view point tracking moving camera', 'deformable object dynamics multi-view robot gaussian', 'gaussian splatting harvesting', 'physics gaussian splatting deformable plant'.
- Found: the tool-driven + residual split in SINGLE-view surgical forecasting (2610.14191) and SurgReact; outcome-level orchard world models in simulation (OrchardWorld-Sim); static-rig dynamics models (GS-Dynamics, PhysTwin).
- Not found: forecasting with a kinematically posed static+wrist pair and a stochastic exogenous term.
- Mitigation: present 2610.14191 as independent validation of the split, beat it as a baseline, and emphasize the multi-camera and stochastic-residual contributions.
- Physical parameters may be unidentifiable. Use known robot pushes as deliberate excitation, observation-referenced outputs and a sparse plant graph. Fall back to a learned deterministic GNN if identification is unstable.
- Real-time diffusion. Consistency distillation to 2-4 steps, ROI-only processing, and a fallback to deterministic dynamics plus a Gaussian residual if the latency budget is exceeded.
- Ground truth in real canopies. Fiducials on hidden fruit surfaces, the controllable lab rig, simulation, and the self-supervised future-frame loss.
- Sim-to-real gap (FieldStraw6D reports synthetic-only training failing to transfer). Train the residual on real fan data and use domain randomization in OrchardBench.
- Greenhouses have little wind. Contact-induced motion and neighbour displacement still dominate there; test wind in the orchard field set.
- Scope creep. Paper 1 is offline forecasting plus the benchmark only; closed loop and transfers come later.

## [system-first] Never Blind, Never Idle: Kinematics-Gated Fusion of a Fixed and a Wrist Camera for Continuous Apple Harvesting
Keep the MSU-style frame-fixed camera and add a small global-shutter wrist camera. Use the robot's own joint states to predict, per pixel and per fruit, when each camera is unreliable: arm occlusion and ToF corruption in the fixed view, motion blur and minimum-range loss in the wrist view. The harvester can then keep perceiving while its own arm moves, servo the last ~30 cm, and track its own calibration drift online.

**Problem.** Eye-to-hand harvesters cannot perceive through their own arm. MSU's 2026 dual-arm apple robot (arXiv 2606.14089; 80.0% per attempt over 1,738 arm cycles, 7.53 s per arm cycle) uses one Percipio ToF camera ~1 m from the workspace. Its own data show the moving arm adds RGB motion blur, noisy ToF depth near the arm, RGB-D desynchronisation and direct occlusion. So it accepts a localisation frame only after the arm has cleared the field of view; its early-acceptance trick reclaims only ~1 s of idle time per cycle. Execution is then open-loop. The cost shows up in accuracy, not only time. In MSU's localisation table (fetched PDF, Table 4) occluded apples have MAE 8.9 mm and p95 27.6 mm, versus 1.05 mm / 2.96 mm unoccluded. In the 2025 field study (2506.05714), perception failures (occlusion 207, cluster 159, exposure 101) outnumbered vacuum failures (80). Branches struck during approach shift the apple before contact, and nothing corrects this. Wrist-only systems lose context instead. Harvey (1810.11920) must physically move its single wrist RGB-D to a long-range view, and its detection stage alone takes 4.3 ± 1.2 s of a 36.9 s cycle. HarvestPoint-ACT (2608.18446) loses the target from its wrist view and falls back to a stale base-frame estimate. Hybrid harvesters exist but use rule-based or one-shot hand-offs: Detect2Grasp servos on the most central wrist detection; the blackberry robot (2303.08947) switches at a fixed 6 cm; Beldek 2025 (2502.12406) fuses static snapshots offline. None of them models when each camera is unreliable, and none handles calibration drift (agri dossier open problems; robotview dossier: online drift-aware wrist+static calibration in the field is open; AnchorHEC, SyncHeC and MEMS-HEC run offline or once per session). The MSU papers justify the fixed camera by saying eye-in-hand mounting brings motion blur and depth degradation. That is asserted, not measured: the robotview verification notes the paper has no field data on eye-in-hand cameras. So the design trade-off has never been quantified.

**Why multi-camera.** Each camera fails exactly where the other is strong, and both failure modes can be predicted from robot state.

(1) Global-only is not enough:
- Base-camera-only reaching in Detect2Grasp (2501.19395) gave 0% success (n=15) with 6.8 cm gripper-to-fruit error.
- RGB-D fruit-centre RMSE grows from 3.13 mm at 30 cm to 24.72 mm at 150 cm (Liu 2025, COMPAG 237:110634, cited in CLASP 2609.18051). A camera ~1 m away therefore localises worse than one 30 cm away.
- MSU's occluded-apple p95 of 27.6 mm and its 207 occlusion failures (2506.05714) come from a single fixed viewpoint.
- The arm itself corrupts the global view during the most important phase (2606.14089).

(2) Wrist-only is not enough:
- Harvey spends arm time on long-range scans (detection stage 4.3 s) and cannot watch the canopy while working close in.
- HarvestPoint-ACT's wrist-RGB baselines lacked a distance cue and closed the gripper early.
- A bulkier camera on the last link reached only 60% in Detect2Grasp, versus 87.5% for a small camera between the fingers.

(3) Combining both helps:
- Detect2Grasp: 87.5% in the lab (n=40, 9.35 s) and 85.0% in a high tunnel (n=20, 10.98 s), versus 0% for the base camera alone.
- Beldek 2025: picking-point error fell from 24.02 to 4.40 mm and success rose from 77.7% to 88.8% (mocap ground truth).
- An in-gripper camera cut strawberry error from 11.50/5.25 mm to 3.12/4.06 mm (x/y) at a cost of 0.64 s (Sun 2026, 2601.02085).
- MSU's own discussion says an end-effector camera 'would enable visual servoing during the final approach, allowing real-time correction of position estimates'.

The fixed camera is still needed: it covers both arms' workspaces, handles target selection, and sees the gripper, which makes it a free calibration observer.

**Key insight.** The two cameras' failures are not random noise. They can be computed from proprioception.
- Fixed camera: corrupted exactly inside the arm silhouette rendered from FK, the URDF and the current extrinsics. The corruption is widened by the arm's image-plane flow (blur) and by ToF integration time near the moving links.
- Wrist camera: degraded exactly when the predicted blur b ≈ f·|v⊥|·t_exp / Z (end-effector twist from the Jacobian, target depth Z from the fused estimate) exceeds about 1 px, or when Z falls below the sensor's minimum range.

The system therefore neither waits (MSU) nor switches at a fixed distance (blackberry robot, Cuevas-Velasquez). It feeds these proprioceptive corruption priors into learned heteroscedastic reliability models and fuses both cameras continuously. It also shapes the final-approach speed so the wrist view is sharp where accuracy matters.

The arm passing through the global view is also an asset in two ways:
- Frames just before and after the arm passes give free self-supervised clean/corrupted training pairs.
- The gripper seen by the global camera, plus the same fruit seen by both cameras, continuously constrain the hand-eye and global extrinsics, so calibration drift becomes an estimated state rather than an offline chore.

**Method components**
- Camera roles and rig:
- Global: frame-fixed RGB-D (ToF like MSU's Percipio class, or active stereo such as D435i/Gemini 336) about 1 m in front of the workspace. It covers the full reachable workspace and does target selection, sequencing, canopy-change monitoring, and observing the gripper for calibration.
- Wrist: a global-shutter RGB module (sub-ms exposure, LED ring strobed with exposure) plus a short-range active-stereo depth camera (D405-class), mounted 5-8 cm behind a vacuum cup or soft gripper inside the cup's shadow. This avoids the bulky distal mount that collided with the canopy in Detect2Grasp.
- Joint states at ≥100 Hz with hardware timestamps. Hardware triggering where supported (PATHoBot needed hardware triggering plus a PCIe card; resources dossier). The image-joint offset δt is estimated online, since SyncHeC shows ~87 ms latencies are typical.
- Kinematic corruption renderer: from q(t), dq/dt(t), the URDF meshes and the current extrinsic estimate, render at 30 Hz with nvdiffrast or pyrender:
- the arm mask M(x,t);
- the arm depth D_arm(x,t);
- the arm image-plane flow F_arm(x,t).
Dilate by |F_arm|·t_exp plus a ToF integration-time margin to get a soft corruption prior A(x,t) ∈ [0,1]. This is the robot-side analogue of PhysioSplat's rigid-tool/deformable-tissue split: the arm is a rigid, exactly-posed field that can be masked out of the canopy.
- Global perception, arm-masked persistent tracking:
- Detector and segmenter (YOLO-seg or SAM 2 prompts), with 3D suction-point estimation. MSU's combined centre-weighted/DBSCAN localiser is the baseline.
- Per-fruit tracks are updated only with pixels where A is low. The arm occludes different pixels at different times, so tracks persist and re-acquire while the arm sweeps through the view. This follows Yin & Collins-style tracking and re-detection after occlusion.
- Output: per-fruit 3D estimate plus amodal visibility.
- ReliaNet-G (perception core):
- Input: RGB-D crop around each track, plus the A(x,t) crop, arm-relative depth, F_arm and a ToF-amplitude channel.
- Output: heteroscedastic 3D Gaussian (μ_g, Σ_g) for the suction or picking point.
- Loss: β-NLL (Gaussian negative log-likelihood) against ground truth, plus a coverage regulariser.
- Pretraining: in simulation.
- Fine-tuning: self-supervised on real 'arm-pass' pairs. The arm-clear frame (MSU's accepted frame) serves as pseudo ground truth for the corrupted frames 50-500 ms earlier or later, a label-efficient scheme in Yin's style.
- ReliaNet-W (perception core):
- Input: wrist RGB/depth crop seeded by projecting the global track through FK·X, plus the predicted blur kernel (from end-effector twist, exposure and Z), the depth-validity mask and the LED state.
- Output: (μ_w, Σ_w) for the picking point, plus the surface normal for vacuum-cup alignment.
- Training: sim plus real data, with mocap or probe ground truth.
- Fusion back-end: a sliding-window factor graph (GTSAM/iSAM2) per active target.
- States: target picking point p and velocity (random walk, to capture branch-strike displacement and wind), wrist hand-eye X ∈ SE(3) with a slow random-walk prior, global extrinsic G ∈ SE(3), and time offset δt.
- Factors:
  - global observations with Σ_g;
  - wrist observations with Σ_w;
  - a gripper-in-global factor from render-and-compare of the end-effector silhouette and keypoints in the fixed camera (EasyHeC/CtRNet/FEEPE-style), used whenever the gripper is visible;
  - the shared fruit state linking both cameras.
- An innovation χ²/CUSUM test flags sudden mount shifts and triggers a 3-second excitation motion for re-calibration.
- Phase-aware approach controller:
(i) Collision-checked fast transport to a pre-approach pose 25-30 cm from the fruit, planned from the global estimate.
(ii) Final approach by position-based visual servoing on the fused p at 30 Hz. The speed cap v_max(Z) comes from the measured blur/depth envelope, keeping predicted wrist blur at or below 1 px.
(iii) Vacuum seal and detachment with pressure feedback (MSU-style rotational detachment).
(iv) Skip or abort when the fused covariance or predicted attachment likelihood is poor. MSU's discussion explicitly asks for skipping unfavourable targets.
- Continuous next-target pipeline: while the arm executes phases (ii)-(iv), the global camera keeps refining the remaining fruit using low-A pixels, so the next target is ready when retraction starts. There is no clear-the-view wait. On dual-arm platforms one renderer runs per arm, replacing MSU's early-acceptance logic.
- Blur and depth envelope study (the first experiment): sweep end-effector speed (0.05-0.5 m/s), range (8-60 cm), exposure, and rolling vs global shutter with and without strobe on artificial and real apples. Measure detection recall, picking-point error and depth RMSE. This turns MSU's asserted eye-in-hand degradation into a measured operating envelope, which sets the speed profile in the controller.

**Contributions**
- A closed-loop harvesting system that perceives continuously through its own arm motion. Kinematics-rendered corruption maps let the fixed camera keep tracking while the arm occludes it, which removes the clear-the-view wait. Today's best field system documents arm-induced corruption and works around it by waiting (2606.14089, agri dossier).
- Learned heteroscedastic reliability for both cameras, conditioned on proprioception (arm mask and flow, predicted blur, range). It is trained with self-supervised pairs that the moving arm creates itself. No uncertainty-calibrated, learned hand-off for wrist+static pairs was found; current practice is rule-based switching or implicit attention (robotview dossier: Cuevas-Velasquez 2018; blackberry 6 cm switch).
- Online, drift-aware estimation of hand-eye, global extrinsics and image-joint latency inside the harvest loop. It uses the gripper seen by the fixed camera and the fruit seen by both cameras, evaluated under deliberate mount perturbations. The robotview dossier lists online field calibration as open (AnchorHEC, SyncHeC and MEMS-HEC are offline or once per session). The agri dossier notes that field vibration drift is unquantified.
- The first measured motion-blur and depth-degradation envelope for harvesting wrist cameras as a function of approach speed and range. It answers the fixed-camera argument with data, which the robotview verification notes is currently missing.
- Task-level evidence on an indoor fruiting wall with mocap ground truth, plus a field pilot:
- picking-point error in mm (p50/p95);
- approach and attachment success;
- cycle time and idle-time breakdown;
- re-acquisition latency after arm occlusion;
- success after branch-strike displacement.
All are compared against MSU-style, Detect2Grasp-style and Harvey-style configurations on the same hardware.
- An open 'ArmPass' dataset with synchronised fixed RGB-D, wrist RGB/RGB-D, joint states, calibrations and ground-truth fruit positions, including arm-occlusion and perturbed-calibration episodes, plus re-acquisition and hand-off metrics. No synchronised global+wrist harvesting dataset was found (agri, resources and robotview dossiers), and re-acquisition latency is not standardised (resources dossier).

**Connection to Yin**
- PhysioSplat (Basak & Yin, MICCAI 2026; github.com/hritam-98/physiosplat): its PSGD module splits a rigid tool field from a deformable tissue field so that the tool can be removed and occluded tissue recovered. Idea 1 applies the same decomposition with a stronger prior: the 'tool' is the robot arm, whose pose is known exactly from FK, and the 'tissue' is the deformable canopy. The arm-masked persistent fruit memory is a lightweight, real-time version of this.
- Exo2EgoPolicy (ECCV 2026; github.com/hritam-98/exo2egopolicy): it disentangles hand-object SE(3) pose from unknown exocentric camera extrinsics. Idea 1 is the online robot-side counterpart. The exocentric (fixed) camera's extrinsics and the egocentric (wrist) hand-eye are known up to drift, and that drift is estimated jointly with the target pose in the factor graph.
- Yin & Collins, CVPR 2008, 'Object Tracking and Detection After Occlusion via Numerical Hybrid Local and Global Mode-Seeking', which tracks under large camera motion (per Yin dossier; not independently verified). The arm sweeping through the fixed view is exactly a tracking-through-occlusion and re-detection problem, measured here by the new re-acquisition-latency metric.
- Yin, Kanade & Chen, MedIA 2012 phase-contrast optics restoration (per Yin dossier). Yin's habit of modelling the imaging physics instead of learning it blindly carries over directly: the wrist blur kernel is predicted analytically from kinematics and exposure, and ToF corruption is predicted from the rendered arm depth. Both enter the network as physics priors.
- Yin's label-efficiency line (SemiDAViL CVPR 2025, arXiv 2504.06389; 'Forget More to Learn More', ECCV 2024): the self-supervised arm-pass pairs (clean frame as pseudo-label for the corrupted frame) are a free, domain-specific supervision source in the same spirit.
- NSF NRI smart-factory human-robot collaboration grant (NRI-1830479, confirmed in the acknowledgments of arXiv 1908.07519). A robot arm occluding a fixed workcell camera, plus a wrist camera on the cobot, is the same problem in factory HRC, so the method transfers to Yin's manufacturing collaborators. The surgical analogue (robot arms occluding room cameras, endoscope as eye-in-hand) links to his MICCAI line. An online hand-eye method from surgical scenes (arXiv 2306.02261) shows the problem is recognised there too.
- Lab fit: Hritam Basak, the student behind Yin's grasping, Exo2Ego and PhysioSplat papers, graduated in May 2026 and joined Amazon Robotics. Yin's homepage recruits Fall-2027 PhD students in robotics. A system-level manipulation project with a vision core continues that line, and the Amazon co-authors are a plausible industry link.

**Closest prior work**
- Zhu et al. 2026, A Modular Dual-Arm Apple Harvesting Robot with Enhanced Field Performance (MSU) (https://arxiv.org/abs/2606.14089): It uses one frame-fixed ToF camera and handles arm-induced blur, depth noise, desynchronisation and occlusion by accepting frames only after the arm clears the view (saving ~1 s/cycle over naive waiting), then executes open-loop. It names end-effector-camera visual servoing as future work. We keep its fixed camera, add a wrist camera, and replace waiting with kinematics-gated continuous fusion and closed-loop final-approach correction.
- Koe et al. 2025, Detect2Grasp: Precision Harvesting in Cluttered Environments with Dual Camera Perception (UIUC) (https://arxiv.org/abs/2501.19395): It uses a base D435i on a pan-tilt plus an AKK BA2 RGB camera between the fingers, servoing on the most central detection. Results: 87.5% in the lab, 85.0% in the field, 0% base-only. It has no reliability model, no handling of arm occlusion of the base camera, and no calibration-drift estimation; the authors name approach-phase occlusion as a failure mode. We add proprioception-conditioned fusion and online extrinsics, and use its configuration as a baseline.
- Beldek et al. 2025, Multi-vision-based Picking Point Localisation of Target Fruit for Harvesting Robots (https://arxiv.org/abs/2502.12406): It fuses a fixed and an eye-in-hand D415 per snapshot with AdaBoost (24.02 → 4.40 mm, 77.7 → 88.8%, mocap ground truth). It is static, with no moving-arm corruption, no closed-loop servoing, no drift and no cycle-time study. We adopt its mocap protocol and use it as the static-fusion baseline.
- Zarei, Chhabra, Janabi-Sharifi 2025, Correlation-Aware Dual-View Pose and Velocity Estimation for Dynamic Robotic Manipulation (https://arxiv.org/abs/2510.05536): It runs decentralised adaptive EKFs on Lie groups to fuse eye-in-hand and eye-to-hand RealSense cameras on an xArm for a moving target. Its noise models are not conditioned on self-occlusion or blur, it does not estimate extrinsic drift, and it has no agriculture or task-level harvesting evaluation. We use it as the generic dual-view filter baseline.
- Newbury et al. 2022, Visibility Maximization Controller for Robotic Manipulation (https://arxiv.org/abs/2202.12557): It avoids self-occlusion in eye-to-hand setups by reshaping arm and base motion, and reports a trade-off against task success and efficiency. We leave the arm trajectory task-optimal and let the wrist camera cover what the arm hides. A VMC-style visibility-constrained global-only controller is a baseline.
- Cuevas-Velasquez et al. 2018, Hybrid Multi-camera Visual Servoing to Moving Target (https://arxiv.org/abs/1803.02285): Four eye-to-hand RGB-D cameras plus an arm stereo camera, with a rule-based 'Master' that switches by distance or occlusion. We replace rule switching with learned, calibrated per-observation reliability and continuous fusion, in a harvesting loop.
- Azizkhani et al. 2023, soft-arm blackberry harvester (https://arxiv.org/abs/2303.08947): It switches from eye-to-hand to eye-in-hand plus eye-to-hand at a fixed 6 cm, and notes the gripper hides the berry from the fixed camera. Its sub-mm bench numbers used a MicronTracker. We learn when to trust which view instead of fixing a threshold, and evaluate with field-grade sensors.
- Wang et al. 2026, Active Observation for Robust Visual Servoing in Robotic Manipulation (CASE 2026) (https://arxiv.org/abs/2611.30658): A second arm carries the camera as an active observer (94% vs 64% for a fixed camera). It argues that fixed eye-to-hand cannot recover hidden targets and that eye-in-hand is sensitive to hand-eye calibration. We get recovery from a cheap wrist camera on the working arm and estimate hand-eye drift online instead of adding an arm.
- Hwang et al. 2026 AnchorHEC; Hong 2026 SyncHeC (targetless and spatio-temporal hand-eye calibration) (https://arxiv.org/abs/2611.02884): Both are offline or once-per-session procedures (SyncHeC: https://arxiv.org/abs/2611.02999, ~2.7 ms latency error). We track the same quantities continuously during harvesting from task observations, and use these methods as the offline calibration baselines.
- Li, Qiu, Zhao 2020/ICDL 2021, uncalibrated hybrid visual servoing with eye-in-hand and fixed RGB-D for harvesting (https://arxiv.org/abs/2011.01408): It adapts to unknown intrinsics and extrinsics inside the servo law but does not model arm self-occlusion or blur. It has no learned perception reliability and no cycle-time or occlusion re-acquisition study.

**Risks**
- Wrist lens contamination (juice, dust, leaves) or collisions with the canopy. Mitigations: a compact module recessed behind the cup, a lens hood and an optional air puff. ReliaNet-W learns to flag a soiled lens through low reliability, which hands control back to the global camera. Detect2Grasp showed small in-finger cameras collide less than distal mounts.
- Gains over MSU's early acceptance may be modest in cycle time. The primary claim is therefore accuracy and robustness: occluded-fruit p95 error, branch-strike recovery and drift tolerance. Cycle time is reported as a secondary, honest attribution analysis.
- No mocap. Use ChArUco-surveyed artificial fruit plus a touch probe for ground truth, and treat clean arm-clear frames as relative ground truth, as MSU did with unoccluded observations.
- ToF degradation in sunlight. Prototype indoors, use a sun screen as MSU does, and keep a stereo fallback. Report the lighting conditions explicitly.
- The sim-to-real gap for ToF corruption near the arm. This is why real arm-pass self-supervision is part of the core method rather than an add-on.
- Real-time compute. Rendering the arm mask is cheap, ReliaNets are small crops-in/Gaussian-out networks, and iSAM2 updates incrementally. Budget ≤33 ms per step on a Jetson Orin and profile early.
- Hardware supply (RealSense ownership change). The design is sensor-agnostic, with Orbbec and global-shutter UVC fallbacks.

## [system-first] Glance, Peek, Pick: A Fixed-Camera Fruit Ledger that Spends Wrist-Camera Views for Selective Harvesting of Cluster Crops
For tabletop strawberries and cherry-tomato trusses, a fixed camera keeps a persistent per-fruit ledger across picks: ID, ripeness, 6D pose, peduncle visibility and uncertainty. At each step a planner decides whether to pick a fruit, peek at it from a wrist-camera viewpoint along the approach, defer it, or abstain. Both peeks and picks are treated as de-occluding actions, scored by a generative belief anchored on the fixed view. Every wrist view and every pick outcome is written back to the ledger.

**Problem.** In cluster crops the bottleneck is less 'how accurately can I localise one fruit' than four related questions:
- Which fruit should I pick next?
- Can I actually see its peduncle or cut point?
- Am I still approaching the same fruit when its look-alike neighbours crowd the wrist view?
- What changed after the last pick?

The evidence:
- A single global snapshot sees only part of the crop. CLASP (2609.18051) found only 40.3% (29/72) of blueberry clusters in its global camera's view. Cañadas-Aránega 2026 (2609.18738) states fixed sensors miss tomatoes hidden behind the visible cluster surface.
- Occlusion collapses success: 92.59% to 22.22% from zero to high occlusion in GDA-YOLO11 (2602.23953), and amodal masks recover only about 3.5 points.
- Static plans go stale because each pick moves the neighbours. Seol 2026 (2611.07293) plans a GA harvest order from global-camera positions and only uses the end-effector camera for close observation (70.7% target-approach success). HarvestPoint-ACT (2608.18446, wrist-only) re-detects and reranks after every attempt, falls back to a stale base-frame estimate when the target leaves view, and reaches 75% under heavy occlusion. Harvey (1810.11920) spends arm time on a long-range wrist scan (detection stage 4.3 s of a 36.9 s cycle) and cannot watch the plant while working.
- Active perception exists, but only for one target at a time with a single moving camera:
  - agricultural NBV: Burusa et al., Cañadas-Aránega et al., RH-NBV 2610.19082;
  - generic generative-prior NBV for grasping: Multi-View Picking 1809.08564, ATAP 2609.23504, VISO-Grasp 2503.12609.
  None of these use a static camera's memory of the whole plant, and none prices views against harvest throughput.

Documented gaps from the dossiers:
- The agri dossier found no work that uses a static global camera to guide the wrist camera's next-best view, and no dedicated global-to-wrist fruit hand-off method.
- The scenarios and resources dossiers found no synchronised global+wrist harvesting dataset with cross-view IDs and outcomes.
- My own arXiv searches for pick ordering under occlusion found ordering and scheduling work (Seol 2026; 2505.10028) and occluder pushing (I-ProMP 2004.12916; VGPA 2607.13799), but no information-aware ordering driven by a global-plus-wrist belief.

**Why multi-camera.** Wrist-only and global-only each fail at a different time scale.

(1) Global-only fails on cluster crops:
- 40.3% cluster visibility (CLASP).
- Kiwifruit stereo-per-arm: 24.5% of fruit left on the vine, with clustered fruit invisible (agri dossier, Zenodo poster).
- Occlusion success curve 92.59% → 22.22% (GDA-YOLO11).
- Base-camera-only reaching: 0% success and 6.8 cm error in Detect2Grasp.

(2) Wrist-only loses plant-level memory:
- HarvestPoint-ACT must re-detect and rerank after every attempt. Its wrist-RGB baselines lacked a distance cue, and a more salient neighbouring fruit could capture the policy.
- Harvey's overview requires a separate long-range arm pose (4.3 ± 1.2 s detection stage).

(3) Combining both helps:
- CLASP grasped 23/25 clusters (92%) with eye-to-hand detection plus eye-in-hand refinement and verification.
- Detect2Grasp: 85.0% in high tunnels vs 0% base-only.
- MAAP (2609.21929, generic manipulation): fixed camera 56.5% → 62.5% with one active wrist view → 70.0% with all wrist views in simulation; on a real robot 14/20 vs 0/20 for fixed-view ACT.
- Within-camera fruit tracking alone is weak: MinkSORT HOTA 44.77; WUR multi-view tomato tracking accuracy up to 71.47% with a single arm camera. A fixed camera's continuous coverage is the natural anchor for identity.

The fixed camera is the memory and planner, observing concurrently and for free while the arm works. The wrist camera is the only sensor that can see behind the visible cluster surface and resolve peduncles at close range.

**Key insight.** In cluster crops, looking and picking draw on the same arm-time budget, and picking is itself a perception action: removing fruit A reveals fruit B.

A fixed camera with persistent memory turns harvesting into a sequential decision over the whole plant. At each step, choose the action (pick i / peek at i from view v / defer i / abstain) that maximises expected harvested fruit per second, net of damage risk.

The expectations come from a generative belief with Yin's 'fixed reality vs diffused possibility' split:
- The deterministic latent is anchored by everything the fixed camera has seen.
- The stochastic latent holds what is still unseen (hidden peduncle, hidden neighbour, back-side shape). It is exactly what wrist views and picks resolve.

The spread of samples drawn from that stochastic latent gives a value of information for each candidate wrist view and for each candidate pick order. Those wrist views and pick outcomes are written back to the fixed camera's ledger, so the global↔wrist loop closes across picks, not just within one approach.

**Method components**
- Camera roles and rig:
- Global: a fixed RGB-D or stereo camera (D435i / Gemini 336 / ZED-class) facing a tabletop strawberry gutter segment or a cherry-tomato truss row at 0.6-1.0 m. An optional second fixed camera on the other side is used only for ablation.
- Wrist: a D405-class short-range RGB-D on the gripper. Optionally an in-gripper micro-camera for detachment and identity verification (Sun 2026 style).
- Joint states at ≥100 Hz; frames hardware-triggered or timestamped. LeRobotDataset format with standardised camera names (resources dossier).
- Fruit ledger (fixed-camera memory). Each fruit entry holds:
- ID;
- 3D centroid and 6D pose from keypoints (FieldStraw6D-type labels);
- ripeness class;
- pedicel or peduncle keypoint and its visibility;
- an occluder set (which fruit or leaves block it, from which direction);
- per-attribute uncertainty;
- last-seen time and which camera saw it.
It is built from SAM 2/SAM 3 or YOLO-seg detections, lifted to 3D, and associated with 3D Hungarian matching on Mahalanobis distance plus learned re-ID descriptors (Fusaro 2411.07799 style). Lineage events (revealed, picked, dropped, displaced) are modelled like cell-lineage tracking with global data association.
- Kinematic-prior global→wrist hand-off:
- Ledger entries are projected into the wrist image through FK·X with propagated covariance ellipses.
- Wrist detections are assigned to ledger IDs with a Sinkhorn/Hungarian cost combining: the Mahalanobis term; a DINOv2 appearance term; and a 'constellation' term that compares each candidate's relative layout of neighbours across views.
- The module outputs a hand-off confidence and a wrong-fruit risk flag when look-alike neighbours are within the ellipse.
- Generative belief (CV core, extending SplitDiffGrasp / 'Fixed Reality, Diffused Possibility', ECCV 2026). Encoder: the paper's MultiViewEncoder, a masked point transformer pretrained with cross-view contrastive alignment over K depth views. Here K is the fixed view plus wrist views of the same cluster, taken from Helios synthetic renders.
- The deterministic latent aggregates all accumulated observations of the target and its neighbours.
- The global and local conditional diffusion stages sample S hypotheses of completed fruit geometry, pedicel location and cut-point/grasp field (Harmonic Grasp Field).
- Target uncertainty U_i is the sample dispersion of the cut point plus a lower confidence bound on grasp quality, in the spirit of UNCLE-Grasp's across-completion feasibility.
- The original paper infers from a single point cloud; we extend inference to sequential multi-view evidence.
- Value-of-view and value-of-pick predictor (amortised).
- Candidate wrist poses v are sampled on feasible approach corridors (IK plus the ledger's free space), so every peek is also progress toward the reach.
- A small network predicts the expected reduction ΔU_i(v) for the target and the spillover ΔU_j for neighbours. It is trained in simulation by actually rendering v, re-running the belief and regressing the realised reduction, with Rossi-style occlusion features from the ledger's occluder graph.
- The same network predicts how picking fruit k would change the visibility of each remaining fruit j: 'pick as de-occlusion'.
- Planner: receding horizon of 1-3 steps over the actions {pick(i), peek(i,v), defer(i), abstain(i)}.
- Reward: p_success(U_i, pedicel visibility) × value − damage risk − λ·arm time.
- p_success is a calibrated logistic model fitted on logged attempts.
- It is solved by beam search over the ledger every time the arm starts a motion.
- When information is cheap or irrelevant it reduces to Seol-style ordering, so the system degrades gracefully. λ is swept to trace a throughput-vs-completeness Pareto front.
- Execution and write-back.
- Approach: wrist servoing on the hand-off ID.
- Grasp and detachment: crop-appropriate gripper, scissor for strawberry pedicels or a two-jaw gripper for cherry tomatoes.
- Post-pick: the in-gripper or wrist camera verifies that the detached fruit matches the target ID, and differencing the fixed camera's views before and after the pick updates neighbour poses and spawns new IDs for revealed fruit.
- The fixed camera re-scores the ledger concurrently while the arm moves (pipelining). This avoids the separate overview motion that Harvey's wrist camera needs.
- Data and label efficiency.
- Synthetic data: Helios buildStrawberryPlant / buildCherryTomatoPlant through AgML's HeliosDataGenerator, rendering a fixed view plus wrist approach trajectories with perfect instance IDs. Synthetic training lifted MOT-DETR's HOTA from 13.05 to 59.63.
- Real data: an indoor rig with artificial and potted strawberries and cherry tomatoes.
- Labels: propagated through 3DGS (105 manual labels became 28,191 in the agri dossier).
- Cross-view consistency between the fixed and wrist views of the same ledger ID gives free pseudo-labels for semi-supervised detector adaptation (Yin's SemiDAViL line).

**Contributions**
- A selective-harvesting system in which a fixed camera's persistent multi-fruit ledger directs the wrist camera's views and the order of picks. Wrist observations and pick outcomes are written back, closing the global↔wrist loop across picks. Gap per the agri dossier: no static camera guides the wrist camera's next-best view, and existing hybrids re-detect, freeze global coordinates (Seol 2026) or keep stale estimates (HarvestPoint-ACT).
- Information-aware pick ordering in which both peeks and picks are de-occluding actions. It is scored by a generative belief with a deterministic part anchored on the global view and a stochastic part resolved by wrist views, extending Yin's SplitDiffGrasp from single-shot grasping to multi-step, multi-target decisions. Single-target NBV with generative priors exists (ATAP, MVP, VISO-Grasp); the multi-pick, throughput-priced version for harvesting is not in the dossiers or my arXiv searches.
- Kinematic-prior identity hand-off from the global ledger to the wrist view among look-alike neighbours, with measured hand-off success and wrong-fruit rate. The agri and scenarios dossiers found no dedicated method for this.
- New task-level metrics:
- harvest completeness per plant (ripe fruit picked / ripe fruit present);
- wrong-target rate;
- hand-off success;
- ledger staleness;
- re-acquisition latency;
- time per harvested fruit.
The resources dossier notes that hand-off and re-acquisition metrics are not standardised.
- An open 'LedgerPick' benchmark of synchronised fixed, wrist and optional in-gripper streams for strawberry and cherry-tomato picking. It includes cross-view fruit IDs, lineage events, ground-truth cut points and attempt outcomes, plus the Helios paired-view generator. The agri, resources and scenarios dossiers found no such dataset.

**Connection to Yin**
- 'Fixed Reality, Diffused Possibility' (Basak & Yin, ECCV 2026; code github.com/hritam-98/SplitDiffGrasp): the core belief model is this paper's split of a deterministic latent from an RGB-conditioned stochastic latent, with its Harmonic Grasp Field. Its MultiViewEncoder is already pretrained with cross-view contrastive alignment over K=4 depth views, but inference uses one observed point cloud. Idea 2 makes K the fixed plus wrist views and uses the dispersion of stochastic samples as the value-of-information signal that schedules wrist peeks and picks.
- Bise, Yin & Kanade, 'Reliable Cell Tracking by Global Data Association', ISBI 2011 (per Yin dossier; not independently verified), plus the Sci Data 2018 cell-tracking dataset. The fruit ledger is cell-lineage tracking on a plant: many look-alike instances, appearance and disappearance events (revealed after a neighbour is picked, removed by harvest, dropped), and global association across cameras and time.
- ViSPLA (Basak & Yin, NeurIPS 2025; github.com/hritam-98/VisPLA), language-guided 3D affordance segmentation on point clouds. It can provide the pedicel cut-point affordance on the fused cloud, prompted as 'cut point of the ripe strawberry'.
- CCDNet (Liao & Yin, arXiv 2603.29228), detecting camouflaged small targets among distractors. It maps directly onto green and unripe look-alikes and the wrong-fruit risk in hand-off.
- SemiDAViL (CVPR 2025, arXiv 2504.06389) and Yin's semi-supervised and domain-adaptation line: cross-view consistency of a ledger ID across the fixed and wrist views gives free pseudo-labels for adapting detectors across cultivars, greenhouses and seasons.
- The AI3 'Curiosity-Driven Autonomous Microscope' seed grant (Yin co-PI, 2026, per Yin dossier). The wrist camera here is a curiosity-driven microscope steered by a global map, the same active-perception logic in a different instrument, which gives a natural cross-domain story.
- Exo2EgoPolicy (ECCV 2026): fixed (exocentric) to wrist (egocentric) correspondence under a viewpoint change. Idea 2 uses known kinematics as the geometric prior where Exo2Ego had to infer extrinsics. Lab fit: Basak (grasping and Exo2Ego) left for Amazon Robotics in May 2026, and Yin recruits Fall-2027 robotics PhD students, so this continues his grasping line on a new testbed.

**Closest prior work**
- Xia et al. 2026, CLASP blueberry cluster-level selective picking robot (https://arxiv.org/abs/2609.18051): A ZED 2 eye-to-hand camera handles cluster detection and target selection; a D435 eye-in-hand camera handles local refinement, orientation and harvest verification (92%; only 40.3% of clusters globally visible). It is a fixed pipeline per cluster. It has no persistent multi-fruit ledger across picks, no information-aware choice of wrist views, and no pick ordering for de-occlusion.
- Seol, Pak, Son 2026, GA-based harvest ordering in high-density fruit-vegetable environments (https://arxiv.org/abs/2611.07293): The global RGB-D camera provides 3D positions for a genetic-algorithm order; the end-effector camera gives close-range observation; dynamic waypoints give 70.7% approach success. The order ignores uncertainty and visibility, is not updated from wrist evidence, and treats no pick as a de-occluding action. We use it as the ordering baseline.
- Hu et al. 2026, HarvestPoint-ACT (https://arxiv.org/abs/2608.18446): Wrist-only D405 with explicit target selection. It reranks after each attempt by re-detecting, keeps a stale base-frame harvest point when the target is lost, and achieves 88% overall and 75% under heavy occlusion. It has no global camera memory or active views. It serves as the wrist-only learned baseline and as a possible low-level policy under our planner.
- Lehnert et al. 2018, Harvey sweet-pepper harvester (https://arxiv.org/abs/1810.11920): A single eye-in-hand SR300 moves to a long-range view, then a close-range view (76.5% in a modified scenario; detection stage 4.3 s of a 36.9 s cycle). Overview and close-up are serialised on one camera, and there is no memory across picks. We run it as a same-hardware baseline.
- Mansour et al. 2026, UNCLE-Grasp: uncertainty-aware grasping of leaf-occluded strawberries (https://arxiv.org/abs/2601.14492): It aggregates force-closure across Monte Carlo dropout shape completions into an attempt-or-abstain decision (0.800 vs 0.483 attempted-grasp success at ~87% occlusion, at a lower attempt rate). It uses a single view and has no 'look again' action, global memory or multi-fruit ordering. We add peek and defer, and price them in arm time.
- Cui et al. 2026, Imagine then Verify (ATAP): affordance-targeted active perception for task-oriented grasping (https://arxiv.org/abs/2609.23504): It uses a generative shape prior plus an uncertainty-aware NBV planner to verify a hidden affordance (>57% fewer NBV steps). It handles one object at a time in tabletop clutter and has no static-camera memory, no multi-target sequencing and no 'pick reveals neighbour' effect. Its view-selection objective is a component-level baseline for our value-of-view predictor.
- Morrison, Corke, Leitner 2019, Multi-View Picking: next-best-view reaching for grasping in clutter (https://arxiv.org/abs/1809.08564): It couples wrist viewpoint choice with reaching from a distribution of grasp estimates (80%, +12% over a single view). It uses a wrist camera only and treats one grasp at a time. We add a fixed-camera ledger, multi-fruit planning and write-back.
- Cañadas-Aránega et al. 2026, active perception for tomatoes hidden within clusters (https://arxiv.org/abs/2609.18738): Eye-in-hand NBV plus clustering recovers hidden tomatoes (precision >90%, recall 82.8%, RMSE 4.2 mm, in simulation). It is mapping-oriented, has no global camera guidance, and runs no pick loop that updates the map after harvesting.
- Lenz et al. 2024, HortiBot (IROS 2024) (https://arxiv.org/abs/2403.15306): A dedicated third observer arm with a ZED2i and a D405 performs online data association for sweet peppers. It needs an extra arm; we use a fixed camera plus the working arm's wrist camera and explicitly price wrist views in harvest time.
- Chen et al. 2026, MAAP: Multi-Agent Active Perception for Collaborative Manipulation (https://arxiv.org/abs/2609.21929): It shows wrist cameras on working arms can act as active viewpoints (56.5% fixed → 70.0% all wrist views in simulation; 14/20 vs 0/20 real). It is generic imitation learning with no persistent object ledger, identity hand-off or agricultural evaluation.
- Rapado-Rincón, van Henten, Kootstra 2022/2023, multi-view perception and 3D MOT of all fruits on greenhouse tomato plants (https://arxiv.org/abs/2211.02760): It builds a fruit world model from an eye-in-hand L515 only (count error ≤5.08%, tracking accuracy up to 71.47%) for mapping, not for a pick loop. It has no fixed camera and no ledger updates driven by harvesting.

**Risks**
- The diffusion belief may be too slow for an in-loop planner. Mitigations: amortise with the value-of-view regressor, distil to a few-step sampler, cache deterministic latents per fruit, and run the belief asynchronously while the arm moves.
- Peeks may cost more arm time than they return. The planner includes λ·time, and with peeks disabled it reduces to the ordering baselines. We report the full Pareto front, so a null result is still informative about when the wrist camera's views pay off.
- Potted plants are not representative of field conditions. Use real potted cultivars and Helios variety, then in-season field days. Report indoor and field results separately.
- Strawberries bruise, and tomatoes drop when neighbours are picked. Use pedicel-cutting grippers, add the collateral-damage term to the reward, and log neighbour displacement through ledger differencing.
- Identity errors among look-alikes. The constellation cost and the in-gripper verification catch wrong picks, and the wrong-target rate is a headline metric.
- Limited real labels. Use Helios synthetic pretraining (MOT-DETR evidence: HOTA 13 → 60), 3DGS label propagation, and cross-view consistency pseudo-labels.
- Overlap with a concurrent method-first proposal on cross-view association. Here hand-off is one component; the contribution is the closed-loop planner, write-back and task-level metrics.

## [feasibility-first] Don't Pick the Twin: Kinematics-Linked Identity Handoff from a Global Camera to a Wrist Camera
A static RGB-D camera keeps a persistent 3D map of look-alike fruit. As the arm approaches, an optimal-transport matcher conditioned on the arm's kinematics and its uncertainty hands the chosen fruit's identity to the wrist camera, and re-acquires it after leaves or the arm block the view. The work ships with a synchronized global+wrist fruit-tracking benchmark (none was found in the dossiers) and two new metrics: Handoff Success and Re-acquisition Latency.

**Problem.** Harvesting systems that pair a global camera with a wrist camera are converging (Detect2Grasp, CLASP, Beldek 2025, Seol 2026). None of them keeps the identity of the fruit chosen in the global view once the wrist camera takes over. Current practice takes one of four routes:
- Re-detect in the wrist view and servo on the most central detection (Detect2Grasp).
- Keep using the global coordinates (Seol 2026).
- Match by IoU after an extrinsic transform, which only works between two FIXED cameras (Zhang, IROS 2022).
- Keep a stale base-frame estimate and abort if the target stays lost (HarvestPoint-ACT).

With dense look-alike fruit, the wrist camera can lock onto a neighbour (the 'wrong twin'). HarvestPoint-ACT reports that a more salient neighbouring fruit, or the target leaving the wrist view, makes wrist-only policies drift or stall. Detect2Grasp names approach-phase occlusion as a prominent failure mode.

The gap, grounded in the dossiers:
- Agri dossier: the search for prior work on global-to-wrist handoff 'found no dedicated paper'.
- Agri, robotview and resources dossiers: no public dataset has synchronized static and wrist streams with joint states, calibration and cross-view fruit IDs.
- Resources dossier: 're-acquisition time after occlusion and global-to-wrist handoff accuracy are not standardized anywhere'.

Research question: how should a static camera and a moving camera linked to it by the robot's kinematics share the identities of many near-identical instances under occlusion, motion, and imperfect calibration and latency?

**Why multi-camera.** Each camera fails exactly where the other succeeds, and the dossiers put numbers on it.

(1) The global camera alone cannot finish the pick:
- Detect2Grasp: reaching with the base camera alone gave 0% success (n=15) with 6.8 cm error. Adding a small RGB camera between the fingers gave 87.5% in the lab (n=40) and 85.0% in a high tunnel (n=20, 10.98 s).
- Beldek 2025, fusing a fixed and a wrist camera: picking-point error fell from 24.02 to 4.40 mm and success rose from 77.7% to 88.8% (motion-capture ground truth).
- RGB-D fruit-centre RMSE rises from 3.13 mm at 30 cm to 24.72 mm at 150 cm (Liu 2025, cited in CLASP). Final localization therefore belongs to a close-range wrist sensor.
- The global view is blocked by the robot's own arm. MSU 2026 reports motion blur, ToF noise and RGB-D desynchronization, and spends about 1 s per cycle waiting for the arm to clear.
- The global camera saw only 40.3% (29/72) of blueberry clusters (CLASP).
- MSU 2025 field failures were mostly perception: occlusion 207, cluster 159, exposure 101, versus 80 vacuum failures.

(2) The wrist camera alone loses context:
- HarvestPoint-ACT (wrist D405) loses the target when it leaves the view or a more salient neighbour appears; wrist RGB gives no distance cue.
- Hsu et al. (ICLR 2022) show a third-person view is needed when the hand view sees too little.

(3) Association is the bottleneck:
- Fruit MOT is weak even with one camera: MinkSORT HOTA 44.77 / AssA 35.55; WUR tracking accuracy at most 71.47%.
- Ego-exo correspondence state of the art reaches only 49.7/55.2 (DOMR) to 67.7/68.0 IoU (VGGT-Segmentor), and none of these methods uses kinematics.
- A robot alone knows T_global<-wrist(t) up to calibration and latency error. Per the robotview dossier, MTMC, ego-exo and drone tracking have no such geometric link.

MSU 2026 itself says that 'mounting a camera on or near the end-effector would enable visual servoing during the final approach', and lists close-range visual servoing as future work.

**Key insight.** Cross-view handoff on a robot is not ego-exo re-identification. It is tracking with a known but noisy moving camera:

T_g<-w(t) = T_g<-base · FK(q_{t-δ}) · X

where q is the joint configuration, δ the image-to-joint latency, and X the hand-eye transform.

Propagating the uncertainty of X, the encoders and δ into a per-fruit 2D/3D prior turns an ambiguous appearance-matching problem among look-alike 'twins' into a well-posed optimal-transport problem. Two cues then only need to break the remaining ambiguity:
- Appearance.
- The fruit's 'constellation': the relative 3D layout of its neighbours. It survives the roughly 5-10x linear scale change between a 0.8 m global view and an 8-15 cm wrist view.

The same machinery gives re-acquisition almost for free. When the wrist loses the target, the global camera keeps the track alive (whenever the rendered arm mask says the target is visible), and the propagated prior predicts where the target will reappear.

**Method components**
- Camera roles.
- GLOBAL: a static RGB-D camera (RealSense D435i or Orbbec Gemini 336) on a tripod 0.6-0.9 m from the plant, seeing the whole plant and the arm. It owns the persistent 3D fruit map, target selection, and watching the arm.
- WRIST: a RealSense D405 (close-range RGB-D) or a 32x32 UVC RGB module (like Detect2Grasp's finger camera) on the official SO-101 mount. It owns final-approach localization below 30 cm.
- Joint encoders: the 'third sensor' that links the two cameras.
- Synchronization and calibration.
- Timestamp both camera streams and the joint states (at least 50 Hz) on the host clock.
- Calibrate GLOBAL-to-base with a ChArUco board (OpenCV/Kalibr), and the wrist hand-eye X with easy_handeye2 (Tsai-Lenz/Park).
- Markerless options: EasyHeC++, or HECK (arXiv 2611.41721, which needs only depth, joint states and the robot model).
- Estimate the per-camera image-to-joint latency δ during a 10 s wiggle by maximizing reprojection agreement of a ChArUco board on the gripper (SyncHeC-inspired; SyncHeC's reference latency was about 87 ms).
- Bootstrap the residuals to obtain Σ_X and σ_δ.
- Global persistent map.
- A YOLO-seg detector (fine-tuned on Laboro Tomato or GHAI strawberry, Helios renders, and 50 rig frames) feeds SAM 2 masks. Each mask becomes a 3D centroid and extent from the global depth, and track k is a Gaussian N(μ_k, Σ_k(z)) whose depth-noise model is fitted on the rig.
- Robot self-mask: render the URDF at q_t (pyrender or nvdiffrast) into the GLOBAL image. Tracks under the mask are set to 'occluded-by-arm' and kept rather than deleted. This answers MSU's arm-induced occlusion and removes the wait for the arm to clear the view.
- Kinematic projection prior.
- Project every track into each wrist frame using T_g<-w(t).
- Propagate the projected covariance to first order:
Σ_proj = J_μ Σ_k J_μ^T + J_q Σ_q J_q^T + J_X Σ_X J_X^T + σ_δ^2 (J_t v_ee)(J_t v_ee)^T
- This yields, per track, a 2D ellipse, a predicted depth, and a probability of being in the frustum and not occluded by the arm.
- Wrist observations.
- The same detector, plus SAM 2 video memory in the wrist stream.
- D405 depth gives base-frame 3D points; with a UVC camera, use triangulation over consecutive wrist frames from FK poses instead.
- Appearance: a DINOv2 mask-pooled embedding (O-MaMa style).
- A Laplacian-variance blur score down-weights frames during fast motion, which answers the motion-blur objection.
- Constellation descriptor.
- For each track or detection, take the relative 3D offsets to its k=6 nearest fruit in the base frame and encode them with a small set-transformer.
- The descriptor is invariant to the far/near scale change and robust to identical appearance. It follows Matos et al. 2026's fruit constellations, used here online and across views.
- HandoffNet (the core learned module).
- A 3-layer transformer with cross-attention between M projected-track tokens and N wrist-detection tokens.
- Each token holds the Mahalanobis residual under Σ_proj, the depth residual, the DINOv2 embedding, the constellation embedding, and visibility and blur flags.
- A score matrix with a dustbin row and column (for 'not visible' and 'new/false positive') goes through 50 iterations of log-domain Sinkhorn (SuperGlue style) to give the assignment.
- Loss: L = L_assign (NLL of the ground-truth assignment, including the dustbin) + 0.5 · L_InfoNCE + 0.1 · L_GaussNLL.
- In L_InfoNCE, positives are the same fruit across views and time; hard negatives are the k nearest neighbouring 'twins' (AMiF-style hard mining).
- L_GaussNLL trains the predicted residual covariance so the uncertainty is calibrated.
- Training: about 2k Helios paired sequences with injected calibration and latency noise, then fine-tuning on 30% of the real sequences.
- Target filter and re-acquisition.
- The target state in the base frame is an information-filter fusion: the wrist dominates at close range, the global camera elsewhere.
- When the wrist loses the target (leaf occlusion, leaving the field of view, or blur), the GLOBAL camera keeps updating it whenever the arm mask allows.
- On reappearance, HandoffNet re-identifies the target using the prior; this is what the Re-acquisition Latency metric measures.
- Offline evaluation adds sliding-window min-cost-flow tracklet stitching across both views, in the spirit of global data association.
- Closed-loop demo.
- Position-based servoing on the fused target estimate, using SO-101 inverse kinematics from its URDF, stopping 1 cm from the fruit.
- Each method is compared on 'touched the correct fruit' success and approach time.

**Contributions**
- HandoffBench-Fruit. The dossiers' searches (agri, robotview, resources) found no public dataset like it. It contains:
- Synchronized global RGB-D and wrist RGB-D/RGB streams with joint states.
- Hand-eye and extrinsic calibration, plus per-session latency estimates.
- Surveyed 3D fruit positions and cross-view fruit IDs.
- Labelled handoff and occlusion events.
Size: about 240 real approach sequences (roughly 72k frames per camera) plus about 2k Helios synthetic sequences, released in LeRobotDataset and TrackEval formats.
- New metrics with an open-source TrackEval extension:
- Handoff Success (HS@1 and HS@k).
- Re-acquisition Latency (RAL): median, P90, and failure rate.
- Wrong-Twin Rate (WTR).
The resources dossier found that neither handoff nor re-acquisition is measured in current harvest papers, which report only success rates.
- HandoffNet: kinematics-conditioned, uncertainty-propagated optimal-transport association with constellation descriptors and arm-self-occlusion gating. It is robust to hand-eye error, encoder error and latency, and runs per frame on a single GPU.
- An empirical map of the regimes:
- When a wrist camera alone is enough (sparse fruit, no occlusion) and when global context pays off (dense look-alike fruit, leaf or arm occlusion).
- How much calibration and latency error each strategy tolerates.
- Closed-loop 'reach the right fruit' results on a rig costing under $1.5k.

**Connection to Yin**
- Bise, Yin and Kanade, 'Reliable Cell Tracking by Global Data Association' (ISBI 2011). Its tracklet linking by global LP association becomes our sliding-window cross-view tracklet stitching. Pitch line: 'fruit handoff is cell tracking with a moving microscope.' The paper is listed in the dossier but its host was unreachable, so recheck the citation.
- Yin and Collins (CVPR 2008), tracking and re-detection after occlusion under large airborne camera motion. Re-acquisition Latency and the occlusion-aware target filter are the same problem on a robot wrist; RAL makes his old failure mode a metric.
- Exo2EgoPolicy: Pose-Aligned Cross-View Policy Learning (ECCV 2026; github.com/hritam-98/exo2egopolicy) translates exocentric to egocentric for ONE hand-object pair under UNKNOWN extrinsics. HandoffNet is the robot-side, many-object counterpart: extrinsics are KNOWN BUT NOISY (FK, hand-eye, latency), and identity must be preserved. This carries his exo-ego line from humanoid policy into perception and tracking.
- Fixed Reality, Diffused Possibility (ECCV 2026; github.com/hritam-98/SplitDiffGrasp). Its MultiViewEncoder is pretrained with a cross-view contrastive loss L_align over K=4 depth views; we reuse the idea with real global/wrist positives for HandoffNet's embedding. The handed-off target's fused global+wrist point cloud is exactly the 'one observed point cloud plus RGB context' SplitDiffGrasp takes at inference. The natural follow-up is uncertainty-aware grasping of the CORRECT fruit.
- AMiF (Zou and Yin, CVPR 2025, arXiv 2510.08791): contrastive and optimal-transport alignment with hard-negative mining. It maps directly onto our Sinkhorn matcher with neighbouring twins as hard negatives.
- CCDNet (Liao and Yin 2026, arXiv 2603.29228) detects camouflaged small targets among distractors. Look-alike neighbouring fruit are distractors, and the Wrong-Twin Rate makes that failure measurable.
- NSF NRI smart-factory HRC project (NRI-1830479). Its posters cite 'limited one-to-one sensing'; the two-camera (top plus side) assembly recognizer is also in the dossier but unverified. The same kinematics-linked handoff applies to a static work-cell camera plus a robot wrist camera picking look-alike parts, which gives a ready transfer for grant text.
- NSF RI: Small 'Shape Configuration Learning' (with Haibin Ling, 2024-2027). The fruit-constellation descriptor is the configuration of a sparse set of 3D points, a possible bridge to that grant (confirm scope with Yin).
- Sci Data 2018 phase-contrast cell-tracking dataset. Yin builds and values tracking benchmarks, and HandoffBench follows that tradition.

**Closest prior work**
- Detect2Grasp: Precision Harvesting in Cluttered Environments (Koe et al. 2025) (https://arxiv.org/abs/2501.19395): Global D435i on a pan-tilt plus a small AKK BA2 RGB camera between the fingers, on a Lite 6 arm. The wrist stage re-detects and servos on the most central detection, with no identity handoff and no handoff metric. The authors name approach-phase occlusion as a failure mode and suggest multiple perspectives as future work, which is the gap we target.
- HarvestPoint-ACT (Hu et al. 2026) (https://arxiv.org/abs/2608.18446): Wrist-only D405 ACT policy. When the target is undetected it keeps the last harvest point in the base frame as 'stale' and aborts if the loss persists. There is no global camera to keep the target alive or re-identify it, and no cross-view identity.
- Seol, Pak, Son 2026: ordering optimization with a global plus end-effector camera (https://arxiv.org/abs/2611.07293): Fixed global RGB-D plus an end-effector camera. Global coordinates are kept for planning; there is no re-association of fruit between the cameras (agri dossier).
- Zhang et al., IROS 2022 (MSU), dual-camera apple detection fusion (https://arxiv.org/abs/2203.00582): Two FIXED platform cameras fused by an extrinsic transform plus IoU and fuzzy logic. No moving camera, no time-varying kinematic pose, and no tracking through the approach.
- Hybrid Multi-camera Visual Servoing to Moving Target (Cuevas-Velasquez et al., IROS 2018) (https://arxiv.org/abs/1803.02285): Four eye-to-hand RGB-D cameras plus an eye-in-hand stereo camera, with rule-based switching by robot-target distance for ONE target. No identity handling for many instances and no learned or uncertainty-aware association.
- A Modular Dual-Arm Apple Harvesting Robot (Zhu et al., MSU 2026) (https://arxiv.org/abs/2606.14089): One frame-fixed ToF camera, chosen to avoid eye-in-hand blur and depth degradation. It documents arm-induced occlusion of that camera and names end-effector visual servoing as future work. Our project is that extension plus the missing identity handoff.
- Rapado-Rincón et al. multi-view 3D tomato MOT, and MinkSORT (WUR) (https://arxiv.org/abs/2307.05219): 3D MOT with a SINGLE arm-mounted camera and no static camera (HOTA about 44.8; https://arxiv.org/abs/2211.02760 for the base system). They are our wrist-only baseline family.
- Horticultural Temporal Fruit Monitoring via 3D Instance Segmentation and Re-Identification (Fusaro et al., COMPAG 2026) (https://arxiv.org/abs/2411.07799): Learned 3D fruit descriptors for re-identification ACROSS TIME in point clouds. It has no kinematic prior and does not match between simultaneous far and near cameras.
- How to rewrite the stars: constellations of fruits (Matos et al. 2026) (https://arxiv.org/abs/2602.04722): Constellation descriptors match fruit across videos and dates offline. We use constellations online, inside a kinematic prior, across two cameras with very different scales.
- Ego-exo object correspondence: O-MaMa / CCMP / V2-SAM (https://arxiv.org/abs/2602.18996): Appearance-based or learned cross-view mask matching on Ego-Exo4D and HANDAL-X (O-MaMa https://arxiv.org/abs/2506.06026; V2-SAM https://arxiv.org/abs/2511.20886). Each handles a single query object, uses no robot kinematics, and does not track many identical instances over time. We include them as zero-shot baselines.
- MVTracker: Multi-View 3D Point Tracking (ICCV 2025) (https://arxiv.org/abs/2508.21060): Requires known poses from STATIC rigs and was trained on static Kubric rigs. It is untested with a kinematically posed moving wrist camera, and it tracks points rather than identities of object instances.
- Active Observation for Robust Visual Servoing (CASE 2026) (https://arxiv.org/abs/2611.30658): A SECOND arm carries an observer RGB-D camera to recover the target-gripper view (94% versus 64% for a fixed camera), for a single target. It needs a dual-arm platform; we use a cheap static camera plus identity reasoning over many look-alike targets.

**Risks**
- Novelty check (arXiv, 12 Dec 2026). Queries: 'eye-to-hand eye-in-hand', 'eye-in-hand eye-to-hand fruit', 'cross-view fruit association', 'harvesting robot global camera local camera', 'egocentric exocentric object correspondence robot', 'cross-view association robot kinematics', 're-acquisition wrist camera', 'HANDAL-X'.
Closest hits: Detect2Grasp, CLASP, Seol 2026, the ego-exo correspondence papers (ObjectRelator, CCMP, V2-SAM), and calibration papers (AnchorHEC, SyncHeC, HECK 2611.41721). None performs kinematics-conditioned identity handoff of look-alike instances. Mitigation: re-run the search monthly and keep the ego-exo methods as baselines.
- SO-101 forward-kinematics error or backlash may be large. Measure it with a ChArUco board on the gripper and feed it into Σ_q (which is itself part of the story); fall back to Tier 2 (Lite 6, as used by Detect2Grasp).
- MOT-DETR found trackers resilient to moderate pose noise (a non-significant HOTA drop on real data). The benefit of propagated uncertainty must therefore be shown at MEASURED low-cost-arm error and latency levels. If geometry-only already works there, the paper's emphasis shifts to the dense-twin, occlusion and latency regimes and to re-acquisition.
- Software synchronization jitter (LeRobot reads cameras asynchronously): timestamp every frame, estimate δ, and report HS and RAL as a function of desynchronization. Use a hardware trigger only if needed (PATHoBot needed one).
- Mock-ups may look too easy or unrealistic: use grocery vine tomatoes and strawberries, real leaves, real potted plants, and Helios randomization; an optional short field capture can be added in season (Long Island farm timing unverified).
- Labelling burden: a static scene plus surveyed 3D centres plus FK projection plus SAM 2 makes labels mostly automatic, with 10% human QA.
- Closed-loop control may slip: the paper stands on the offline benchmark plus HandoffNet, with a small reach demo.
- If hardware arrives late, start with Idea 2's offline track (Helios, DROID) and move rig-dependent work to M2.

## [feasibility-first] Two Eyes, One Label: Kinematically-Linked Global and Wrist Co-Teaching for Label-Efficient Harvest Perception
Make the robot its own annotator. Confident global-camera fruit detections are projected into the wrist view through forward kinematics. Confident close-up wrist detections, including fruit hidden from the global view and ripeness, are projected back into the global view. Both are filtered by propagated geometric uncertainty and a cross-view cycle check, and then train both cameras' detectors from about 10 manual labels per domain. The method is benchmarked on a new synchronized global+wrist label-budget dataset with handoff and re-acquisition metrics.

**Problem.** Every new crop, cultivar, greenhouse or lighting condition needs new labels. The two cameras of a global+wrist harvester need DIFFERENT models:
- The wrist camera sees 1-3 fruit up close, with blur and exposure swings. Brown and Sukkarieh's plum work notes large changes in lighting, colour, occlusion and exposure as an eye-in-hand camera moves from the trellis view to a single fruit. YOLOv8 drops from 100% indoors to 69.15% in direct sun, and exposure caused 101 MSU field failures.
- The global camera sees many small, partly occluded fruit: only 40.3% of blueberry clusters were visible (CLASP).

Public data do not cover this:
- AgML's 69 public sources are 31 classification, 26 detection, 11 segmentation and 1 regression, with no tracking or multi-view robot data (resources dossier).
- Synthetic data helps but does not suffice alone: MOT-DETR HOTA is 13.05 with real-only training versus 59.63 with synthetic plus real, and FieldStraw6D reports that synthetic data alone fails to transfer.
- Existing label propagation uses one moving camera offline (3DGS projection: 105 manual labels became 28,191), requires clicks (DropClick), or requires CAD models (Mitash 2017).

Research question: can two simultaneously recording cameras with a 5-10x scale gap, linked by the robot's kinematics, supervise each other well enough that about 10 manual labels per domain approach full supervision? And does that translate into better handoff and grasp perception?

**Why multi-camera.** The supervision exists only because there are TWO views, linked by kinematics, at very different distances.

(1) Each view is reliable for different things:
- The global view gives layout, count and instance identity, but small fruit, ripeness and hidden fruit are hard to see (only 40.3% of clusters visible in CLASP; amodal single-view segmentation raised medium/high-occlusion success by only about 3.5% in GDA-YOLO11, while success fell from 92.59% to 22.22% across occlusion levels).
- The wrist view gives shape, ripeness and close-range depth (3.13 mm RMSE at 30 cm versus 24.72 mm at 150 cm; Liu 2025 via CLASP), but it loses context and sees only 1-3 fruit (HarvestPoint-ACT).

(2) Geometric label transfer is known to work even with one camera: 3DGS projection cut manual labels by 99.6% (105 to 28,191; van de Ven 2025). But single-camera propagation needs offline SfM or 3DGS of a static scene. With a static camera plus a wrist camera recording simultaneously, the static camera is a drift-free reference while leaves move as the arm approaches, and labels can flow online and in BOTH directions.

(3) Beldek 2025 shows the fixed and wrist views are complementary for localization (24.02 to 4.40 mm). We exploit the same complementarity for supervision.

(4) The robotview dossier notes that MV-MWM used auxiliary cameras only during training and Hsu et al. regularize the third-person stream, both precedents for a camera that is mainly a TRAINING-TIME teacher. A cheap static camera can therefore pay for itself even for wrist-only deployments.

**Key insight.** The scale gap is the supervision.
- The far global view is a reliable teacher for WHICH fruit exist, WHERE they are, and which instance a cropped close-up belongs to.
- The near wrist view is a reliable teacher for WHAT a fruit looks like: shape, ripeness, and partially hidden fruit, with about 3 mm depth at 30 cm.

Because the robot knows T_g<-w(t) at every frame, a label can be moved between views with a computable uncertainty. A G to W to G round trip gives a label-free consistency check, so only cycle-inconsistent instances need a human. Two simultaneous views also avoid the SfM/SLAM drift and leaf-motion problems of single-camera label propagation.

**Method components**
- Camera roles and data engine.
- GLOBAL (static RGB-D at 0.6-0.9 m): teacher for existence, identity, count and partial-view disambiguation.
- WRIST (D405 or UVC): teacher for close-up appearance, ripeness and fruit hidden from the global view.
- ROBOT: an autonomous data engine. It runs scripted 60-90 s inspection sweeps (an arc of wrist poses plus 2 slow approaches) per plant configuration. No teleoperation and no closed-loop control are needed.
- Seed models: YOLO-seg or Mask2Former trained on public data (Laboro Tomato with 6 ripeness/size classes, GHAI strawberry, MinneApple) plus Helios renders, plus K manual labels per view, with K in {0, 10, 50, 200} and 3 random seeds each. Optionally, SAM 3 concept prompts serve as a label-free seed.
- Global-to-wrist transfer (G2W).
- Track global detections over the static sweep and fuse them into per-fruit 3D hypotheses using a temporal median and multi-frame voting.
- Project each hypothesis into every wrist frame through T_g<-w(t) = T_g<-base · FK(q_{t-δ}) · X, propagating Σ_proj from the hand-eye, encoder and latency uncertainty (the same first-order propagation as Idea 1, used here for supervision).
- Use the projection as a box plus centre-point prompt for SAM 2 in the wrist stream. The result is wrist pseudo-masks WITH instance IDs, even for close-ups that crop part of a fruit.
- Wrist-to-global transfer (W2G).
- Fuse high-confidence wrist masks and D405 depth into a 3D fruit set; this includes fruit the global model missed.
- Run a z-buffer test against the global depth to produce three kinds of global pseudo-label:
  (a) visible-part masks for partly hidden fruit;
  (b) 'present-but-occluded' amodal boxes;
  (c) ripeness labels taken from close-up classification.
Ripeness and small hidden fruit are exactly what the far view gets wrong.
- Quality score and cycle filter.
- q_i = sigmoid(a·IoU_SAM - b·Mahalanobis(depth and centroid residual under Σ_proj) + c·temporal stability + d·cycle agreement).
- Cycle agreement checks that G2W followed by W2G returns to the same 3D fruit within 2σ.
- Keep labels with q > τ and weight their losses by q.
- Cycle-inconsistent instances go to an active-label queue, and the human labels only the top 20 per domain.
- Student training.
- Mean-Teacher / Unbiased-Teacher style, with an EMA teacher.
- Loss: L = L_sup(K labels) + λ1 · Σ_i q_i · L_pseudo(G2W, W2G) + λ2 · L_xview-InfoNCE + λ3 · L_amodal-presence.
- In L_xview-InfoNCE, instance embeddings use positives = the same 3D fruit across GLOBAL, WRIST and time, and hard negatives = neighbouring fruit.
- Scale-bridging augmentation: zoom global crops up to wrist scale and blur or downsample wrist crops to global scale.
- Sweep-time adaptation (test-time adaptation). On a new plant, cultivar or lighting condition, one 60-90 s sweep runs the whole loop with no labels (EMA teacher, pseudo-labels, student). We report AP against sweep length.
- Downstream check. Plug the adapted detectors into a simple geometry-plus-Hungarian handoff tracker and report Handoff Success and Re-acquisition Latency, so that label efficiency is shown to improve what the robot actually needs.
- Generality check off the farm. Run the same G2W step on DROID: exterior ZED 2 frames go to the wrist ZED Mini using the released post-hoc calibrations, labelling household objects in the wrist view. This shows the method is not agriculture-specific.

**Contributions**
- A bidirectional label-transfer framework between the kinematically linked global and wrist views (G2W plus W2G plus a cycle filter plus uncertainty weighting). No prior work found in the dossiers or in our arXiv check uses two simultaneous robot-linked cameras with a large scale gap as mutual teachers. The closest work is single-camera 3DGS projection (van de Ven 2025), CAD-based robot self-labelling (Mitash 2017) and click-based pseudo-labels (DropClick).
- The TwoEyes-Fruit label-budget benchmark. It covers 4 domains: artificial plants, grocery produce on artificial plants, real potted plants, and a strong-lamp lighting shift. It includes:
- An unlabeled synchronized global+wrist pool (about 100k paired frames) with joint states, calibration and latency.
- Held-out dense test masks for BOTH views, with ripeness, occlusion percentage, cross-view IDs and 3D ground truth.
- Fixed K-shot splits, plus handoff and re-acquisition events.
The resources and agri dossiers found no public dataset with synchronized global+wrist fruit views and cross-view IDs.
- Metrics and protocol:
- Label-Efficiency AUC: AP against log K.
- Labels-to-90%: manual labels needed to reach 90% of fully supervised AP.
- Pseudo-label precision and recall broken down by distance and occlusion.
- Downstream Handoff Success and Re-acquisition Latency.
- An empirical answer to 'which eye should teach which, and when': by distance, occlusion level and lighting. Also evidence that a cheap static camera used mainly at training time improves a wrist-only deployment.

**Connection to Yin**
- SemiDAViL (Basak and Yin, CVPR 2025, arXiv 2504.06389): semi-supervised domain adaptation with VLM guidance. Our student training is SSDA where the 'guidance' comes from sensor geometry instead of language; a SAM 3 or VLM seed can be added in his style.
- His pseudo-label-guided contrastive semi-supervised segmentation (CVPR 2023) and 'Forget More to Learn More' (ECCV 2024) are the template for uncertainty-weighted pseudo-labels combined with the cross-view contrastive loss.
- 'Quest for Clone' (MICCAI 2024, test-time adaptation) maps onto sweep-time adaptation: one 60-90 s sweep adapts both detectors to a new plant or lighting with no labels.
- Annotation-Efficient Cell Counting (Wang and Yin, MICCAI 2021, active learning) maps onto the active-label queue: humans label only the instances that fail the cycle check.
- Fixed Reality, Diffused Possibility (ECCV 2026; github.com/hritam-98/SplitDiffGrasp). Its MultiViewEncoder uses cross-view contrastive alignment L_align over K=4 rendered depth views. Our cross-view instance contrastive loss is the same idea with REAL, kinematically paired global/wrist observations, and its encoder could be pretrained on our pool.
- AMiF (Zou and Yin, CVPR 2025, arXiv 2510.08791): hard-negative mining in contrastive alignment. Our hard negatives are neighbouring look-alike fruit.
- His SBU-BNL seed grant on annotation-efficient deep learning for high-throughput biological discovery, and his NSF CAREER work on optics plus crowdsourcing, share the same agenda of fewer labels through physics or geometry. Here the 'physics' is camera geometry plus robot kinematics.
- Exo2EgoPolicy (ECCV 2026) transfers poses from the exocentric to the egocentric view. Here we transfer SUPERVISION from the global (exo) view to the wrist (ego) view and back.
- D4Recon (MICCAI 2025) and PhysioSplat (MICCAI 2026): a direct MICCAI follow-up is room-camera-to-endoscope or instrument-camera label transfer on a kinematically known surgical robot, which keeps his biomedical audience engaged.

**Closest prior work**
- Enhancing annotations for 5D apple pose estimation through 3D Gaussian Splatting (van de Ven et al. 2025) (https://arxiv.org/abs/2512.20148): Offline 3DGS reconstruction of a static orchard scene from images of ONE camera, then annotation projection (105 manual labels to 28,191). It has no second simultaneous camera, no robot kinematics, no bidirectional far/near transfer, no uncertainty-weighted training, and no test-time adaptation. A wrist-only version is our baseline.
- A Self-supervised Learning System for Object Detection using Physics Simulation and Multi-view Pose Estimation (Mitash, Bekris, Boularias 2017) (https://arxiv.org/abs/1703.03347): A robot self-labels real images through multi-view pose estimation, but requires 3D CAD models of rigid objects. Plants and fruit are non-rigid and model-free. It has no static/wrist pairing with a scale gap and no back-transfer of labels.
- DropClick: Semi-Automated One-Click Segmentation for Agricultural Robotic Data (2026) (https://arxiv.org/abs/2609.03680): Click-guided pseudo-labels from a single view (trained on 5 images, evaluated on BUP20 and SB20). It still needs a human click per scene and uses no cross-view geometry. It could act as a stronger K-label seed.
- BUTom21 / BUTom-ST21 tomato datasets with pseudo-labels (Halstead et al. 2026) (https://arxiv.org/abs/2607.14934): Video data with AI-generated pseudo-labels for tracking and ripeness from one robot camera stream. It has no wrist/global pairing or kinematics; it is a useful cross-dataset test.
- Learning Cross-View Object Correspondence via Cycle-Consistent Mask Prediction (CCMP, 2026) (https://arxiv.org/abs/2602.18996): A LEARNED cycle consistency with test-time training for ego-exo correspondence. Our cycle is GEOMETRIC (FK plus depth with propagated uncertainty) and is used to train detectors and segmenters, not correspondence models.
- MOT-DETR (Rapado-Rincón et al., COMPAG 2024) (https://arxiv.org/abs/2311.15674): Uses synthetic plus real training to lift HOTA from 13.05 to 59.63. It is the synthetic-data route to label efficiency, with a single arm camera. We use synthetic data as one seed and add cross-view self-labelling of real data.
- Unbiased Teacher for Semi-Supervised Object Detection (2021) and Mean Teacher (2017) (https://arxiv.org/abs/2102.09480): Generic semi-supervised detection that pseudo-labels each image by itself (Mean Teacher: https://arxiv.org/abs/1703.01780). It has no second view, no geometric quality signal, and no transfer across the scale gap. These are our main semi-supervised baselines and the student framework we build on.
- Multi-View Masked World Models (MV-MWM, ICML 2023) (https://arxiv.org/abs/2302.02408): Uses auxiliary cameras only during training for control representations. We use the auxiliary (global) camera only at training time for DETECTION and SEGMENTATION labels, with explicit geometry.
- Horticultural Temporal Fruit Monitoring via 3D Instance Segmentation and Re-Identification (Fusaro et al. 2026) (https://arxiv.org/abs/2411.07799): Supervised 3D fruit re-identification across time. It does not generate labels for 2D detectors from a second simultaneous view.

**Risks**
- Novelty check (arXiv, 12 Dec 2026). Queries: 'fruit pseudo-labels', 'pseudo-labels wrist camera', 'cross-view pseudo-label robot kinematics', 'self-supervised fruit detection robot arm multi-view', 'eye-in-hand camera self-supervised', 'robot-supervised learning segmentation camera', 'label-efficient fruit segmentation robot', 'annotation propagation fruit 3D'.
Closest hits: DropClick (2609.03680), BUTom-ST21 (2607.14934), Mitash 2017 (1703.03347), CCMP (2602.18996), plus van de Ven 3DGS (2512.20148, from the agri dossier). None uses two simultaneous kinematically linked cameras as mutual teachers. Mitigation: state the differences explicitly and run van de Ven-style projection as a baseline.
- Confirmation bias of pseudo-labels: use the cycle filter, the EMA teacher, uncertainty weights, K real labels, and an active queue; report pseudo-label precision as a function of τ.
- SAM 3 or open-vocabulary detectors may already be good zero-shot: include them as a baseline and seed. Focus the claims on ripeness, small or hidden fruit in the global view, instance separation among touching look-alikes, and lighting shift, where zero-shot detectors are weakest. If SAM 3 is strong, the contribution becomes 'adapting SAM 3 with geometry'.
- Projection error during arm motion (latency): use slow sweeps, compensate for δ, down-weight frames by end-effector speed and Σ_proj, and report quality against speed.
- Lab domain shift may be too small to matter: use real potted plants, the strong-lamp condition, and cross-dataset tests (BUTom21, BUP20, Laboro/GHAI).
- Real plants may not fruit in time: use grocery vine tomatoes and strawberries on artificial plants (D2), or buy fruiting plants in spring.
- Overlap with Idea 1: the shared rig is an asset (one build, two papers). Idea 2 has no closed-loop dependency, so it is the safer FIRST paper if robot bench time is uncertain.
