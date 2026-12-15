# G0 simulator specification (WP0.3)

Status: **draft, not frozen.** README section 9 requires the G0 decision grid to be
pre-registered (annotated tag `prereg/g0`) before the simulator is run on the realistic
region R. The tag does not exist yet. Freezing this file with that tag freezes every value
below; any change afterwards changes `SimConfig.generation_hash()`, hence every random
stream, and must be logged as a deviation (README section 8, "Pre-registration").

Labels: every number that was not measured on this robot is an estimate (est.); vendor
facts are UNVERIFIED; "measured" below means measured in this simulator on cells outside R
(rho = 3.0 with noise, or zero noise), never on the rig. The table check of W11 was added
after most measurements in "World", "Episode", "Measured geometry" and B5p-2; it moves
extra fruit in the scenes where one would reach below the table (11 % at rho = 3, 0.3-3.3 %
at rho = 1-2), so those numbers may shift slightly and were not re-measured; the numbers
marked "re-measured" were. B5 is tuned pooled over rho (B5-3, ADR-070 D3); B5 numbers
measured before that change used per-cell tuning (today's diagnostic `B5_cell`, O1b) and
say so; the smoke-grid figures of "Measured outside R" were re-measured with the pooled
tuning.

Decisions: README section 9: "The implementation choices this specification leaves open
are fixed in `sim/g0/SPEC.md` and ADR-070." ADR-070 (README section 19) is *proposed*: the
owner accepts it together with the pre-registration draft before the tag; its items D1-D12
are listed in section 10.1 of
[`docs/prereg/g0_draft.md`](../../docs/prereg/g0_draft.md#101-recorded-decisions). A row it
settles is labelled "decided (ADR-070 Dn)". D8 (prior error model) and D9 (scene and
approach) adopt the "World" and "Episode" rows as implemented; their labels (est., choice)
still say where each value comes from. Items of ADR-071 (accepted, estimator corrections)
are cited as "ADR-071 E1" to "ADR-071 E4"; the bare ids E1-E19 are the rows of "Episode".

Code: [`config.py`](config.py) (cells, error model, variants, seeds, guard),
[`world.py`](world.py) (scene, G placement, visibility),
[`episode.py`](episode.py) (errors, ledger, approach, frames, detections, events),
[`baselines.py`](baselines.py) (B3, B5, B5p), [`scoring.py`](scoring.py) (README section 8
scoring), [`variants.py`](variants.py) (variant plans, angle and handoff-distance bands),
[`report.py`](report.py) (summaries, CSV/JSON, maps), [`decision.py`](decision.py) (README
section 9 decision table), [`run.py`](run.py) (CLI `python -m sim.g0.run`),
[`measured.py`](measured.py) (measured-error input, E19),
[`conf/baselines.yaml`](conf/baselines.yaml) (baseline parameters).
Tests: `tests/sim/`, with the synthetic error file
`tests/sim/data/measured_errors_synthetic.json`.

## Scope

README section 9 ("Simulator specification") fixes the grid, the fruit model, the global
measurement, the wrist motion, the error draws, the detection model and the sanity tests.
This document lists every implementation choice it leaves open, with the value, the
rationale and the label. Implemented: the grid cells and robustness variants, the prior
error model, the scene, G placement, visibility, per-episode errors, the G ledger,
pre-poses and approaches, W frames, oracle detections and events (sections "World" and
"Episode"), the measured-error input of days 13-14 (E19), and the baselines B3, B5 and
B5p, the README section 8 scoring, the grid runner, the reports and the decision table
(section "Baselines, scoring and outputs").
What README section 9 asks for and the code does not do yet is listed under "Deferred".

### Deferred (README section 9 items not implemented yet)

* **Writing the measured-error file.** README: "Robot errors are drawn per episode for X
  and Y jointly from the measured bootstrap and for the FK residual net of X, Y and
  measurement noise (M0.5)"; realistic-region table: "FK, hand-eye and latency errors:
  measured on the SO-101 (days 5-8), bootstrap-resampled". The simulator side exists
  before the tag (E19, R4; ADR-070 D12): `sim/g0/measured.py` reads `measured_errors.json`
  and `python -m sim.g0.run --errors <path>` uses it. What remains is the glue that writes
  the file from `calib.json` (`covariance.bootstrap_samples`), the FK tier-0 result, the
  latency estimator and the G depth measurements; it is written during G0, outside the code
  hash. Until a file of status `measured` exists, every run draws Gaussian (or Student-t)
  errors from the prior covariances of E1 and every decision is provisional (O5).
* **Measured approach-angle range.** README: "uniform 40-80 deg ... (matching section 5;
  measured on the rig at G0)". W6 uses U(40, 80) deg until the rig measurement exists.
* **Inflation step** (README section 9 "Real-data checks"): rescaling sigma_z(D) from the
  along-ray ledger residuals, then the robot-error covariances by one common factor, and
  re-running the maps is not automated. The knobs exist (`ErrorConfig.g_depth_a/b` or
  `g_scale` for G, `ErrorConfig.scale` for the robot) and `decision.nis_screen` applies the
  [1.22, 2.97] screen.
* **W*_prop cap**: an open charter question (README section 19; ADR-070 D5); computed
  and flagged, never applied by the runner (O5; `DecisionInputs.cap_on_w_prop` is off by
  default).

The unscented transform of README M2 (entries with eta > 0.1) is not part of G0: B5p uses
the first-order M2 projection (B5p-1; ADR-070 D5, the switch is WP2.8).

Conventions (README section 4): `T_a_b` maps frame b into frame a; `X = T_E_W`,
`Y = T_G_B`, `fk(q) = T_B_E`; twists `[rho; theta]` (translation first); right
perturbations `T_true = T_hat Exp(xi)`; OpenCV optical frames; SI units.

Pre-registration guard (README section 9): `sim.g0.config.check_prereg`, called by
`generate_episodes`, refuses any cell with rho < 3.0 unless every robot and G error is
zero (zero-noise sanity test), or robot errors are zero and the axial G std is >= 0.10 m
(huge-axial sanity test, `SimConfig.huge_axial`), or the caller passes
`unlock_prereg=True` *and* `prereg/g0` exists as an annotated tag (README section 8:
"Tags are dated, annotated git tags"; a lightweight tag does not count; ADR-070 D11). A
configuration with a measured-error file (E19) is realistic noise (its latency stds are
positive), so it is refused on R in the same way. Nothing in this package has been run on
R; no wrong-twin rate exists.

## World

| ID | Choice | Value | Rationale | Label |
|---|---|---|---|---|
| W1 | Fruit shape | spheroids with semi-axes (a, a, c), long axis c = e a, e = c/a ~ U(1.0, 1.2) per fruit | README: "ellipsoids"; strawberry-like elongation | est. |
| W2 | Mean diameter | d_bar ~ U(25, 35) mm per episode (README); all fruit of an episode share it; d_bar = mean of the three principal diameters, 2(2a + c)/3 | look-alikes; README does not define "mean diameter" | est. |
| W3 | Orientation | uniform on SO(3), independent per fruit | README silent | est. |
| W4 | Target centre | x ~ U(0.25, 0.30) m (README section 5), y ~ U(-0.05, 0.05) m, z ~ U(0.08, 0.16) m above `base_link` | reach scan below | est. |
| W5 | Natural wrist view | `dpt.platform.reach.sample_view_poses` at the *true* target: W centre 0.17-0.32 m from the target, elevation area-uniform 0-90 deg (looking down), azimuth +-90 deg about the radial bearing, restricted to IK-feasible poses with the target >= 20 px inside the image, at 0.07-0.5 m depth, W and E >= 0.02 m above the table | README: "Pre-poses are sampled from the reachable set ... with the real mount" | est. (proposal ranges from the kin module's reach study) |
| W6 | Approach angle theta | theta ~ U(40, 80) deg drawn first and never redrawn (README sections 5 and 9); defined as the angle between the commanded W viewing direction (W optical axis at the pre-pose, which is also the straight approach direction) and the true G optical axis; exact by construction | README: "3D angle between the W viewing ray at handoff and the G optical axis" | spec |
| W7 | G pitch p | uniform on the interval of pitches in 20-35 deg (README section 5) that admit theta for the view's elevation e: [max(20, e - theta), min(35, e + theta, 180 - theta - e)]; a view whose elevation admits none is redrawn | keeps theta exact; conditions the view distribution (removes elevations above about 75-80 deg) | spec + choice |
| W8 | G azimuth | the offset from the W viewing azimuth solves cos theta = cos e cos p cos da + sin e sin p; left or right with probability 1/2. No azimuth range is imposed; README section 5 (as edited on 2026-12-15) states the consequence: G is "about 40-110 deg in azimuth from the W approach direction (P5-P95 of the simulated scenes, est.)"; measured abs(da) P5/50/95 = 39/70/113 deg | theta is the specified quantity | choice |
| W9 | G position and roll | optical axis through the true target centre at distance D = sqrt((sigma_z^G - a) / b) with a = 2.2 mm, b = 10.0 mm/m^2 (README section 9), so the target's axial std equals the cell's sigma exactly (1.334 / 1.510 / 1.667 m for 20 / 25 / 30 mm); image x horizontal (zero roll) | README: G "at distance D"; other fruit get sigma_z at their own depth | spec + choice |
| W10 | Twin | at exactly rho d_bar from the target centre, direction uniform on the sphere; intersecting orientations are redrawn (up to 30 tries, then a new direction); the direction is redrawn while the target's G visible fraction is < 0.5 | README: "subject to G visibility >= 50 %" | spec |
| W11 | Extra fruit | count uniform on {0, 1, 2, 3}; centres volume-uniform in the shell rho d_bar .. (rho + 2) d_bar around the target; >= 1.0 d_bar from every other fruit centre (README "rho >= 1") and not intersecting (Perram-Wertheim test); entirely above the table plane z = -0.0024 m in B (`WorldConfig.table_z`, the bottom of the SO-101 base meshes); the target must keep G visible fraction >= 0.5; 50 tries per fruit, then it and the later ones are dropped (recorded; measured 0 drops in 1,000 zero-noise scenes each at rho = 1.0, 2.0, 2.5 and 3.0). Without the table check an extra fruit reached below the table in 0.3 / 3.3 / 7.3 / 11.2 % of those scenes. The twin keeps README's uniform direction and is not checked: below the table in 0 of 1,000 scenes at rho = 1.0, 2.0 and 2.5 and in 1.8 % at rho = 3.0 (benchmark and smoke cells only) | README fixes only the count range and rho >= 1; fruit cannot lie below the table the plant stands on (the table is not rendered as an occluder) | est. |
| W12 | Visibility | ray casting against the exact ellipsoids (README section 7 labelling: amodal ellipsoids z-buffered against the other fruit); each silhouette is the exact perspective ellipse; fruit inside the image with no possible occluder are evaluated analytically, the others with K Vogel-spiral rays spread uniformly over the silhouette (K = 512 in W, 256 in G); possible occluders pre-screened by bounding circles, depth ranges and a separating plane per fruit pair (only the fruit on the camera's side of the plane can occlude) | exactness vs runtime | choice |
| W13 | Visibility outputs | nu = visible share of the amodal silhouette (inside the image [0, W] x [0, H] and unoccluded); A = nu x silhouette area (px^2), README's A_W; visible centre = centroid of the visible part; box = bounding box of the visible rays; surface depth along the ray through the visible centre (or the nearest visible ray if that one hits another fruit); fruit nearer than 0.01 m to the camera plane are not rendered (the 25 mm path clearance, E9, keeps such cases out of the field of view) | README section 9: "projected visible centres" | choice |
| W14 | Accuracy of W12 | Vogel set alone (half-plane occlusions, nu >= 0.1): centroid error rms 0.0052 r, P99 0.017 r, max 0.027 r at K = 512 (0.0093 r rms at K = 256); visible-fraction error rms 0.0026. Against a 0.5 px raster on random 3-fruit scenes: area-fraction error rms 0.0017 (max 0.006), centroid error rms 0.0025 r (max 0.011 r), i.e. about 0.1 px rms at r = 45 px | test `test_visibility_matches_brute_force_raster` | measured (simulator) |
| W15 | Not modelled | leaves, stems, peduncles, background, lighting, arm occlusion in G, arm links and gripper jaws in W, collisions other than E9 | README section 9 lists none | limitation |

Reach scan behind W4 (nominal mount, aims x 0.25-0.30 m, |y| <= 0.05 m, 400 aims per
height, est.): single-proposal acceptance 0.18 / 0.17 / 0.15 / 0.11 / 0.09 / 0.08 / 0.07 and
median view elevation 57 / 57 / 55 / 45 / 41 / 36 / 27 deg at z = 0.02 / 0.05 / 0.08 / 0.12
/ 0.16 / 0.20 / 0.25 m; approaches at 0.10 m/s feasible for 89-96 % of first views at every
height. The band 0.08-0.16 m keeps the median view elevation at 41-55 deg (README
section 9: pre-poses "mostly from above"), while staying clear of the table (fruit below
0.05 m would sit within a few centimetres of it) and of the flat views above 0.20 m.

## Episode

| ID | Choice | Value | Rationale | Label |
|---|---|---|---|---|
| E1 | Robot errors | per episode: [xi_X; xi_Y] jointly from Sigma_XY (12 x 12; prior X 1.0 mm / 0.15 deg and Y 1.5 mm / 0.10 deg per axis, cross block 0), flange twist xi_E (tier 0, 2.0 mm / 0.3 deg per axis), latency offset delta_0 - delta_hat ~ N(0, (1 ms)^2), s_G ~ N(0, sigma_s^2) with sigma_s = 0; per frame jitter N(0, (2 ms)^2) (README section 9). With a measured-error file the X-Y, FK, latency and G depth values come from the file instead (E19) | README; values are the prior of `dpt.prior.errors.prior_error_model` (sources there), the prior model of ADR-070 D8 | est. |
| E2 | What methods know | X_hat = nominal mount (`hardware/so101/mount_d405.yaml`), X_true = X_hat Exp(xi_X); Y_true = the placed G pose, Y_hat = Y_true Exp(-xi_Y); delta_hat = 0 (only delta - delta_hat matters); the joint log q(t) exactly (no encoder noise beyond the tier-0 flange twist) | README M2 error structure | choice |
| E3 | Error variants | `scale` multiplies every robot-side std (X, Y, FK, latency offset and jitter, depth scale); the robot-side errors x0.75 / x1.25 set `scale` only (with a measured-error file it multiplies the drawn robot-side errors, covariances by its square, E19). The G ledger noise keeps the cell's sigma_z^G (and its 2 px lateral and 1.5 mm radius std); `g_scale` (G ledger noise and radius std) exists for the README inflation step but no variant sets it; wrist detection and depth noise are never scaled. Student-t variant: every error vector (X-Y jointly, xi_E, offset, s_G, each frame's jitter, each fruit's G noise, each radius) gets its own chi-square mixing variable, x = L z sqrt((nu - 2) / g), nu = 4, so the covariance is unchanged; with a measured-error file each resampled X-Y row is multiplied by sqrt((nu - 2) / g) in the same way (E19); wrist noise stays Gaussian | README section 9 (as edited for ADR-070 D7): "robot-side errors x0.75 and x1.25". Its realistic-region table gives sigma_z^G its own grid axis (and the separate variant "sigma range 15-35 mm") and lists "FK, hand-eye and latency errors" as the measured, bootstrap-resampled row; its inflation rule rescales sigma_z(D) and "the robot-error covariances" with separate factors. Scaling G too would give a cell labelled 20 mm a 25 mm std. "Gaussian vs Student-t errors" changes no std, so it is applied to every error vector, G included (the day-8 DROID residuals that set it mix both sides) | decided (ADR-070 D7) |
| E4 | G measurement | true centre in G projected to (u, v, z); noise N(0, (2 px)^2) on u and v and N(0, sigma_z(z_true)^2) on z; back-projected, divided by (1 + s_G); Sigma_G = J_bp diag(s_u^2, s_v^2, sigma_z(z_meas)^2) J_bp^T at the ledger mean (README M1); radius r_hat = d_bar/2 + N(0, (1.5 mm)^2), floored at 1 mm | README section 9 "true centre plus Gaussian noise in the G optical frame"; M1's extra kappa^2 sigma_r^2 and MAD terms are not added (section 9 names sigma_z(D) only) | spec + est. |
| E5 | Ledger membership | entry i = fruit slot i (entry 0 = target f*); the target always; other fruit with probability p_det(nu_G) = clip((nu_G - 0.1) / 0.4, 0, 1) | the target was selected in G; the same p_det as W | est. |
| E6 | Aim | Y_hat^-1 mu_G[target] (README "aimed at the G estimate"); the true target only in the huge-axial sanity configuration, where the estimate would leave the reachable set | README | spec |
| E7 | Pre-pose | first candidate: the natural view direction and distance (W5) re-aimed at the G estimate, warm-started look-at IK (25 iterations); accepted if IK converges and the *true* target is inside the W image (20 px margin) and 0.07-0.5 m depth range, W and E >= 0.02 m above the table | README: "IK-feasible pre-pose with the target inside the W field of view" | spec + choice |
| E8 | Approach | `dpt.platform.reach.plan_approach`: straight line of the W optical centre to the 0.15 m standoff from the aim, looking at the aim, at the cell's constant Cartesian speed; 5 IK knots, path tolerance 1 mm and 0.5 deg, joint speeds <= 10 rad/s (URDF `velocity="10"`, UNVERIFIED as a servo limit) | README: "moves to a 0.15 m standoff" | spec + est. |
| E9 | Collision proxy | the planned W optical-centre path must stay >= 25 mm from every fruit surface (largest semi-axis) | half the 42 mm D405 body (UNVERIFIED) plus margin; arm links and jaws not modelled | est. |
| E10 | Fallback and regeneration | if E7-E9 fail: up to 6 rounds of 8 views on the cone of directions at angle theta around the G axis (theta stays exact), distance U(0.17, 0.32) m, screened by the W5 elevation and azimuth ranges; still infeasible: the whole episode is redrawn (count recorded). Measured at rho = 3 with noise: cone fallback 18-22 %, regenerated 3-4 %; at rho = 1 with zero noise 8 % and <= 1.3 %. Accepted episodes are conditioned on feasibility | keeps the README's angle distribution and the pre-pose rule | choice |
| E11 | Frame timing | 30 Hz (README section 5); random phase U(0, 1/30) s; frame k at phase + k/30 s after the motion starts; the last frame (act frame) is the first with t >= duration; no frames before the motion or after the act frame | approach-only mode, README section 8 | choice |
| E12 | Rendering chain | true W pose T_B_W = fk(q(t - delta_true)) Exp(xi_E) X_true; T_G_W_true = Y_true T_B_W; the methods' chain T_G_W_hat = Y_hat fk(q(t - delta_hat)) X_hat with J_b and q_dot at q(t - delta_hat) | README section 9 | spec |
| E13 | Detections | per fruit and frame, detected with probability p_det(nu_W) (independent between frames); centre = visible centre + N(0, (2 px)^2 I) (README "projected visible centres plus 2 px noise", est.); box = visible box shifted by the same noise; RGB-D depth = surface depth + N(0, sigma_zW(z)^2), sigma_zW(z) = 0.5 + 20 z^2 mm, NaN outside 0.07-0.5 m (D405 range UNVERIFIED); no clutter by default (option: Poisson rate, <= 3 per frame); columns shuffled per frame; every detection carries its ground-truth fruit slot | README section 9 | spec + est. |
| E14 | Wrist sensor | depth is always simulated; an RGB-only cell ignores it (`detection_batch(with_depth=False)`), so RGB and RGB-D cells share episodes (paired) | README variant "RGB-only wrist" | choice |
| E15 | Events | t_0 = first frame with nu_W(target) >= 0.25 and A_W >= 1024 px (README section 8; -1 if never: measured 0.3-0.5 % of episodes at rho = 3, 2-4 % at rho = 1 zero noise, mostly a twin in front of the target in W); act frame = terminal frame; handoff distance = true W centre to target centre at t_0 (reported per cell and by distance band, O3b); approach angle = theta (W6), with the realised angles of the true W axis and of the W-to-target ray at t_0 also recorded; min clearance over the frames | README sections 8 and 9 ("handoff distance is recorded as a factor") | spec |
| E16 | Random streams | `SeedSequence(entropy=20261215, spawn_key=(first 64 bits of the configuration hash, round(rho 1e4), round(sigma 1e7), round(v 1e5), purpose id, chunk))`; chunks of 1000 episodes; purposes eval / tune / smoke / test / bench; the wrist sensor is not in the key | reproducible, parallel, no overlap between cells, purposes or variants | choice |
| E17 | Episodes per cell | 20,000 handoffs (README section 9) plus 2,000 held-out tuning episodes for B5 (purpose `tune`), pooled per (variant, sigma_z^G level, speed, wrist sensor) over the variant's rho levels: 10,000 per group on the base grid (B5-3, ADR-070 D3) | B5 tuning needs held-out data | est. budget |
| E18 | Sanity configurations | `SimConfig.zero_noise()`: every robot, G, detection and depth error zero (detections still drop out with p_det). `SimConfig.huge_axial(0.2)`: robot, lateral G, radius and wrist errors zero, axial G std 0.2 m for every fruit, twin behind the target on the G ray, no extra fruit, every fruit in the ledger, aim at the true target; with an isotropic assignment the expected wrong-twin rate is 1 - Phi(rho d_bar / (sqrt(2) 0.2 m)), about 46 % at rho d_bar = 30 mm | README section 9 sanity tests | choice |
| E19 | Measured errors (ADR-070 D12) | `sim/g0/measured.py` reads `measured_errors.json` (schema `dpt.g0.measured`, version 1; status `measured` or `synthetic`); the runner puts it on the prior configuration (`--errors`, R4). X-Y: per episode one replicate resampled with replacement from the centred bootstrap rows (n >= 50; the first 12 columns of `calib.json`'s `covariance.bootstrap_samples`), multiplied by sqrt(n / (n - 1)) so that their covariance equals README section 5's 1/(n - 1) bootstrap covariance and the methods' Sigma_XY; with a 12 x 12 covariance instead, a Gaussian draw. FK flange twist: Gaussian from Sigma_EE (frame E; a W-frame covariance from `dpt.platform.calib.fk_error` is mapped as Ad(X) Sigma_W Ad(X)^T with the X given in the file). Latency: offset Gaussian per episode, jitter Gaussian per frame. G depth: sigma_z(D) = a + b D^2, given or fitted by least squares to two or more measured [D, sigma] points (a >= 0, b > 0); each sigma_z^G level picks D = sqrt((sigma - a) / b) (W9), so every planned level must exceed a: a plan with a level at or below a (a measured a can exceed a planned level, e.g. the 15 mm level of the 15-35 mm variant) is refused before the guard and before any process starts (`unreachable_cells` in `sim/g0/run.py`; "--errors <path>: the G depth model cannot reach sigma_z^G ...", exit code 1). Variants as in E3. The methods (B5p's Sigma_c, R, depth row) use the same covariances (`dpt.prior.errors.error_model_from_covariances`). Still prior (est.; E1, E4, E13): s_G = 0, G lateral 2 px, ledger radius 1.5 mm, wrist detection and depth noise, kappa_W. Identity: the file's byte sha256 and a content sha256 enter `SimConfig.generation_hash`, so every random stream changes with the file (re-formatting it too); without a file the field is left out of the hash, so the prior hash and streams are unchanged. Guard: a measured configuration is realistic noise and is refused at rho < 3 without the tag. Refused files: unknown or duplicate keys, NaN or Infinity, wrong shapes, fewer than 50 replicates, non-positive latency stds, covariances that are not symmetric positive semi-definite to a relative 1e-9 | README section 9: "drawn per episode for X and Y jointly from the measured bootstrap"; days 13-14: "final maps under measured errors". The factor sqrt(n / (n - 1)) and b > 0 are readings of D12 listed for acceptance with ADR-070 (`docs/prereg/g0_draft.md` section 10.2). Tested on synthetic files only; the Student-t (nu = 4) Monte Carlo test checks the decomposition x = w z, because the plain sample covariance at n = 1e5 missed a 3 % bound in 5-7 of 20 seeds (measured in this container) | decided (ADR-070 D12) |

### Measured geometry (rho = 3.0 or zero noise; simulator, not rig)

Zero noise, rho = 3.0, 0.10 m/s, 400 episodes: pre-pose distance P5/50/95 = 0.17/0.20/0.24 m;
approach length 0.023/0.047/0.093 m (0.5-1.9 s at 0.05 m/s; about 4-15 frames at 0.20 m/s);
handoff distance 0.17/0.19/0.24 m; t_0 is almost always the first frame; W viewing
elevation 6/48/74 deg; ledger size 3.5 entries on average; realised angle at t_0 within
0.02 deg of theta. Fully visible target (near the optical axis at zero noise): visible
centre minus projected 3D centre P50/P95 = 0.17/0.58 px (perspective shift of the
silhouette); partly occluded target (4 % of frames): 11/23 px. Episodes without t_0 at
rho = 1.0 (zero noise, 600 episodes): 23, of which 17 had the twin and 6 an extra fruit in
front of the target in W. Wrist surface depth minus (z_c - d_bar/2): P5/50/95 = -1.0/0.1/0.7 mm on-axis.

## Runtime (WP0.3 benchmark)

`python -m sim.g0.episode --bench --n 1000` on this 4-core container, single process, ms
per episode (generation only, no baselines):

| Case | 0.05 m/s | 0.10 m/s | 0.20 m/s | frames per episode |
|---|---|---|---|---|
| rho = 3.0, realistic noise, sigma 25 mm | 4.5 | 3.4 | 3.2 | 31 / 16 / 8.5 |
| rho = 1.0, zero noise, sigma 25 mm | 6.2 | 4.5 | 3.8 | 31 / 17 / 8.8 |

Stages at rho = 1.0, 0.05 m/s: scene 2.2 ms (mostly the reachable-view sampling), approach
0.6 ms, frames 3.4 ms (mostly visibility), detections < 0.1 ms. Projection with the slower
case per speed: 273 distinct (configuration, cell) units over all variants (45 base, 45 each
for robot-side errors x0.75, x1.25, angle 0-90 deg and Student-t, 18 for rho 2.25-2.5, 30
for sigma 15 and 35 mm; RGB-only and rho 1.0-1.5 reuse base episodes) x 22,000 episodes =
6.0 M episodes, 8.1 CPU hours, about 2.0 hours on 4 cores with one process per core (set
`OPENBLAS_NUM_THREADS=1`; chunks are independent). The baselines' own cost is not included.

## Known limitations

* Oracle detections at the visible centre: a partly occluded target's detection moves away
  from its projected 3D centre (P50 11 px when occluded), so a baseline that matches by
  position without a gate (B3) can err at zero noise when a twin in front hides most of the
  target; README section 9's sanity test, as reworded for ADR-070 D2, allows exactly this
  (SC6); `DetectionConfig(centre="projected")` isolates this.
* Zero-noise configuration: R_det = 0, Sigma_G = 0, Sigma_c = 0 and sigma_zW = 0, so the
  innovation covariance is singular; a baseline needs a floor for that test.
* The M2 depth model z_hat_s = z - kappa_W r is exact only on the optical axis; off-axis the
  surface along the visible-centre ray is nearer to r cos(alpha) in front of the centre, a
  bias of about r (1 - cos alpha), 2 mm at 30 deg (est.), comparable to sigma_zW.
* Regenerating infeasible episodes (E10) conditions the accepted episodes on a feasible
  approach; the rejection rate is recorded per batch.
* Detections are independent between frames (no temporally correlated misses, blur, rolling
  shutter or box jitter beyond the centre noise).
* With a measured-error file (E19), sigma_z(D) = a + b D^2 is fitted to the measured
  distances (planned at about 0.6 and 1.5 m) and extrapolated for the sigma_z^G levels whose
  D lies outside them; ADR-070 D12 sets no range limit. Example, the synthetic file
  `tests/sim/data/measured_errors_synthetic.json` (points at 0.6, 1.0 and 1.5 m; a = 3.14 mm,
  b = 8.97 mm/m^2; synthetic, not robot data): 25 mm at D = 1.56 m, 30 mm at 1.73 m, 35 mm
  at 1.885 m.

## Baselines, scoring and outputs

Status: implemented and unit-tested; **not run on R** (no `prereg/g0` tag). Every number in
this section was measured in this simulator on cells allowed before the tag (zero noise,
the huge-axial sanity configuration, or rho >= 3 with the prior noise), under the prior
error model (est.); none is a G0 statistic and none was measured on the rig. B5 numbers
marked "per-cell tuning" predate the pooled tuning of B5-3 (ADR-070 D3) and were not
re-measured.

Code: [`baselines.py`](baselines.py) (B3, B5, B5p), [`scoring.py`](scoring.py) (README
section 8 scoring), [`variants.py`](variants.py) (variant plans, shared episodes, angle
bands), [`report.py`](report.py) (summaries, CSV/JSON, maps), [`decision.py`](decision.py)
(README section 9 decision table), [`run.py`](run.py) (CLI `python -m sim.g0.run`),
[`conf/baselines.yaml`](conf/baselines.yaml) (baseline parameters, equal to the code
defaults; a test checks this), [`measured.py`](measured.py) (measured-error input).
Tests: `tests/sim/test_baselines.py`, `test_scoring.py`, `test_sanity.py`,
`test_decision.py`, `test_run.py`, `test_measured.py`.

### Baselines

| ID | Choice | Value | Rationale | Label |
|---|---|---|---|---|
| S1 | Shared front end | B3, B5 and B5p read the same oracle W detections (centre, box, validity, depth), the same G ledger (mu_G, Sigma_G, radius, membership) and the same method chain T_G_W_hat = Y_hat fk(q(t - delta_hat)) X_hat; the target is ledger entry 0; each returns, per W frame, the detection column carrying the committed ID (or none) | README section 8 "Fairness": one shared front end | spec |
| B3-1 | Lock frame | the first frame of the episode, in time order from the start of the approach, with at least one valid W detection | README section 9 (as edited for ADR-070 D1): "at the first frame of the episode with at least one valid W detection". Reasons: (i) README section 8 scores the causal online track, and the GT handoff t_0 (from the GT visible fraction and area) is not observable by a method; (ii) the episode starts at the pre-pose with the target inside the W field of view (README section 9), and `v0_pilot` replays detections from 0.5 s before t_0 (README section 9, day 12), so the first recorded frame with a detection is the first at which B3 can pick; (iii) without a detection there is nothing to pick | decided (ADR-070 D1) |
| B3-2 | Lock rule | the detection nearest in pixels to pi_W(T_G_W_hat^-1 mu_G[target]); no gate (option `lock_radius_px`); no depth, so B3 is identical for RGB-D and RGB-only wrists | README section 9: "lowest image-plane error" | spec |
| B3-3 | Tracking | SORT-style multi-object IoU tracker over every W detection: per frame an optimal one-to-one matching maximising the summed IoU of pairs with IoU >= 0.3 (`dpt.assoc.solvers.assign_dp`); unmatched detections start tracks; a track coasts through at most 5 unmatched frames; the committed ID stays with the locked track and is not re-acquired after the track dies (option `reacquire`) | README section 9 (ADR-070 D1): "holds it by 2D IoU tracking (SORT-style: IoU >= 0.3, coasting <= 5 frames, no re-acquisition)"; IoU 0.3 as in SORT (Bewley et al. 2016); 5 frames as README M3's coasting limit; a single-target tracker (option `tracker: single`) jumps onto an overlapping neighbour when the target drops out, which is a tracker artefact, not geometric ambiguity | spec (ADR-070 D1) |
| B5-1 | Matching | per frame `dpt.assoc.stage1` with `b5_config`: S = sigma_iso^2 I on the pixel block for every ledger entry, chi-square gate gamma_2 = 11.62 (gamma_3 = 13.93 with a valid wrist depth), likelihood-ratio costs, a dustbin per entry and per detection, Hungarian; predicted surface depth z_hat - kappa_W r_hat; no propagation, no common correction, no window | README section 8 table ("M2 + M5 with propagation and window off") and section 9 | spec |
| B5-2 | Depth row of the 3D gate | sigma_z = sigma_iso x 0.15 m / f_W (isotropic in 3D at the 0.15 m standoff) | README section 9 "a 3D gate when W depth exists" | choice |
| B5-3 | Tuning | one sigma_iso per (variant, sigma_z^G level, speed, wrist sensor) (ADR-070 D3). Every cell gets 2,000 held-out tuning episodes (purpose `tune`, own random streams) before any evaluation episode is scored. The per-sigma_iso counts (wrong, miss, n) are summed over the variant's rho levels in the run plan: base grid 5 levels, 10,000 episodes per group; rho 1.0-1.5 3 levels, 6,000; rho 1.0-2.5 7 levels, 14,000; a smoke run pools its own rho levels. Grid sigma_iso = 2^(k/2) px, k = 2..16 (15 values, 2-256 px). Criterion on the pooled counts (ADR-070 D4): among the values whose pooled MR is within 1 point of the lowest pooled MR, the lowest pooled WTR, then the lowest MR, then the smallest sigma. Every cell of the group is evaluated with that value. The per-cell choice from the cell's own counts is evaluated as the diagnostic `B5_cell` (O1b) | README section 9 (as edited for ADR-070 D3): "tuned on held-out simulated episodes once per sigma_z^G level, speed and wrist sensor, pooled over rho"; it gives no criterion. "Lowest WTR" alone is minimised by a gate that never attaches (WTR 0, MR near 1), hence the MR guard; 15 configurations are within README section 8's budget of <= 50. A deployed B5 knows the G distance (hence sigma_z^G) and its commanded speed but not the local twin spacing, and README section 8 tunes on val layouts, not per test layout. Per-cell tuning made B5 optimistic and biased W* toward NO-GO. The rho 1.0-1.5 and 1.0-2.5 variants pool over other rho levels than the base grid, so a cell they share with it is evaluated with each variant's own value (results per variant, R1). On the smoke grid below the pooled value differs from the per-cell value in 6 of 18 cells | decided (ADR-070 D3, D4) |
| B5p-1 | Matching | `dpt.assoc.stage1` with `b5p_config` on the first-order M2 projection (`EpisodeBatch.projection`; no unscented-transform switch): propagated S_ij, shared-error Jacobians A_i, GLS common correction with 3 assignment/correction iterations (pairs weighted by E_k^-1 from the carried prior, ADR-071 E1; S^ind in the assignment step, ADR-071 E2), dustbins, gamma_2 / gamma_3; window, births, gaps and deaths off | README section 8 ("M5 stage 1 alone") and section 9 (as edited for ADR-070 D5): "at G0 with first-order M2 (the UT switch is WP2.8, so W*_prop is first order) and 3 iterations of the common correction" | spec (ADR-070 D5) |
| B5p-2 | Common correction across frames | carried (README M5 "slowly varying state"): the static parts of c (X, Y, flange twist, depth scale) keep their posterior from frame to frame within an episode (no process noise: they are constant per episode); the latency entry is reset to its prior every frame (the jitter is redrawn per frame); option `carry: false` gives independent frames. Measured at rho = 3.0, sigma 30 mm, 1,000 episodes: decisions differ in 317 of 31,218 frames at 0.05 m/s (wrong 3 vs 4, miss 16 vs 21) and in 70 of 8,645 at 0.20 m/s (equal counts) | README M5; README section 9 (ADR-070 D5): "carried across frames for the static shared terms (X, Y, flange twist, s_G) with the latency entry reset every frame" | decided (ADR-070 D5) |
| B5p-3 | Noise floors | detection std >= 1 px and depth-row std >= 1 mm; active only in the zero-noise configuration, where R_det, Sigma_G, Sigma_c and sigma_zW are zero and S is singular (under the prior they are at least 2 px and about 1.8 mm) | numerical | choice |
| A1 | Stage-1 inputs of B5 and B5p | lambda_clut = 1 / (848 x 480) px^-2 (one unexplained detection per frame over the D405 image); p_vis P_D = 0.9 for every entry (the methods do not know the GT visible fraction; no blur model); gate level alpha = 0.003 | README M2 (alpha); the rest are simulator choices | est. |

### Scoring

| ID | Choice | Value | Rationale | Label |
|---|---|---|---|---|
| SC1 | Acted-on fruit | approach-only mode: every event acts at the terminal frame (a_e = 1); g_e = GT fruit of the detection carrying the committed ID at the act frame, or at its last attached frame if that is within 0.5 s (t_act - t_last <= 0.5 s), else a miss (g_e = empty) | README section 8, ADR-059 | spec |
| SC2 | GT match | the oracle detection carries its GT fruit slot, which replaces the FK-free GT-mask match (IoU >= 0.5) of real data; a detection without a GT fruit (clutter) gives m = empty | simulator has exact identities | choice |
| SC3 | Rates | WTR = wrong / acted, MR = miss / acted, correct = 1 - WTR - MR; wrong split into twin and other fruit; per-cell Wilson 95 % intervals | README sections 8 and 9 | spec |
| SC4 | HS@1 | t_1 = first frame >= t_0 with the committed ID attached; success iff t_1 <= t_0, m(t_1) = f*; N_h = episodes with a GT t_0 (including never-detected targets); failure types wrong / late / missed (HS@5 and HS@15 are available in `scoring.score_episodes`, not reported) | README section 8 | spec |
| SC5 | Grid statistics | WTR_R(B) = unweighted mean of the per-cell WTR over the variant's cells (README section 9 formula with the variant's levels), with a normal-approximation 95 % interval for Monte Carlo noise only (+-0.03 points for 45 cells of 20,000 at 2.5 %); W* = min(WTR_R(B3), WTR_R(B5)); W*_prop = WTR_R(B5p) | README section 9 | spec |
| SC6 | Sanity tests | README section 9 (as reworded for ADR-070 D2): "zero noise gives WTR = 0 for B5 and B5p; B3, which has no gate, errs at zero noise only when the target is undetected or partly occluded at its lock frame"; "huge axial noise with twins separated in depth drives WTR toward 50 %". `tests/sim/test_sanity.py` asserts, at rho = 1.0 and 1.5 under `SimConfig.zero_noise()` (B5 tuned on 100 held-out episodes of the cell, 150 test episodes): no wrong pick by B5 or B5p, and no B3 wrong pick with a fully visible target at the lock frame or after a correct lock; under `SimConfig.huge_axial(0.2)` at rho = 1.0 (400 episodes): a wrong share of the acts within 0.1 of 50 % for B3 and for B5 at sigma_iso = 256 px. A weak B3 cannot raise W* = min(B3, B5) | spec (ADR-070 D2) |

### Outputs and runner

| ID | Choice | Value | Label |
|---|---|---|---|
| O1 | Per cell and method | `cells.csv` has one row per (variant, cell, method) for B3, B5 and B5p: n, correct, wrong (twin, other), miss, WTR, MR and HS@1 with Wilson CIs, HS@1 failure types. The B5 row also carries the pooled sigma_iso it used (`b5_sigma_px`), the pooled tuning episodes (`b5_tuning_n`), the pooled rho levels (`b5_pool_rho`, e.g. "1;1.25;1.5;1.75;2") and the `B5_cell` columns `diag_B5_cell_sigma_px`, `_n`, `_wrong`, `_miss`, `_WTR`, `_MR` (empty on the B3 and B5p rows). `b5_tuning.csv` holds the pooled B5 tuning curves: one row per (variant, group, sigma_iso) with group, rho_levels, n_cells, n, wrong, miss, WTR, MR and `chosen`. `b5_tuning_cell.csv` holds the per-cell curves of the diagnostic (`chosen_cell`, role "diagnostic (B5_cell)"). `summary.json` holds a top-level "b5_tuning" (the rule as text) and, per variant, "b5_tuning", "b5_sigma_px" (cell label to pooled sigma_iso), "b5_pooled" (one entry per group: group, e.g. "sz25mm_v0.1_rgbd", sigma_z_G_mm, speed_m_s, wrist, rho_levels, cells, n, mr_tolerance, index, sigma_px and the counts per sigma_iso) and "diagnostic_B5_cell"; its WTR_R, MR_R and HS1_R list B3, B5 and B5p only | spec |
| O1b | B5_cell diagnostic | B5 evaluated at the per-cell sigma_iso, i.e. the cell's own 2,000 tuning episodes under the D4 rule (the former per-cell B5). Per cell: sigma_iso, n, wrong, miss, WTR, MR. In `summary.json`, variants.<name>.diagnostic_B5_cell holds "note", "n_cells", "WTR_R" and "MR_R" (grid means with Monte Carlo interval) and "cells". Labelled "diagnostic only (ADR-070 D3): B5 with sigma_iso tuned per cell on the cell's own tuning counts (an oracle that knows rho); never enters W*, the decision, the robust flag, the override or the W*_prop cap". It is not in the maps; the console prints it on its own line | spec (ADR-070 D3) |
| O2 | Shares of tr S | `dpt.prior.projection.trace_contributions` of the target entry on the 2 x 2 pixel block at t_0 (frame 0 without t_0), summed per term over a cell's evaluation episodes; share = mean contribution / mean trace (`trace_shares.csv`); terms: ledger, X, Y, XY_cross, fk, latency, depth_scale, cross_other, detection (zero terms omitted); undefined at zero noise | choice |
| O3 | W* by approach-angle band | 10 deg bands of the drawn angle theta (W6): 4 bands for 40-80 deg, 9 for 0-90 deg; per band the mean over cells of the per-cell band WTR, W* = min over B3 and B5 (`bands.csv`, `summary.json`) | decided (ADR-070 D10) |
| O3b | Handoff distance as a factor | per cell and method, counts in handoff-distance bins [0, 0.15), [0.15, 0.20), [0.20, 0.25), [0.25, 0.30), [0.30, 1.0) m plus a bin for episodes without t_0 (`handoff.csv`); per variant the mean over cells of the per-cell bin WTR and W* = min over B3 and B5 (`summary.json` "WTR_by_handoff_distance"); per cell the mean, smallest and largest handoff distance (`cells.csv`) | decided (ADR-070 D9) |
| O4 | Robust flag | every robustness variant's W* (from B3 and the pooled B5, never `B5_cell`) on the same side of tau as the base W*; a missing variant makes the flag false (`summary.json` "robustness": "robust", "complete", "missing_variants"; the same rule as `decision.decide`) | spec (ADR-070 D10) |
| O5 | Decision | `decision.decide` applies README section 9's table only for a run whose base variant is the 45-cell grid in R. Under the prior error model the decision is labelled provisional. With an error file of status `measured` (`--errors`), errors_measured_by_day8 is true; "decision.error_model" names the file and its sha256, and a note says the runner cannot check that the errors were measured by day 8 (this reading is listed for acceptance with ADR-070, `docs/prereg/g0_draft.md` section 10.2). A sanity configuration, a custom grid or an error file of status `synthetic` gives "decision": {"status": "not computed: <reason>"}. W*, the robust flag and the decision read B3, B5 (pooled) and B5p only, never `B5_cell`. Real-data inputs (override, controls) and the Lite 6 trigger inputs are arguments, not simulator outputs. The W*_prop cap is off and only flagged (open charter question, README section 19) | spec + choice |
| O6 | Maps | one PNG per variant and wrist sensor: rows B3, B5, B5p; columns speeds; cells rho x sigma_z^G coloured by per-cell WTR on one sequential scale per figure, cells with WTR >= tau outlined, the largest value per panel printed (values in `cells.csv`) | choice |
| O7 | Manifest | `summary.json` meta holds: the arguments, with the values of `--errors`, `--out` and `--baselines-conf` cut to repository-relative paths or bare file names; git HEAD and the dirty flag, and the tag status; "error_model": "prior (est.)" or "<status> error file"; "errors": the error file's summary (schema, schema_version, status, sha256, repository-relative path or file name, X-Y form and replicate count, X/Y/FK stds, latency, G depth fit, source), or null without `--errors`; "code_sha256" (`python -m sim.g0.run --code-hash`) and "code_sha256_globs". The globs are the simulator's import closure inside the repository (`sim/__init__.py`, `sim/g0/*.py`, `dpt/__init__.py`, `dpt/core/*.py`, `dpt/prior/*.py`, `dpt/assoc/*.py`, `dpt/platform/__init__.py`, `dpt/platform/so101.py`, `dpt/platform/reach.py`) and the data files it reads (`hardware/so101/so101_new_calib.urdf`, `hardware/so101/mount_d405.yaml`, `hardware/so101/README.md`, `sim/g0/conf/*.yaml`); `dpt/platform/calib`, `capture`, `recorder` and `dpt/cli` are not covered (ADR-070 D11). `tests/sim/test_run.py` checks in a fresh interpreter that every repository module a run imports and every repository file it reads is covered. This file is frozen by its own sha256, not by the code hash. Also "python", "numpy", "scipy" and "pyyaml" versions ("matplotlib" with `--png`), the baseline parameters, the variant configuration hashes and the timing (including "b5_evaluations") | spec (README section 8: analysis-script hash; ADR-070 D11) |
| R1 | Execution | Per distinct (configuration, cell) unit: tuning chunks run first. Their B5 counts are summed per unit and wrist sensor, then pooled per (variant, sigma_z^G, speed, wrist) group (B5-3). Then evaluation chunks of 1,000 episodes run: B3 once per chunk, B5p per wrist sensor, and B5 per wrist sensor at every distinct sigma_iso the unit needs (the pooled value of each variant containing it plus the `B5_cell` value; entries and detections are built once). Units are shared between variants. All 9 variants: 273 units, 318 unit-wrist evaluations (273 RGB-D + 45 RGB-only), 87 tuning groups, 435 (variant, cell) results, and 318 to 753 B5 evaluations per evaluation chunk index (`b5_evaluations` in the timing; `--bench` reports the upper bound `b5_evaluations_max`). Repeated cells in a plan (same generation key and wrist sensor) are dropped | choice |
| R2 | Determinism | Every chunk has its own `SeedSequence` (E16). Results are merged in task order, and the B5 pooling only sums integer counts, so B3, B5, B5p, `B5_cell` and both tunings do not depend on the number of worker processes. Tested with 1 and 2 workers on a plan outside R where three variants share a cell | spec |
| R3 | Guard | Every unit that `check_prereg` refuses stops the run before any process starts: rho < 3 with realistic noise, which includes all of R and any measured or synthetic error file. The exception is `--confirm-prereg` together with `git tag -l prereg/g0` listing the tag and `git cat-file -t` showing it is annotated; generation re-checks it. A refusal prints "refused: ..." and exits with 2. `--errors` together with `--config zero_noise`, `--config huge_axial` or `--bench` stops with "--errors goes on the prior configuration only ..." and exit code 1. A missing or malformed error file stops with "--errors <path>: <reason>" and exit code 1, before planning | spec (README section 9; ADR-070 D11) |
| R4 | Error model | `--errors PATH` reads `measured_errors.json` with `sim.g0.measured.load_measured` and puts it on the prior configuration (`MeasuredErrors.sim_config`). The variants apply on top (robot-side x0.75 / x1.25, Student-t, angle 0-90, RGB-only). The file's sha256 enters every configuration hash, hence every random stream. Without `--errors` the prior error model (est.) is used. Outputs carry the file's status and the first 12 hex digits of its sha256. A `synthetic` file is labelled "not measured on the robot ... not a G0 statistic", and its summaries say "mean over the run's cells (not a G0 statistic)" | spec (ADR-070 D12) |

### Measured outside R (simulator, prior error model or sanity configurations)

* **Zero noise** (0.10 m/s, sigma 25 mm, 1,000 evaluation episodes per cell, purpose
  `smoke`, and 300 tuning episodes; re-measured with the W11 table check): B5 and B5p
  make 0 wrong picks at rho = 1.0 and 1.5 (B5 with per-cell tuning on those 300 episodes,
  before the pooled tuning of ADR-070 D3, not re-measured: sigma_iso 11.3 and 8.0 px; B5
  misses 24 and 11 of 1,000). B3 makes 53 (rho = 1.0) and 15 (rho = 1.5) wrong picks, all lock
  errors: at its lock frame the target was undetected (47 and 15; a twin in front of a
  mostly hidden target) or detected but partly occluded, so that its visible centre had
  moved off the projected centre that B3's prediction equals at zero noise (6 and 0); no
  wrong pick had a fully visible target at the lock frame and none came from a later
  track switch. B5p misses 199 and 85 of 1,000: with the 1 px floor, the visible-centre
  shift of a partly occluded target (P50 11 px) falls outside the gate.
* **Huge axial noise** (`SimConfig.huge_axial(0.2)`, 400 episodes): share of wrong picks
  among non-miss acts B3 49.7 % and B5 at a fixed sigma_iso = 256 px (not tuned) 47.0 % at
  rho = 1.0
  (first-order values 47 % and 46 %); 55.6 % and 53.4 % at rho = 1.5 (first-order 46 % and
  44 %; estimates that fall behind the W camera become misses, which removes one tail).
  B5p is outside the first-order regime there (README M2 switches to the unscented
  transform above eta = 0.1; at G0 B5p is first order, ADR-070 D5, the switch is WP2.8) and
  mostly misses (321 of 400 at rho = 1).
* **Smoke grid** rho 3.0 and 4.0 x sigma 20 / 25 / 30 mm x 3 speeds (18 cells, 1,000
  evaluation and 1,000 tuning episodes each, prior noise; re-measured with the W11 table
  check and the O3b outputs). Re-measured with B5 tuned per (sigma_z^G, speed) group
  pooled over rho 3.0 and 4.0 (2,000 tuning episodes per group; ADR-070 D3). Mean over
  these cells: WTR B3 5.26 %, B5 0.60 %, B5p 0.09 %; MR 0.02 / 0.64 / 0.78 %. Pooled
  sigma_iso is 64 px in 5 of 9 groups (all sigma levels at 0.05 m/s; sigma 30 mm at 0.10
  and 0.20 m/s) and 45.3 px in 4 (sigma 20 and 25 mm at 0.10 and 0.20 m/s). The diagnostic
  `B5_cell` (per-cell tuning, the former B5) gives WTR 0.66 % and MR 0.38 %, with sigma_iso
  64 px in 16 cells and 45.3 px in 2 (rho 3.0, sigma 20 mm, 0.10 and 0.20 m/s). The pooled
  value differs from the per-cell value in 6 of 18 cells. At sigma 25 mm and 0.10 m/s both
  cells alone pick 64 px but the pooled counts pick 45.3 px: the 1-point MR guard admits
  45.3 px on the pooled rates (22 misses in 2,000 episodes, 1.1 %, against the lowest
  0.2 %) but not in the rho 3.0 cell alone (13 in 1,000, 1.3 %, against 0.2 %), and 45.3 px
  has fewer pooled wrong picks (8 vs 11). Unchanged by the pooling: B3, B5p, the shares of
  tr S and the handoff-distance figures. Shares of tr S at t_0: ledger 96.1 %, FK 1.9 %, Y 1.1 %, X 0.56 %, detection 0.35 %, latency < 0.01 %.
  Handoff distance: mean 0.199 m; B3's WTR (mean over cells of the per-cell bin WTR)
  21.7 % below 0.15 m (134 episodes: the target became visible only late in the
  approach), 4.6 % at 0.15-0.20 m (10,029), 5.2 % at 0.20-0.25 m (6,977), 3.9 % at
  0.25-0.30 m (779), 11 episodes beyond 0.30 m, and 95 % in the 70 episodes without t_0.
  B3's errors are lock errors: at rho = 3.0, sigma 30 mm, 0.10 m/s (1,000 episodes,
  purpose `smoke`) all 87 wrong picks were committed at the lock frame (3 of them with the
  target undetected there), none by a later track switch; at the pre-pose (0.17-0.24 m
  from the fruit) a 20-30 mm G error along the G ray moves the projected estimate by tens
  of pixels.

### Runtime (measured on this 4-core container)

`python -m sim.g0.run --bench --bench-n 500` (single process, ms per episode; the slower
case per speed is used for the projection):

| Stage | rho 3.0, prior noise: 0.05 / 0.10 / 0.20 m/s | rho 1.0, zero noise: 0.05 / 0.10 / 0.20 m/s |
|---|---|---|
| generation | 4.70 / 3.33 / 4.05 | 6.98 / 4.87 / 3.82 |
| B3 | 0.39 / 0.22 / 0.13 | 0.52 / 0.29 / 0.19 |
| B5 tuning sweep (15 values), RGB-D | 1.71 / 1.08 / 0.55 | 2.49 / 1.42 / 1.06 |
| B5, RGB-D | 0.17 / 0.09 / 0.05 | 0.24 / 0.13 / 0.08 |
| B5p, RGB-D | 2.05 / 1.56 / 0.84 | 2.84 / 1.22 / 0.81 |

RGB-only B5 and B5p cost about the same or less; tr S terms and scoring < 0.03 ms.
Projection for the full grid with all 9 variants (273 units, 6.0 M episodes: 20,000
evaluation + 2,000 tuning per unit): 12.9 CPU hours (generation 8.8, B5p 3.0, B3 and tr S
0.5, B5 tuning 0.3, B5 0.3), i.e. 3.2 hours on 4 worker processes at ideal scaling.
Measured throughput of the full pipeline on 18 cells at rho = 3-4 with 4 workers: 36,000
episodes in 56 s (643 episodes/s, parallel efficiency 0.91), so about 3.5 hours for the
full run; peak memory about 330 MB per worker (1,000-episode chunk at 0.05 m/s, both wrist
sensors). Cost inside R may differ (more occlusion); the zero-noise rho = 1.0 case is the
proxy. Re-measured in the review (same container, after the W11 table check and the O3b
outputs): `--bench --bench-n 300` projects 10.5 CPU hours (generation 7.1, B5p 2.5, B3 and
tr S 0.6, B5 tuning 0.25, B5 0.18), 2.6 hours on 4 workers at ideal scaling; the 18-cell
smoke grid ran 36,000 episodes in 49.7 s (724 episodes/s, parallel efficiency 0.91), about
2.3 hours for the 6.0 M episodes of the full run; 3 cells at rho = 3.0, sigma 30 mm with
the RGB-only variant (12,000 episodes, fewer tasks than workers at the end) ran at 490
episodes/s (efficiency 0.73), about 3.4 hours. The full grid with all variants is feasible
on this container: 2.3-3.5 hours on 4 workers (est. from cells outside R).

With the pooled B5 tuning (ADR-070 D3), B5 runs at up to 753 sigma_iso values per
evaluation chunk index instead of 318 (R1). `--bench --bench-n 300` (this container)
projects 10.7 CPU hours: generation 7.0, B5p 2.5, B3 + tr S + scoring 0.54, B5 tuning 0.26,
B5 0.44 (upper bound), i.e. 2.7 hours on 4 workers at ideal scaling. The smoke grid with the
pooled tuning ran 36,000 episodes in 43.1 s on 4 workers (835 episodes/s, parallel
efficiency 0.90).

### Known limitations of the baselines and outputs

* B3 errs at zero noise (1.5-5.3 % at rho 1.5 and 1.0, B3-1): it locks while the target
  is undetected or partly occluded. README section 9's sanity test, as reworded for
  ADR-070 D2, states exactly this, and a weak B3 cannot raise W* = min(B3, B5) (SC6).
* B5's MR guard (B5-3, ADR-070 D4) and B3's lock frame (B3-1, ADR-070 D1) change W*; they
  are fixed when the owner accepts ADR-070 before the tag.
* B5 uses one sigma_iso for every rho level of a group (B5-3), so a cell can be evaluated
  away from its own best value; the per-cell choice (`B5_cell`, O1b) is reported but never
  decides.
* B5p uses the first-order M2 projection only (ADR-070 D5; the unscented-transform switch
  is WP2.8), so W*_prop is a first-order statistic. From the second iteration on, B5p
  scores a matched pair with S^ind, which overstates its covariance (ADR-071 E2, kept for
  G0; a leave-one-out update is a WP5 ablation).
* Under the prior error model the decision is provisional. With `--errors` and a file of
  status `measured` it is not provisional, but the runner cannot check that the errors
  were measured by day 8 (the memo sets that input). A `synthetic` file gives no decision.
  README's inflation procedure is a screen only (`decision.nis_screen`); the rescaling is
  not automated.
* Harmful vs benign swaps are not simulated (README section 9: the simulator reports total
  WTR and MR).
