# G0 runbook: from ordering (day -21) to the decision (day 14)

> **Status on 2026-12-15: planned; nothing in this runbook has been run.** No part has been
> ordered, no hardware exists, nothing has been measured, and the simulator has not been run on
> the realistic region R. This file is an operating checklist, not a pre-registration: what binds
> the decision is the annotated git tag `prereg/g0` (draft: [docs/prereg/g0_draft.md](../prereg/g0_draft.md);
> the tag does not exist yet). The [README](../../README.md) is canonical; where this runbook and
> the README disagree, the README wins and the disagreement goes into an issue (README §18).
> Chinese translation: [G0_runbook_zh.md](G0_runbook_zh.md); where the two differ, this
> English version wins.

## Contents

0. [How to use this runbook](#use)
1. [Timeline at a glance](#timeline)
2. [Code status](#code)
3. [Days -21 to 0: order, then prepare while parts ship](#days-m21-0)
4. [Day 0: pre-register](#day-0)
5. [Days 1-4: maps under the prior error model; assemble the SO-101](#days-1-4)
6. [Days 5-7: bring-up and measurements](#days-5-7)
7. [Day 8: DROID check and the day-8 rule](#day-8)
8. [Day 9: layouts and ground truth](#day-9)
9. [Days 10-11: 20 real approaches](#days-10-11)
10. [Day 12: replay, NIS and inflation](#day-12)
11. [Days 13-14: final maps and the decision](#days-13-14)
12. [Decision rules](#decision)
13. [Deviations](#deviations)
14. [Data to record](#data)
15. [What the owner must decide or do](#owner)

## <a name="use"></a>0. How to use this runbook

- There is one section per row of the README §9 day table, in the same order. Each lists inputs,
  steps (checkboxes), the code to run, acceptance checks with their thresholds, what to record,
  safety steps and outputs.
- Labels: **exists** means the code is in this repository and has been tested on synthetic or
  fake data only; **planned** means it is not written yet; **est.** marks a number that was not
  measured on this robot; **UNVERIFIED** marks a vendor fact that nobody has checked; **runbook
  proposal** marks a procedural detail that the README leaves open and that the owner must
  confirm (and pre-register where it touches the decision, see [§15](#owner)).
- Days: day 1 is the first day of G0, once the parts have arrived (README §9). With the
  indicative start of README §10 (day 1 = Monday 2027-01-04), day 0 = 2027-01-03, day 14 =
  2027-01-17 and the G0 review is held on Monday 2027-01-18. README §10's Gantt bar "Order parts"
  runs 22 days from 2026-12-13 (days -21 to 0 inclusive). Every date shifts one-for-one with the actual start (README §10).
- Roles: the *owner* (project lead), the *operator* (runs the rig; may be the owner), the *second
  person* (at the e-stop for first motions, README §17) and the *annotator* (day 12). The
  repository is public until its owner makes it private: write roles or pseudonymous IDs, never
  names or personal data (README §17, ADR-007).
- Commands run from the repository root with the project virtualenv (`.venv/bin/python`). Raw
  data live under the local `dpt-data/` root and never in git (README §5 and §12; `.gitignore`).
- Safety: no powered motion before the M0.8 lite checklist is signed:
  [docs/safety/m0_8_lite_checklist.md](../safety/m0_8_lite_checklist.md) (Chinese:
  [m0_8_lite_checklist_zh.md](../safety/m0_8_lite_checklist_zh.md)).
- Parts: [hardware/bom_g0.csv](../../hardware/bom_g0.csv).

## <a name="timeline"></a>1. Timeline at a glance

| Day (indicative date) | README §9 work (planned) | README §9 output | Section |
|---|---|---|---|
| -21 to 0 (from 2026-12-13 to 2027-01-03) | while parts ship: simulator skeleton, capture layer with metadata checks, joint BA with bootstrap, tested on synthetic sessions until recordings exist, sidecar-only recorder | code ready before hardware arrives | [§3](#days-m21-0) |
| 0 (2027-01-03) | tag `prereg/g0`: τ, R, simulator spec, decision table, override rule, W*_prop | tag | [§4](#day-0) |
| 1-4 (2027-01-04 to 01-07) | numpy Monte Carlo simulator with B3, B5 and B5p; printed SO-101 parts assembled in parallel | maps under a prior error model | [§5](#days-1-4) |
| 5-7 (2027-01-08 to 01-10) | SO-101 bring-up with LeRobot; D405 on the official wrist mount and G on a tripod at 0.6 and 1.5 m, capture verified (USB 3, per-frame metadata); intrinsics check; X and Y from the joint BA (fit on 60 % of poses, residuals on 40 %); motion-correlation latency for W (the LED box moves to WP1); G fruit-centroid depth σ at 0.6 and 1.5 m; FK error from about 50 static poses against FK-free board PnP | measured Σ_q, Σ_X, Σ_Y, δ, σ_δ, G depth σ | [§6](#days-5-7) |
| 8 (2027-01-11) | DROID check, time-boxed to one day | sets the Student-t variant | [§7](#day-8) |
| 9 (2027-01-12) | 4 twin layouts of fiducial-marked artificial fruit; harmful twins planted; V1 survey; a ChArUco board behind the layout gives the GT wrist pose by PnP | layouts and GT | [§8](#day-9) |
| 10-11 (2027-01-13 and 01-14) | 20 real approaches, approach-only, stopping at pre-grasp, 2 speeds: 16 in R, 8 of them next to a planted harmful twin; 4 controls | `v0_pilot` | [§9](#days-10-11) |
| 12 (2027-01-15) | human-clicked fruit centres in W and G refined by SAM 2.1 masks, replayed by B3, B5 and B5p; human ID labels; NIS against the simulator's S; inflation rule | real counts, calibrated simulator | [§10](#day-12) |
| 13-14 (2027-01-16 and 01-17) | final maps under measured errors, all robustness variants, decision table; 20 s video, 5 slides, memo tagged `g0/decision` | decision | [§11](#days-13-14) |

The G0-lite list of README §5 is due by day 8; if the SO-101 errors are not measured by then, the
provisional rule applies ([§7](#day-8)).

## <a name="code"></a>2. Code status (2026-12-15)

Nothing below has run on hardware. "Exists" code is unit-tested on synthetic or fake data.

| Need (README) | Code | Status |
|---|---|---|
| Simulator: world, episodes, B3, B5, B5p, scoring, variants, reports, decision table | `sim.g0` (`python -m sim.g0.run`), specification [sim/g0/SPEC.md](../../sim/g0/SPEC.md) | exists; prior error model, or a `measured_errors.json` read with `--errors`; never run on R |
| Pre-registration guard | `sim.g0.config.check_prereg`, runner flag `--confirm-prereg` | exists |
| Decision table, override, NIS screen | `sim.g0.decision` (`decide`, `override_fires`, `nis_screen`) | exists |
| Measured errors as simulator input (bootstrap of the days 5-8 measurements) | `sim.g0.measured` (`load_measured`, `measured_dict`, `write_measured`, `MeasuredErrors.sim_config`), runner flag `--errors`; `calib.json` field `covariance.bootstrap_samples` | exists (ADR-070 D12); tested on synthetic files only |
| Glue that writes `measured_errors.json` from `calib.json`, the FK tier-0 result, the latency estimate and the G depth points | none | planned (outside the code hash) |
| Inflation step (rescale and re-run) | knobs `ErrorConfig.g_depth_a/b`, `g_scale`, `scale` | planned as automation; manual until then |
| SO-101 kinematics, nominal D405 mount, look-at IK | `dpt.platform.so101`, [hardware/so101/mount_d405.yaml](../../hardware/so101/mount_d405.yaml) | exists (nominal X is est.) |
| Pre-poses, approach paths, reach study | `dpt.platform.reach` (`python -m dpt.platform.reach`) | exists; the CLI uses the nominal X (an option for a measured X is planned) |
| M2 projection and S; M5 stage 1 (B5, B5p) | `dpt.prior`, `dpt.assoc` | exists |
| Capture layer and day-5 checks | `dpt.platform.capture`, `python -m dpt.platform.capture.day5` | exists; never run on a camera; Orbbec backend UNVERIFIED |
| Sidecar-only recorder | `dpt.platform.recorder`, `python -m dpt.cli.record` | exists; cameras G and W only; fake joints only |
| LeRobot SO-101 joint reader (request and response times) | `--joints lerobot` exits with code 4 | planned; LeRobot is not a dependency yet |
| Joint BA, bootstrap, acceptance, FK tier 0, `calib.json` | `dpt.platform.calib` (`calibrate`, `fk_tier0_from_measurements`); synthetic demo `python -m dpt.platform.calib` | exists; tested on synthetic sessions only |
| Recorded calibration frames to `CalibData` (detection per frame, pose bookkeeping) | `dpt.platform.calib.boards.detect_board`, `solve_pnp` exist | glue planned |
| Intrinsics held-out check | board detection exists | planned |
| M0.4-a motion-correlation latency; joint read rate (M0.4-f) | none | planned |
| G fruit-centroid depth σ | none | planned; the procedure is pre-registered under [O11a](#owner) (the draft proposes a default) |
| D405 envelope, 3 speeds x 2 distances | none | planned |
| Arm controller: speed limits, step clips, keep-out boxes, heartbeat watchdog, rest pose, event marks | none | planned |
| V1 capture, tag survey, GT board pose | `detect_board`, `solve_pnp` exist | planned |
| Click annotation with SAM 2.1 refinement | none | planned; SAM 2.1 not installed |
| Real-data replay of B3, B5 and B5p; NIS of real residuals | simulator baselines, `dpt.prior`, `dpt.assoc` exist | adapter planned |
| DROID check | none | planned |
| CI running the sanity tests | none (no `.github/`) | planned |
| G0 kinematic dry run of new motions on the pinned URDF (README §17): joint limits, keep-out boxes, minimum height | `dpt.platform.so101` (`fk`, `within_limits`); `dpt.platform.reach.plan_approach` checks joint limits and a 0.02 m height floor (est.) along approach paths | partly exists; the keep-out-box check and a minimum-height check over whole trajectories are planned (new module `dpt.platform.safety`, outside the code hash) |
| MuJoCo dry run of new motions | none | planned (WP1.10) |

The analysis-code hash that the tag records (`python -m sim.g0.run --code-hash`) covers the
simulator's import closure inside the repository and the data files it reads (ADR-070 D11):
`sim/__init__.py`, `sim/g0/*.py`, `dpt/__init__.py`, `dpt/core/*.py`, `dpt/prior/*.py`,
`dpt/assoc/*.py`, `dpt/platform/__init__.py`, `dpt/platform/so101.py`, `dpt/platform/reach.py`,
`hardware/so101/so101_new_calib.urdf`, `hardware/so101/mount_d405.yaml`,
`hardware/so101/README.md` and `sim/g0/conf/*.yaml`. Capture, recorder, calibration and CLI fixes
(`dpt/platform/capture`, `recorder`, `calib`, `dpt/cli`) leave it unchanged. Planned arm-control and safety code goes into new modules that the simulator never imports (`dpt.platform.safety` for the dry-run checks, `dpt.platform.arm` for the controller and its watchdog), never into `so101.py`, `reach.py` or `dpt/platform/__init__.py`, so writing it after the tag changes no hashed file.
`tests/sim/test_run.py` fails if a run imports or reads a repository file outside it
([O12](#owner)).

**Runner behaviour (`python -m sim.g0.run`).**

- `--errors <path>` works only with the default `--config prior`. With `--config zero_noise`,
  `--config huge_axial` or `--bench` the runner stops with a message and exit code 1; a missing
  or malformed file stops with "--errors <path>: <reason>" and exit code 1.
- A plan with a cell whose σ_z^G is not above the G depth floor a of σ_z(D) = a + b D^2 (a
  measured a can exceed a planned level, e.g. the 15 mm level of the 15-35 mm variant) stops
  before the guard and before any process starts, with "--errors <path>: the G depth model
  cannot reach sigma_z^G in ..." and exit code 1.
- Every run of R (the default grid), with or without `--errors`, prints "refused: ..." and exits
  with code 2 unless `--confirm-prereg` is given and an annotated `prereg/g0` tag exists.
- `summary.json` meta holds "errors" (status, sha256, path, stds, latency, G depth fit),
  "error_model", "code_sha256", "code_sha256_globs" and the "python", "numpy", "scipy" and
  "pyyaml" versions ("matplotlib" with `--png`); path arguments are recorded as
  repository-relative paths or file names. With an error file the variant configuration hashes
  differ from the prior ones.
- The runner computes a decision only for the base 45-cell grid in R: provisional under the prior
  model; not provisional with a file of status "measured" (`decision.error_model` names the
  file); never for a "synthetic" file.
- B5 is tuned once per σ_z^G level, speed and wrist sensor, pooled over ρ (ADR-070 D3). The
  console prints a `B5_cell` diagnostic line (per-cell tuning) under each variant, and the
  output `README.txt` states that it never enters W* or the decision.

## <a name="days-m21-0"></a>3. Days -21 to 0: order, then prepare while parts ship

README §9 row "-21 to 0": *while parts ship: simulator skeleton, capture layer with metadata
checks, joint BA with bootstrap, tested on synthetic sessions until recordings exist, sidecar-only
recorder.* Output: *code ready before hardware arrives.*

### 3.1 Day -21: order the G0 kit (WP0.1)

**Inputs.** [hardware/bom_g0.csv](../../hardware/bom_g0.csv); README §13 (prices, supply notes);
README §19 open questions "Before ordering parts".

**Steps.**

- [ ] Settle the decisions that change what is ordered: [O1-O9](#owner) (start date, servo
      voltage, G camera, V1 model, USB controllers, lead times and hedges, fruit set and d_min,
      annotation, budget).
- [ ] Order every row with status "to order" (and "to order after a decision" once decided); the
      D405 first (README §13 supply notes; risk R4).
- [ ] Keep the order records (date, vendor, price paid, promised delivery) outside the public
      repository: they hold addresses and names.
- [ ] If a promised delivery is later than day 1, G0 shifts as a block (risk R19); do not start
      G0 with missing parts.

**Budget.** The README §13 rows that contain a G0 item, taken whole, sum to about 1,280-2,140 USD
(est.; computed from README §13). The whole rows include the V2 camera, potted strawberries and
an LED panel, so the sum overstates G0 slightly; the laptop, small items, spares, shipping and tax
are excluded. Only the SO-101 parts total (229.88 USD) is verified.

**Output.** Orders placed, deliveries expected by day 1.

### 3.2 While parts ship: code ready before hardware arrives

**Steps.**

- [ ] Simulator (exists): run the unit and sanity tests, `.venv/bin/python -m pytest tests/sim`.
      The CLI equivalents are allowed before the tag:
      `.venv/bin/python -m sim.g0.run --config zero_noise` and `--config huge_axial` (`--n` and
      `--tune-n` shrink a quick check); the runtime benchmark outside R is `--bench`.
- [ ] Measured-error input (exists; ADR-070 D12): dry-run the error-file path outside R with the
      synthetic example,
      `.venv/bin/python -m sim.g0.run --errors tests/sim/data/measured_errors_synthetic.json --rho 3.0 4.0 --sigma-mm 20 25 30 --speed 0.05 0.10 0.20 --n 1000 --tune-n 1000`.
      Its outputs are labelled as a synthetic error file (sha256 `d6498b8c102d`...), not measured
      on the robot, and say "decision not computed".
- [ ] Capture layer and recorder (exist): exercise them with fake devices,
      `.venv/bin/python -m dpt.cli.record --fake` (exit code 0), and check that the faults fire,
      `.venv/bin/python -m dpt.cli.record --fake --fake-faults drops,usb2,clock_step` (exit code 1).
- [ ] Joint BA with bootstrap (exists): `.venv/bin/python -m dpt.platform.calib --out <scratch>/calib.json`
      runs the synthetic demo. README §9 has it tested on synthetic sessions until recordings
      exist, so the first real session (days 5-7) is its first real test. Say so in the memo.
- [ ] Planned code, ordered by the day that needs it; each item must exist and be tested with
      fake or synthetic data before that day:
  - day 5: LeRobot joint reader with request and response times; arm controller with speed
    limits, joint and end-effector step clips, keep-out boxes, heartbeat watchdog, rest pose and
    event marks; the kinematic dry-run check of planned trajectories (keep-out boxes, minimum
    height; README §17); recorded-frames-to-`CalibData` glue; intrinsics check; M0.4-a estimator; G depth
    σ script; FK pose capture; envelope script;
  - day 8: DROID tool;
  - day 9: V1 capture, tag survey, V1-to-G calibration, GT board pose; reach check with a measured X;
  - day 12: click tool with SAM 2.1 refinement; real-data replay of B3, B5 and B5p; NIS;
  - days 13-14: glue that writes `measured_errors.json` from `calib.json`, FK tier 0, the
    latency estimate and the G depth points (the loader and `--errors` exist); inflation
    procedure.

  The measured-error input exists before the tag (ADR-070 D12). The other analysis items
  (replay, NIS, inflation) change the decision too: their definitions are pre-registered under
  [O11e-f](#owner), and their code is written before day 12, outside the code hash
  ([O12](#owner)).
- [ ] Rig plan (runbook proposal): a sketch of the table with the robot base clamped, the plant
      0.25-0.30 m in front of the base along +x_B, G pitched down 20-35 deg and to the side of the
      W approach so that the angle between the W viewing ray at handoff and the G optical axis is
      about 40-80 deg (G is then about 40-110 deg in azimuth from the W approach direction, P5-P95
      of the simulated scenes, est.), the anchor board fixed to the table, visible to G and
      reachable by W (README §5 placement), V1 behind the plant, the taped robot zone, the drop
      zone and the cable routes.
- [ ] Reach study with the nominal mount (WP0.3; exists): `.venv/bin/python -m dpt.platform.reach`
      (defaults: plant points at x = 0.25, 0.275 and 0.30 m, heights 0.05-0.25 m, 2,000 viewing
      directions each, 0.15 m standoff; about 46 s on the development container). It shows which
      viewing directions are IK-feasible with the nominal X (est.).
- [ ] Safety preparation: read the M0.8 lite checklist; arrange the second person; plan the e-stop
      wiring, padding and tape.

**Output.** Code ready as far as it exists; a dated list of the planned items with the day that
needs each.

## <a name="day-0"></a>4. Day 0: pre-register (WP0.2)

README §9 row "0": *tag `prereg/g0`: τ, R, simulator spec, decision table, override rule,
W\*_prop.* README §8 adds the analysis-script hash and places the tag before any real approach.
Output: *tag.*

**Inputs.** [docs/prereg/g0_draft.md](../prereg/g0_draft.md) (draft), [sim/g0/SPEC.md](../../sim/g0/SPEC.md),
the committed code, [DEVIATIONS.md](../../DEVIATIONS.md) (empty template).

**Steps (owner).**

- [ ] Accept ADR-070 with the draft ([O10](#owner)) and settle the draft's open items (its §10.2:
      the W*_prop cap, the acceptance of ADR-070, and the real-data items of [O11](#owner)); record
      each answer in the draft.
- [ ] Code-hash scope: decided (ADR-070 D11, [O12](#owner)); nothing to choose.
- [ ] Commit the code; run `.venv/bin/python -m pytest`; every test passes.
- [ ] Fill in the freeze identifiers from the committed tree: `sha256sum sim/g0/SPEC.md`,
      `SimConfig().generation_hash()` and `.venv/bin/python -m sim.g0.run --code-hash`.
- [ ] Change the draft's status line from draft to frozen, and the status of ADR-070 in README §19
      (English and Chinese) from proposed to accepted, in the same commit.
- [ ] Create the annotated tag on that commit (signed if a key is set up) and push it:
      `git tag -a prereg/g0 -m "<summary, code hash, configuration hash>"`, then
      `git push origin prereg/g0`. Pre-registration tags are never moved (README §12).
- [ ] Check: `git tag -l prereg/g0` lists the tag; the runner still refuses R without
      `--confirm-prereg` (exit code 2) and runs with it.

**The guard.** The runner refuses every cell with ρ < 3 and realistic noise (all of R) unless
`--confirm-prereg` is given and `git tag -l prereg/g0` lists the tag; generation re-checks that
`prereg/g0` is an annotated tag (a lightweight tag does not unlock it). Allowed without the tag:
ρ ≥ 3 cells (with or without `--errors`), `--config zero_noise`, `--config huge_axial`, `--bench`
and `--code-hash`. An error file is realistic noise, so R stays refused with `--errors` too. Never work
around the guard (for example by editing it or the cells): such a run would break the
pre-registration.

**From now on** every change to a frozen item, to `sim/g0/SPEC.md`, to the simulator
configuration or to the hashed code goes into `DEVIATIONS.md` before any analysis that uses it
([§13](#deviations)).

**Output.** Tag `prereg/g0`.

## <a name="days-1-4"></a>5. Days 1-4: maps under the prior error model; assemble the SO-101

README §9 row "1-4": *numpy Monte Carlo simulator with B3, B5 and B5p; printed SO-101 parts
assembled in parallel.* Output: *maps under a prior error model.*

### 5.1 Simulator (WP0.3)

- [ ] Confirm the tag exists (`git tag -l prereg/g0`).
- [ ] Run the grid with every robustness variant under the prior error model:
      `.venv/bin/python -m sim.g0.run --variant all --png --confirm-prereg`.
      Projected cost: about 10-13 CPU hours, about 2.3-3.5 h with 4 worker processes (est.;
      projected from benchmarks outside R on the 4-core development container, SPEC.md
      "Runtime"; the cost inside R may differ). Outputs go to
      `sim/g0/out/<UTC stamp>/` (ignored by git): summaries (JSON and CSV), `cell_results.json`,
      PNG maps, the pooled B5 tuning curves (`b5_tuning.csv`), the per-cell diagnostic `B5_cell`
      (`b5_tuning_cell.csv`; never used for W*) and the run metadata (code hash, git head,
      whether the tag was listed, library versions).
- [ ] Label every output "prior error model (est.), provisional". These are not the decision maps:
      the decision uses the measured errors (days 13-14).
- [ ] Read the error-term shares of tr S (runbook proposal): they show which measurement of days
      5-7 matters most.

**Acceptance.** The sanity tests pass in the tagged commit (README §9, ADR-070 D2): zero noise
gives WTR = 0 for B5 and B5p; B3, which has no gate, errs at zero noise only when the target is
undetected or partly occluded at its lock frame; huge axial noise with the twins separated in
depth drives WTR toward 50 %. The WP0 definition of done asks for them in CI (CI is
planned, [O14](#owner)).

### 5.2 Assembly (WP0.4), unpowered

- [ ] Unpack and check against the BOM; check vendor specs on arrival (M0.1): D405 mass, field of
      view and range (UNVERIFIED until then); servo voltage against the supply label.
- [ ] Print the SO-101 parts and the D405 holder (`Wrist_Roll_D405_Holder` replaces the wrist-roll
      follower part; files and hashes in `hardware/so101/mount_d405.yaml`).
- [ ] Assemble follower and leader as in the upstream SO-ARM100 instructions; set servo IDs and run
      the LeRobot calibration (LeRobot at a pinned commit is a planned dependency, [O15](#owner)).
- [ ] Mount the D405 upright on the holder (camera up away from the gripper, USB-C on the camera's
      left; `mount_d405.yaml` step 3b) with 2 x M3 screws (length est. M3 x 8; a longer screw can
      bottom out).
- [ ] Route the wrist cable with service loops at each joint, strain relief and clips; with torque
      off, turn `wrist_roll` by hand and record the range the cable allows.
- [ ] Witness marks on the mount screws and cable clips; photos with no people in frame.
- [ ] Wire the latching e-stop so that it opens a contactor on the follower's servo supply
      (README §17).
- [ ] No powered motion yet: it starts after the M0.8 lite checklist on day 5.

**Outputs.** Maps under the prior error model (provisional); follower and leader assembled.

## <a name="days-5-7"></a>6. Days 5-7: bring-up and measurements (WP0.4-WP0.7)

README §9 row "5-7" (see [§1](#timeline)). Output: *measured Σ_q, Σ_X, Σ_Y, δ, σ_δ, G depth σ.*
G0-lite items due by day 8 (README §5): the 10-min load check; USB 3 enumeration and per-frame
metadata for the D405 and G; factory intrinsics with a held-out check; BA from ≥ 20 W and ≥ 12 G
flag views with n_boot = 200; motion-correlation latency for W (M0.4-a); G fruit-centroid depth σ
at 0.6 and 1.5 m; a tier-0 FK model from 40-60 poses; a 3 speeds x 2 distances D405 envelope;
sidecars for the 20 approaches; e-stop, limits and a checklist before first motion.

**Safety for all of days 5-11:** the pre-session checklist at the start of every session; ≤ 0.3 m/s
everywhere, ≤ 0.1 m/s within 0.1 m of the plant, ≤ 0.05 m/s for the first runs of any new trajectory
family; first runs with the plant (layout) removed and two people present, one at the e-stop
(README §17). G0 rule (README §17): new motions are first dry-run kinematically on the pinned URDF
(joint limits, keep-out boxes, minimum height); scripted motion waits for the heartbeat watchdog,
and until it exists the arm moves only by teleoperation with the leader arm, with the e-stop
manned. The latency excitation (6.6), the envelope runs (6.9) and the approaches ([§9](#days-10-11))
are scripted, so the watchdog is needed by day 5; calibration and FK poses can be reached by
teleoperation (runbook proposal). Every stop, near miss or damage goes into the safety log in
`docs/safety/`.

### 6.1 First powered motion (WP0.4)

- [ ] Sign the M0.8 lite checklist with the second person present.
- [ ] First powered motion with the layout absent, two people, ≤ 0.05 m/s; by teleoperation with
      the leader arm unless the watchdog exists (README §17).
- [ ] Check the joint mapping: LeRobot joint readings against URDF q (sign and zero) at a few poses
      at low speed. IK, FK error and the simulator use URDF radians (README §4); the mapping is
      UNVERIFIED until this check.
- [ ] Define and record the rest pose; normal shutdown moves to it before torque off, because
      LeRobot disables torque on disconnect by default (README §17).

### 6.2 Load check, 10 min (G0-lite, M0.1)

- [ ] Weigh the wrist payload: D405, holder, cable drag and, for calibration poses, the flag board
      with its adapter. README §5: D405 + mount + cable drag about 75-90 g (est.) against a
      150 g payload (third-party, UNVERIFIED).
- [ ] 10 poses including full extension, full payload, 10 min, safety glasses on.
- [ ] Pass (runbook proposal for the lite check): no overload, voltage or temperature protection
      event; sag reported against the command and against encoder FK. The ≤ 2 mm, 30-min criterion
      belongs to the full M0.1 test (WP1).
- [ ] On failure, README §5 lists the path (lighter mount, UVC fallback, 12 V servos, then the
      Lite 6): owner decision, reported in the memo.

### 6.3 Capture verification (day 5, WP0.6)

- [ ] Host: stock Ubuntu 24.04 kernel; USB autosuspend off (for example the kernel parameter
      `usbcore.autosuspend=-1`; `/sys/module/usbcore/parameters/autosuspend` reads -1); chrony slews
      and never steps during sessions (check `makestep`; ADR-027); pyrealsense2 as pinned in
      `uv.lock` (2.59.2.11152).
- [ ] Each depth camera on its own USB 3 controller, no hubs (README §5): `lspci` lists the xHCI
      controllers, `lsusb -t` and `readlink -f /sys/bus/usb/devices/usbN` show the controller of
      each bus. This settles the laptop-or-desktop open point ([O5](#owner)) on the real machine.
- [ ] `.venv/bin/python -m dpt.cli.record --list-devices` lists the RealSense devices with serials.
- [ ] Day-5 checks per camera (exit code 0 iff every gating check passed):

  ```bash
  .venv/bin/python -m dpt.platform.capture.day5 --camera wrist --serial <D405 serial> \
      --reference-distance-m <d> --out dpt-data/sidecar/day5_wrist.json
  .venv/bin/python -m dpt.platform.capture.day5 --camera global --serial <G serial> \
      --reference-distance-m <d> --out dpt-data/sidecar/day5_global.json
  ```

  `<d>` is the distance from the camera to a flat target filling the central image region,
  measured independently (for example by ChArUco PnP). For a Gemini 336 add `--backend orbbec`
  (auto exposure only). The fixed exposures (`--exposures-us`, default 2000, 8000, 2000,
  8000 µs) are converted to each sensor's option unit: µs on the stereo module, 100 µs on the
  D435i colour sensor (librealsense source; UNVERIFIED on the device, checked as RS-A3); the
  report lists the values read back.
- [ ] If per-frame metadata are missing on the stock kernel: the librealsense kernel patch or an
      RSUSB-backend build (README §5), then repeat. Frames without metadata are flagged and kept out
      of timing-critical use.
- [ ] Test recording, 20 s:
      `.venv/bin/python -m dpt.cli.record --seconds 20 --wrist-serial <s> --global-serial <s> --joints none`
      (exit codes: 0 intact and every gating check passed, 1 a gating check failed, 3 integrity
      failed, 4 the recording could not run). Repeat with the joint reader once it exists.
- [ ] G colour resolution (README §5: decided on day 5 from the measured encode rate): in the
      test episode's `manifest.json`, `writer.encoder_waits` > 0 means PNG encoding fell behind
      the cameras, and the `counter_gaps` check shows any frame drops. Keep the default
      `--global-color 1920x1080@30` only if both stay clean (more `--workers` may help);
      otherwise record G colour at a smaller `--global-color` mode. Note the choice and the
      measured size per minute with the day-5 reports, and check the disk sizes of README §5
      against it.

**Acceptance (README §5, provisional).** The D405 and G enumerate as USB 3.x; per-frame metadata
present (RealSense: frame counter, frame timestamp, sensor timestamp, actual exposure); expected
timestamp domain; monotonic timestamps; counter gaps < 0.1 %; no `REALTIME - MONOTONIC` step over
1 ms; depth scale read from every device, never assumed (librealsense defaults the D405 to 0.1 mm
units; ADR-031); joint round trip P99 ≤ 5 ms (needs the joint reader). M0.4-f also measures the
achievable joint read rate (a README §19 open question).

### 6.4 Intrinsics check (G0-lite, M0.2)

- [ ] Per camera, about 30-50 ChArUco images at varied poses, 20 % held out; held-out reprojection
      RMS of the factory intrinsics (script planned; board detection exists).
- [ ] Re-calibrate only if the factory held-out RMS exceeds 0.5 px or re-calibration lowers it by
      more than 20 % (README §5).

**Acceptance.** Held-out RMS ≤ 0.5 px for the D405, D435i or Gemini (provisional).

### 6.5 Joint BA: X, Y and their covariance (M0.3)

- [ ] G at placement 1 (0.6 m; pitched down 20-35 deg; to the side of the W approach, about
      40-80 deg between the W viewing ray at handoff and the G optical axis, README §5). Anchor board
      fixed to the table.
- [ ] Record calibration poses: ≥ 20 W views of the anchor and ≥ 12 G views of the flag (G0-lite),
      plus static G views of the anchor; spread the poses over the workspace and reach them from
      both directions of each joint (they are reused for FK in 6.8).
- [ ] Fit with `dpt.platform.calib.calibrate` (exists; synthetic-tested; the glue from recorded
      frames is planned): 60 / 40 pose split, n_boot = 200; write `calib.json` (status measured,
      URDF sha256, code commit, and the transformed bootstrap replicates
      `covariance.bootstrap_samples` that the measured-error file needs).
- [ ] Repeat at every G placement used later (1.5 m; 2.0 m if added): Y = T_G_B changes whenever G
      moves. Test flag detection at 1.5 m first; it is marginal with the default flag size
      (UNVERIFIED, `boards.py`).
- [ ] Per-session checks (README §5): 10 W poses on the anchor (a median chain-residual shift over
      2σ re-runs M0.3); a G anchor pose shift over 1 mm or 0.1 deg updates Y; witness marks; a
      motion-correlation run at start and end (drift over 2 ms flagged).

**Acceptance (README §5, provisional).** FK-free loop through the G anchor board ≤ 0.5 px;
held-out / training RMS ≤ 1.2; Tsai, Park, Daniilidis, Shah, Li and BA agree within 0.5 deg and
3 mm; bootstrap 95 % half-width X ≤ 2 mm and 0.3 deg, Y ≤ 3 mm and 0.2 deg; Gauss-Newton cross-check
trace ratios within 0.5-2 (else the bootstrap covariance is scaled up by the larger ratio, never
down; then the Gauss-Newton floor and the small-sample factor, ADR-071 E3); Δq kept only if it cuts the
held-out error by ≥ 10 %; chain prediction of held-out anchor corners in W reported (median, P95).

### 6.6 W latency by motion correlation (G0-lite, M0.4-a)

- [ ] Sinusoidal joint excitation (0.2-2 Hz, peak about 0.3 m/s) with W on the anchor board. It is a
      new trajectory family and scripted motion (needs the heartbeat watchdog, README §17): first
      runs at ≤ 0.05 m/s, then raise the amplitude.
- [ ] Per-frame PnP against the chain prediction on a 1 ms grid over [-50, 150] ms, golden-section
      refinement and a moving-block bootstrap CI give δ_W; per-frame offsets give
      σ_δ = 1.4826 MAD (an upper bound, M0.4-c). Code planned (capture, recorder, PnP and FK exist).

**Acceptance (README §5, hardware-stamped cameras).** Offset 95 % CI half-width ≤ 2 ms; σ_δ ≤ 2 ms;
W image error from timing at 0.3 m/s ≤ 2 px; counter gaps < 0.1 %; joint round trip P99 ≤ 5 ms. If
jitter is large, README §5 lists the remedies.

### 6.7 G fruit-centroid depth σ at 0.6 and 1.5 m (G0-lite)

- [ ] Use the procedure pre-registered under [O11a](#owner): the README does not fix it, and it
      decides where G stands for the 16 approaches in R. Runbook proposal: artificial fruit on a
      printed jig at known positions relative to the anchor board; G mask centroid and robust depth
      over many frames; report the along-ray error against the board-derived reference (RMSE) and
      the frame-to-frame σ separately (the draft's proposed default, g0_draft §10.2 item 3a). The
      two values become `g_depth.points` of the measured-error file.
- [ ] Apply the README §9 rule: G stands for the R approaches at the distance whose σ is 20-30 mm
      (1.5 m expected); if σ at 1.5 m is below 20 mm, a D = 2.0 m level is added to G0 and to the
      `lab_v1` D levels. Code planned.

### 6.8 FK error, tier 0 (G0-lite, M0.5)

- [ ] About 50 static poses (G0-lite: 40-60), reached from both directions of every joint; wrist
      pose measured FK-free (inside-out: anchor seen by W and G; outside-in: flag seen by G).
- [ ] `dpt.platform.calib.fk_tier0_from_measurements` (exists) gives Σ_FK with its PSD check
      (centred Y term by default, ADR-071 E4); keep `FKTier0.Sigma_FK_psd` (W frame) and the X it
      was computed with for the measured-error file.
      Compute η_FK and the FK r95 at W for the Lite 6 trigger (A) (definitions in README §5; script
      planned).

### 6.9 D405 envelope, 3 speeds x 2 distances (WP0.7, should; may slip to WP1)

- [ ] Levels (runbook proposal): the R speeds 0.05, 0.10 and 0.20 m/s at two distances chosen by
      the owner; report detection recall against static, depth validity and depth error per cell
      (M0.6 criteria: recall ≥ 0.95 of static, depth validity ≥ 0.8, depth error ≤ 2 mm). Code
      planned.

**Record (days 5-7).** Load-check log; `day5_<camera>.json`; test episodes; calibration session
episodes; `calib.json` per G placement with its acceptance report; latency report; G depth σ table;
FK poses and Σ_FK; envelope table; rig notes (G placements, plant position, witness-mark photos);
host, kernel, SDK and firmware versions (also in each manifest).

**Outputs.** Σ_X, Σ_Y with their cross block (bootstrap); the tier-0 FK covariance Σ_EE, which
stands in for Σ_q at G0 (G0-lite: "a tier-0 FK model"); δ_W, σ_δ; G depth σ at 0.6 and 1.5 m;
the load-check verdict; the envelope table. These are the inputs of `measured_errors.json`: the
bootstrap replicates in `calib.json`, `FKTier0.Sigma_FK_psd` with its X, the standard error of
δ_W (offset) and σ_δ (jitter), and the G depth σ points ([§11](#days-13-14)).

## <a name="day-8"></a>7. Day 8: DROID check and the day-8 rule (WP0.8, could)

README §9 row "8": *DROID check, time-boxed to one day: about 50 projection residuals from points
clicked in an external view and projected into the wrist view; used for tail shape only, never
magnitude; dropped if per-frame wrist extrinsics are missing.* Output: *sets the Student-t
variant.*

- [ ] Check first whether DROID releases per-frame wrist extrinsics (UNVERIFIED); if not, drop the
      day and say so in the memo.
- [ ] Click about 50 points in an external view, project them into the wrist view, keep the
      residuals (tool planned).
- [ ] Use them for tail shape only. The robustness variant is frozen as Student-t with 4 degrees of
      freedom (`student_t4`); changing it after the tag is a deviation ([§13](#deviations)).
- [ ] Licence: DROID is CC BY 4.0; frames are not redistributed; click annotations are released
      with attribution (README §17).

**Day-8 checkpoint.** Is the G0-lite list complete? If the SO-101 errors are not measured by day 8,
the decision is taken on the prior error model, labelled provisional and re-decided once measured
(README §9; `DecisionInputs.errors_measured_by_day8`). In the runner only an error file of status
"measured" sets that input; the synthetic example never does.

## <a name="day-9"></a>8. Day 9: layouts and ground truth (WP0.9)

README §9 row "9": *4 twin layouts of fiducial-marked artificial fruit; harmful twins planted
(defect painted on the G-facing side or a do-not-pick flag); V1 survey; a ChArUco board behind the
layout gives the GT wrist pose by PnP (B3 and B5 never use it).* Output: *layouts and GT.*

- [ ] Build the 4 layouts from the pre-registered plan ([O11c](#owner)): plant 0.25-0.30 m in front
      of the base; together they hold the 16 targets in R (ρ ≤ 2, 8 of them next to a planted
      harmful twin) and the 4 control targets (ρ ≥ 3).
- [ ] Every fruit carries a unique hidden-side marker (ArUco 4x4 or AprilTag of 8-10 mm, ≥ 20 px in
      V1); measure the marker-to-centre offset per fruit model on the jig (README §7).
- [ ] Plant the harmful twins: paint a defect on the G-facing side or attach a do-not-pick flag;
      record C_f > 0 for each.
- [ ] V1 behind the plant, about 1080p at ≤ 0.5 m. Calibrate V1 to G (README §7: one shared
      ChArUco board, no robot motion). How V1 and G, which face each other, see one board is not
      specified: owner or design decision.
- [ ] V1 survey per layout: decode rate ≥ 99 % (README §7 target); fruit centres x_gt in G.
- [ ] GT board behind the layout: its pose in G (from static G views, planned), so that W board
      PnP gives the GT wrist pose. B3, B5 and B5p never read it.
- [ ] M0.1 check on the rig: every layout position admits an IK-feasible pre-pose with the target
      in the W field of view (reach code with the measured X), otherwise move the plant; measure the
      3D angle between the W viewing ray at handoff and the G optical axis and compare it with the
      40-80 deg assumption of R (README §19 open question).
- [ ] Photos of every layout, no people in frame.

**Code.** V1 capture, tag survey, V1-to-G calibration and GT board pose are planned
(`detect_board` and `solve_pnp` exist).

**Record.** One layout file per layout (fruit id, marker id, fruit model, x_gt, C_f, ρ to the
nearest neighbour, role: R target, twin, harmful twin, control, extra); V1 survey frames and
results; V1-to-G calibration; GT board pose; reach check and angle measurements; photos.

## <a name="days-10-11"></a>9. Days 10-11: 20 real approaches (WP0.10)

README §9 row "10-11": *20 real approaches, approach-only, stopping at pre-grasp, 2 speeds: 16 in R
(G at the distance whose fruit-centroid depth σ, measured on days 5-7, is 20-30 mm; 1.5 m expected;
ρ ≤ 2), 8 of them next to a planted harmful twin; 4 controls (G at 0.6 m, ρ ≥ 3). If σ at 1.5 m is
below 20 mm, a D = 2.0 m level is added to G0 and to the `lab_v1` D levels.* Output: *`v0_pilot`.*

**Inputs.** The pre-registered approach plan ([O11b-d](#owner)): the 2 speeds, the layout and
target of each approach, their order; `calib.json` for each G placement; the layouts of day 9.

**Per approach.**

- [ ] Pre-session checklist (once per session): e-stop test, witness marks, workspace clear, limits
      loaded, watchdog alive.
- [ ] V1 survey before the approach (README §7).
- [ ] Target selection (t_sel) and the G-only estimate of the target. The robot aims at the G-only
      estimate, never at GT (README §7, ADR-018). Without M1 this needs the procedure of
      [O11d](#owner) (runbook proposal: click the target in the G colour frame; G depth gives the
      centre; the click time is t_sel).
- [ ] Plan the approach with `dpt.platform.reach.plan_approach` (exists): from an IK-feasible
      pre-pose with the target in the W field of view to the pre-grasp stop (the simulator's 0.15 m
      standoff unless [O11d](#owner) sets another), aimed at the G estimate; dry-run it
      kinematically before execution (README §17): joint limits minus 5 deg, keep-out boxes and the
      minimum height.
- [ ] The first run of each new trajectory family runs with the layout removed, at ≤ 0.05 m/s, two
      people present.
- [ ] Execute (scripted motion: needs the heartbeat watchdog, README §17) and record G, W, V1,
      joints and events (approach executor and V1 capture planned).
      The gripper stays open; no contact; stop at pre-grasp.
- [ ] Integrity checks after every episode; exclude an approach only for a pre-registered reason
      ([O11h](#owner)), decided from hardware logs before any replay.

**Acceptance per episode (README §5).** The D405 enumerates as USB 3.x; monotonic timestamps;
counter gaps < 0.1 %; expected timestamp domain; no clock step over 1 ms; joint round trip
P99 ≤ 5 ms; sha256 for every file (the LeRobot depth round trip is not applicable until WP1).

**Record.** 20 episode folders under `dpt-data/sidecar/` (`manifest.json`, `joints.parquet`,
`frames_global.parquet`, `frames_wrist.parquet`, depth and colour PNGs, `events.parquet`); an
approach log (layout, target id, twin id, ρ, harmful neighbour, speed, G distance, R or control,
pre-pose, events, exclusions with reasons); safety log entries.

**Output.** `v0_pilot`: 20 approaches.

## <a name="day-12"></a>10. Day 12: replay, NIS and inflation (WP0.11)

README §9 row "12": *human-clicked fruit centres in W and G for every frame from 0.5 s before to
1.0 s after t_0, refined by SAM 2.1 masks, as the detection input that B3, B5 and B5p replay
(matching the simulator's oracle detections plus 2 px noise); human ID labels; NIS of real
residuals against the simulator's S; inflation rule.* Output: *real counts, calibrated simulator.*

- [ ] t_0 per approach from GT: the first frame with ν_W(target) ≥ 0.25 and A_W ≥ 1024 px
      (README §8).
- [ ] The annotator clicks fruit centres in W and G over [t_0 - 0.5 s, t_0 + 1.0 s]; SAM 2.1 refines
      them; ID labels come from the V1 survey. Annotators never see method outputs (README §8
      blinding). Tool planned.
- [ ] Replay B3, B5 and B5p on the clicked detections with the pre-registered settings
      ([O11e](#owner); adapter planned). Score by identity (ADR-059): g_e is the GT fruit of the
      detection that carries the committed ID at the act frame (the terminal frame), or at its last
      attached frame within 0.5 s; otherwise the act is a miss.
- [ ] Real counts per baseline: wrong twins (harmful and benign separately) and misses, among the 16
      approaches in R and among the 4 controls.
- [ ] **Controls.** Any wrong twin among the 4 controls points to a pipeline bug: stop and
      investigate before any decision step ([§12](#decision)).
- [ ] **NIS.** One 2-dof NIS per approach (20 samples) of the real residual against the simulator's
      S (`dpt.prior.project_entries` with the measured covariances); screen the mean against
      [1.22, 2.97] (`sim.g0.decision.nis_screen`).
- [ ] **Inflation**, only if the mean is outside the interval: first rescale σ_z(D) from the
      along-ray component of the real ledger residuals μ - x_gt (day-9 V1 survey); then rescale the
      robot-error covariances by one common factor taken only from the 4 near-range controls and
      static-arm frames where the ledger term is ≤ 20 % of tr S; re-run the maps; report both
      factors and both map versions. Not automated yet (planned); the knobs exist
      (`ErrorConfig.g_depth_a/b` or `g_scale` for G, `ErrorConfig.scale` for the robot), and the
      draft proposes running the inflated version from a rescaled second `measured_errors.json`
      ([O11f](#owner)).

**Record.** Clicks, SAM 2.1 masks and ID labels; replay outputs per baseline; real counts; the 20
NIS values and their mean; inflation factors if any.

## <a name="days-13-14"></a>11. Days 13-14: final maps and the decision (WP0.11, WP0.12)

README §9 row "13-14": *final maps under measured errors, all robustness variants, decision table;
20 s video of a wrong-twin event (or the closest near-miss), 5 slides, memo tagged
`g0/decision`.* Output: *decision.*

- [ ] Write `measured_errors.json` (status "measured") from the days 5-8 measurements with the
      glue (planned; outside the code hash), as pre-registered (g0_draft §6.2, ADR-070 D12);
      `sim/g0/measured.py` validates it:
  1. build it with `sim.g0.measured.measured_dict(status="measured", xy_bootstrap=read_calib_json(p).bootstrap_samples[:, :12], fk_covariance=fk.Sigma_FK_psd, fk_frame="W", T_E_W=<calib X>, offset_sigma_s=..., jitter_sigma_s=..., g_depth_points=[[0.6, s1], [1.5, s2]], source={...})`,
     with `source` holding ids and the sha256 of the inputs, no names;
  2. write it with `write_measured(path, doc)` and archive that exact file: its sha256 fixes every
     random stream;
  3. check `MeasuredErrors.summary()` (stds in mm and deg, largest X-Y correlation, latency in ms,
     G depth fit in mm);
  4. check that every grid σ level exceeds the fitted floor a.
- [ ] Run every variant:
      `.venv/bin/python -m sim.g0.run --variant all --png --confirm-prereg --errors <path>/measured_errors.json`;
      add the inflated version if the NIS screen failed.
- [ ] Apply the table with `sim.g0.decision.decide(DecisionInputs(...))`: W* of the base grid, W* of
      every variant, W*_prop, the real checks (`RealChecks`: wrong twins of B3 and of B5 among the 16
      approaches in R, wrong twins among the controls), whether the errors were measured by day 8,
      and the hardware checks (`HardwareChecks`: η_FK, FK r95, d_min; the contact error as decided
      under [O11g](#owner)). The runner's own summary computes only the simulator part: provisional
      under the prior model, not provisional with a file of status "measured" (the runner cannot
      check the day-8 timing); the real checks and the hardware checks are added here.
- [ ] Write the memo `docs/gates/G0.md` (README §18 and the WP0 definition of done): the
      pre-registered question and criteria; the evidence (tags, runs and their code hashes, data
      paths); the outcome; the robustness verdict; the hardware-branch check; the provisional flag;
      override, controls, NIS screen and inflation; W*_prop and the open cap question; harmful,
      benign and miss counts; deviations (link to `DEVIATIONS.md`); risk updates; plan changes (as
      ADRs). Judgement calls are written down as such.
- [ ] 20 s video of a wrong-twin event, or of the closest near-miss (no people in frame); 5 slides.
- [ ] Commit the memo; the owner creates and pushes the annotated tag `g0/decision`. The memo is
      written on day 14 and the review (Monday after day 14) confirms it (README §18).

**Deliverables (README §9).** Tags `prereg/g0` and `g0/decision`; simulator code and configuration;
a measured SO-101 error report (FK error map, Σ_X, Σ_Y, δ, σ_δ, held-out calibration residuals); B3
and B5 failure-region maps per speed and wrist sensor with all variants, W* by approach-angle band,
W*_prop, miss counts and the error-term shares of tr S; the measured G fruit-centroid depth σ;
`v0_pilot` with raw, harmful, benign and miss counts; the video, slides and memo.

## <a name="decision"></a>12. Decision rules (README §9)

**Rule.** GO for the learned-association branch (M4b) iff W* = min over B in {B3, B5} of WTR_R(B)
≥ τ, with τ = 2.5 % and a sensitivity band of 2.0-3.0 %. WTR_R(B) is the unweighted mean over the
45 cells C = {1.0, 1.25, 1.5, 1.75, 2.0} (ρ) x {20, 25, 30} mm (σ_z^G) x {0.05, 0.10, 0.20} m/s
(speed), RGB-D wrist, 20,000 simulated handoffs per cell. Misses are reported as MR and are not
wrong twins. W*_prop = WTR_R(B5p) is reported next to W*; whether W*_prop < 2.0 % caps the outcome
at GO-marginal is an open charter question (README §19), so the rule itself is unchanged.

| Outcome | Condition | Consequence |
|---|---|---|
| GO | W* ≥ 3.0 %, or ≥ 2.5 % and robust | build M4b; RQ3 includes embeddings; second testbed unlocked after PUB1 is submitted |
| GO-marginal | 2.5 % ≤ W* < 3.0 % and not robust, or the override fires | M4b time-boxed to ≤ 4 weeks; second testbed as for GO. **Kill rule at G2:** keep M4b only if it cuts WTR in F by ≥ 25 % relative to the version without embeddings, CI excluding 0; on real events if the comparator's WTR in F is ≥ 8 %, otherwise on `synthetic_v1` with a real point estimate > 0 |
| NO-GO-marginal | 2.0 % ≤ W* < 2.5 % | no embeddings now; one re-decision at G1 with the simulator recalibrated on `lab_v0` and its real counts as a check |
| NO-GO | W* < 2.0 % | the project becomes benchmark + failure-region map + ILP births, deaths and write-back + verify-before-act + W2G; M4a stays; no second testbed unless the charter is changed to make it primary |
| Hardware branch (independent) | README §5 Lite 6 trigger (A) or (B), evaluated on the G0 measurements | evaluate the Lite 6 upgrade (README §5) |
| Provisional (independent) | SO-101 errors not measured by day 8 | decide on the prior error model, label it provisional, re-decide once measured |

- **Robust:** every variant lands on the same side of τ: robot-side errors x0.75 and x1.25; ρ
  ranges 1.0-1.5 and 1.0-2.5; σ range 15-35 mm; approach angle uniform 0-90 deg; Gaussian vs
  Student-t (4 degrees of freedom) errors; RGB-only wrist. W* is also reported by approach-angle
  band. Every variant must be computed, and a missing one means not robust (ADR-070 D10).
- **Override:** if the best of B3/B5 makes ≥ 3 wrong-twin errors among the 16 real approaches in R,
  the outcome is at least GO-marginal whatever the simulator says (at a true WTR of 2.5 %,
  P(≥ 3 of 16) = 0.0069). The override can only upgrade. "The best of B3/B5" is the smaller of the
  two real wrong-twin counts (ADR-070 D10). W*, the robust flag and the override read B3 and the
  pooled B5, never the diagnostic `B5_cell`.
- **Zero errors prove little:** 0 of 16 has probability 0.67 at 2.5 %, so the simulator carries that
  case.
- **Controls:** any wrong twin among the 4 controls points to a pipeline bug and is investigated
  first.
- **Inflation:** the 20 NIS samples (2 dof) share one calibration, so the 95 % χ² interval of their
  mean, [1.22, 2.97], is only a screen. Outside it, σ_z(D) is rescaled first, then the robot-error
  covariances by one common factor; the maps are re-run and both factors and both versions are
  reported ([§10](#day-12)).
- **Lite 6 trigger (README §5):** (A) η_FK ≥ 0.5 and the FK r95 at W ≥ 0.4 d_min (8 mm for 20 mm
  fruit); (B) the median 3D error at contact exceeds 10 mm in a pilot with oracle identities. G0 is
  approach-only and has no contact, so (B) needs the handling fixed under [O11g](#owner).
- Plan changes by outcome: README §10, "Plan changes by G0 outcome".

## <a name="deviations"></a>13. Deviations

- Every departure from `prereg/g0` goes into [DEVIATIONS.md](../../DEVIATIONS.md) with the date, the
  rule, the change, the reason and the impact (for G0: the effect on W*, W*_prop and the outcome),
  written before any analysis that uses it (README §18). Where it affects a reported number, both
  results are reported (README §8; g0_draft §13).
- Examples: a changed frozen value or SPEC.md entry; any change of the configuration hash or the
  code hash (a fix inside the simulator's import closure; calibration, capture, recorder and CLI
  fixes leave the code hash unchanged, ADR-070 D11); a measured-error file built by another
  procedure than the pre-registered one; replay or NIS settings that differ from the
  pre-registered ones; an exclusion for a reason that was not
  pre-registered; a tail model other than Student-t with 4 degrees of freedom after the DROID
  check; an inflation that departs from the rule.
- Not deviations: applying a pre-registered conditional as written (for example adding D = 2.0 m
  when σ at 1.5 m is below 20 mm). Logged elsewhere: safety events (`docs/safety/`), plan changes
  (issues and ADRs), README-code disagreements (issues).

## <a name="data"></a>14. Data to record

Everything here stays under the local `dpt-data/` root or `sim/g0/out/` (both ignored by git),
unless marked public. The recorder hashes every file of an episode into its `manifest.json`; keep
a second copy and verify it against the manifests (the backup disk is a WP1 item).

| When | What | Where | Code |
|---|---|---|---|
| Day -21 | order records (date, vendor, price, delivery) | outside the repository (personal data) | none |
| Arrival | spec checks (mass, field of view, range, voltage labels), serial numbers | `dpt-data/sidecar/rig/` (runbook proposal) | none |
| Days 1-4 | simulator outputs under the prior error model | `sim/g0/out/<stamp>/` | `sim.g0.run` (exists) |
| Day 5 | day-5 reports, test episodes, host and SDK versions | `dpt-data/sidecar/day5_<camera>.json`, episode folders | `capture.day5`, `cli.record` (exist) |
| Days 5-7 | load-check log; calibration sessions; `calib.json` per G placement and acceptance reports; latency report; G depth σ; FK poses and Σ_FK; envelope table; rig notes and witness-mark photos | `dpt-data/sidecar/` | `calib` (exists); the rest planned |
| Day 8 | DROID clicks and residuals | `dpt-data/droid/` (frames not redistributed) | planned |
| Day 9 | layout files; V1 surveys; V1-to-G calibration; GT board pose; reach and angle checks; photos | `dpt-data/sidecar/layouts/` | planned |
| Days 10-11 | 20 episode folders; approach log; integrity results; safety log | `dpt-data/sidecar/episode-NNNNNN/`; safety log in `docs/safety/` (public, no names) | recorder (exists); executor planned |
| Day 12 | clicks, masks, ID labels; replay outputs; real counts; NIS; inflation factors | `dpt-data/sidecar/annotations/` | planned |
| Days 13-14 | `measured_errors.json` (archived; its sha256 goes into the memo); final simulator outputs (both versions if inflated); decision record (`Decision.as_dict()`); memo, video, slides | `dpt-data/sidecar/`; `sim/g0/out/<stamp>/`; memo `docs/gates/G0.md` (public) | `sim.g0.measured`, `sim.g0.run`, `sim.g0.decision` (exist); glue planned |

No people in any camera view (README §17): the second person stands outside the camera views, and
frames with a person are not used in public material.

## <a name="owner"></a>15. What the owner must decide or do

Agents never change git state: every commit, tag and push below is the owner's.

**Before ordering (day -21)**

- **O1.** Fix the actual start (day 1) and the order date; every date shifts one-for-one. Nothing
  is ordered as of 2026-12-15, so the indicative day 1 (2027-01-04) needs the orders now.
- **O2.** 7.4 V or 12 V servos (README §19).
- **O3.** G camera: D435i (primary, ADR-026) or Gemini 336 (README §19).
- **O4.** V1 model (about 1080p at ≤ 0.5 m, README §7); V2 waits for WP1.
- **O5.** Open question (README §19, "Before ordering parts"): a laptop with separate USB 3
  controllers or a desktop with the PCIe card for G0. G0 needs the D405 and the G camera on separate
  USB 3 controllers. Check the laptop (§6.3 commands) or use a desktop with the card; record which
  and why.
- **O6.** Lead times and a D405 fallback (README §19, risk R4); hedges: 2 spare servos, the 32x32
  UVC module, a spare D405.
- **O7.** The artificial fruit set and its d_min (README §19); the Lite 6 trigger (A) uses
  0.4 d_min.
- **O8.** Whether annotation is paid (README §19) and who annotates on day 12 (pseudonymous ID).
- **O9.** Budget: the README minimal tier (about 1,570-2,560 USD, est.) is above the 1.8k USD
  guideline (charter confirmation, README §19).

**Before the tag (day 0)**

- **O10.** Accept ADR-070 (README §19, proposed) together with
  [docs/prereg/g0_draft.md](../prereg/g0_draft.md). Its §10.1 records the decisions D1-D12 (B3
  lock frame, B5 tuning pooled over ρ with the `B5_cell` diagnostic, B5p first order, no
  joint-compatibility variant, error variants, prior model, scene, decision readings, freeze
  mechanics, measured-error input) and ADR-071 E1-E4. Still open (its §10.2): the W*_prop cap
  (recommendation: keep it off), the acceptance of ADR-070 as a whole with four implementation
  readings, and the real-data details of O11.
- **O11.** Pre-register the real-data details that the README leaves open (the draft's §10.2
  item 3 proposes a default for each):
  - a. how the G fruit-centroid depth σ is measured on days 5-7 (it decides the R distance of G
    and the 2.0 m fallback);
  - b. the 2 approach speeds (from 0.05, 0.10 and 0.20 m/s);
  - c. the layout plan: targets, twins, harmful twins, controls, the assignment of approaches to
    layouts and speeds, and their order;
  - d. how the live G-only target estimate is formed without M1, and the real pre-grasp stop
    distance (the simulator uses a 0.15 m standoff);
  - e. the real-data replay settings: B5 σ_iso for real approaches, the B3 lock frame on clicked
    detections, the B5p carried correction, the NIS sample (frame and residual);
  - f. which map version decides when the inflation rule fires (README: the maps are re-run and
    both versions reported);
  - g. how trigger (B) is handled at G0, which has no contact;
  - h. the exclusion reasons for real approaches (README §8 lists GT failure, hardware fault and
    an unrelated safety stop).
- **O12.** Resolved by ADR-070 D11: the code hash covers the simulator's import closure and the
  data files it reads; bring-up fixes in capture, recorder, calibration or CLI code do not change
  it. The measured-error input exists before the tag (ADR-070 D12). The glue that writes the file
  and the replay, NIS and inflation code are written during G0 under the definitions of
  [O11](#owner), outside the hash, and their commits are cited in the memo.
- **O13.** Commit, run the tests, create and push the annotated tag `prereg/g0` ([§4](#day-0)).
- **O14.** Repository setup: CI so that the sanity tests run in CI (WP0 definition of done);
  visibility (public until made private); branch rules.
- **O15.** Dependencies (README §12; `pyproject.toml` belongs to the owner): LeRobot at a pinned
  commit (arm I/O, teleoperation, joint reader); SAM 2.1 for day 12 (Apache-2.0); MuJoCo for the
  WP1.10 harness (at G0 the dry run is kinematic, README §17).

**Before the first powered motion (day 5)**

- **O16.** Arrange the second person; sign the M0.8 lite checklist. README §17 fixes the G0
  substitutes: a kinematic dry run on the pinned URDF instead of the MuJoCo dry run (WP1.10), and
  no scripted motion before the heartbeat watchdog exists (until then teleoperation with the
  leader arm, e-stop manned). Have the watchdog and the keep-out-box check ready by day 5, because
  the latency excitation, the envelope runs and the approaches are scripted.
- **O17.** Check whether local lab rules or required training apply where G0 runs; they take
  precedence (README §17).

**During G0**

- **O18.** Day 8: call the provisional rule if the errors are not measured; keep or drop the DROID
  day.
- **O19.** Day 9: check the layouts against the pre-registered plan; move the plant if the reach
  check fails (M0.1).
- **O20.** Day 12: if a control shows a wrong twin, stop and investigate before any decision.
- **O21.** Days 13-14: write and commit the memo `docs/gates/G0.md`, the video and the slides;
  create and push the tag `g0/decision`; hold the review on the Monday after day 14.
- **O22.** Log every departure from `prereg/g0` in `DEVIATIONS.md` before using it (README §18).
