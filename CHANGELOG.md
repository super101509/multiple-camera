# Changelog

Notable changes to this project. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Code versions are SemVer tags `vX.Y.Z`,
0.x until PUB1 (README §12); the package version in `pyproject.toml` is `0.1.0.dev0`.

## [Unreleased]

> **Status on 2026-12-15:** pre-hardware code only. Nothing below has run on hardware, no part has
> been ordered, and the simulator has not been run on the realistic region R. There are no
> results. The entry is dated when the first version is tagged. It describes the tree after the
> G0 fixes of 2026-12-15 (ADR-070, ADR-071); where a fix changed a behaviour of commit b7ff6c0,
> the module's bullet says so. The item labels (ADR-070 D1-D12, ADR-071 E1-E4) are listed in
> [docs/prereg/g0_draft.md](docs/prereg/g0_draft.md#101-recorded-decisions).

### Added

- Package scaffold (commit c1ba9eb): `pyproject.toml` and `uv.lock` (Python ≥ 3.12, uv; device
  SDKs as extras), `.gitignore` (`dpt-data/`, `outputs/` and `sim/g0/out/` stay out of git); the
  SO-101 URDF pinned to upstream commit 141aea7 with its sha256 and the upstream Apache-2.0
  licence (`hardware/so101/`).
- `dpt.core`: SO(3) and SE(3) helpers (twists `[rho; theta]`, right perturbations; README §4;
  `(1 - cos a) / a^2` in the half-angle form, which stays accurate near the switch to the series;
  `sample_twists` accepts singular positive semi-definite covariances by eigendecomposition and
  rejects non-symmetric or indefinite ones); the pinhole camera with its Jacobian and the RGB-D
  variant (`PinholeCamera.from_fov` documents its principal-point convention: `(W / 2, H / 2)`,
  continuous pixel edges, half a pixel from the OpenCV pixel-centre image centre; for synthetic
  cameras only); statistics helpers (Wilson interval, chi-square gate, squared Mahalanobis
  distance, the chi-square band for a mean of samples); `dpt.core.urdf`, a minimal URDF reader
  with batched kinematics of a serial chain.
- `dpt.platform`: the package `__init__` imports none of its subpackages, so the simulator,
  which imports `dpt.platform.so101` and `dpt.platform.reach`, never loads the calibration,
  capture or recorder code (this keeps them out of the code hash; ADR-070 D11).
- `dpt.platform.so101`: SO-101 kinematics in URDF radians, joint limits with a margin check, the
  nominal D405 wrist mount and look-at IK; `hardware/so101/mount_d405.yaml` (nominal X, est.).
- `dpt.platform.reach`: wrist view poses, straight-line approaches (`plan_approach`, which checks
  the joint limits and a 0.02 m height floor, est.) and the WP0.3 reach report,
  `python -m dpt.platform.reach` (nominal mount only).
- `dpt.prior`: the M2 kinematic projection prior with first-order propagated covariance S (the
  switch to the unscented transform is WP2.8, planned, so B5p and `W*_prop` are first order at
  G0; ADR-070 D5), its error model and a Monte Carlo reference (README §6, M2);
  `error_model_from_covariances` builds the error model from full covariances, X-Y cross block
  included (the measured errors of ADR-070 D12), and `check_covariance` accepts asymmetry and
  negative eigenvalues only at round-off level (`COV_REL_TOL`).
- `dpt.assoc`: M5 stage 1 per wrist frame (chi-square gating, dustbins, exact assignment solvers;
  baselines B5 and B5p) with the common correction, whose GLS update weights each matched pair by
  `E_k^-1` and starts from the carried prior `(c_bar_t, P_t)` (README M5, ADR-071 E1; scoring
  with `S^ind` in later iterations is a known limitation kept for G0, ADR-071 E2); a throughput
  benchmark, `python -m dpt.assoc.bench` (synthetic frames only). Stage 2, the sliding-window
  ILP, is not implemented.
- `sim.g0`: the G0 go/no-go simulator (README §9, WP0.3) and its specification `sim/g0/SPEC.md`:
  worlds, episodes, baselines B3, B5 and B5p, identity-based scoring, robustness variants,
  reports, the decision table with the override and the NIS screen, the pre-registration guard
  (only an annotated `prereg/g0` tag plus `--confirm-prereg` unlocks R) and the CLI
  `python -m sim.g0.run`; `sim/g0/__init__.py` re-exports the configuration, episode and world
  names lazily. Prior error model by default (est.); never run on R. It implements the
  definitions of ADR-070 (proposed):
  - B5's `sigma_iso` is tuned once per (variant, `sigma_z^G` level, speed, wrist sensor) on the
    tuning counts pooled over rho (D3, D4). Commit b7ff6c0 tuned it per cell; that choice is now
    the diagnostic line `B5_cell`, which never enters `W*`, the decision, the robust flag or the
    override. Results are kept per variant: `cells.csv` has one row per (variant, cell, method),
    `b5_tuning.csv` holds the pooled tuning curves and the new `b5_tuning_cell.csv` the per-cell
    ones, and `bands.csv`, `handoff.csv` and `trace_shares.csv` gain a `variant` column; older
    `cell_results.json` files still load.
  - `sim.g0.measured` reads and validates `measured_errors.json` (schema `dpt.g0.measured` v1,
    status `measured` or `synthetic`; D12), and `python -m sim.g0.run --errors PATH` runs the
    prior configuration with it. The file's sha256 enters the configuration hash; prior-model
    hashes and random streams are unchanged. With a `measured` file the decision is no longer
    provisional; a `synthetic` file never gives a decision. Example file:
    `tests/sim/data/measured_errors_synthetic.json` (synthetic data).
  - `--code-hash` covers the simulator's import closure in the repository and the data files it
    reads (D11, `CODE_GLOBS` in `sim/g0/run.py`) instead of `dpt/**/*.py`; calibration,
    capture, recorder and CLI code are outside it.
  - The run metadata records the Python, NumPy, SciPy and PyYAML versions (Matplotlib with
    `--png`) and a summary of the `--errors` file.
  - A run plan drops repeated custom cells (`--rho 3 3`), which counted twice before.
  - A plan with a `sigma_z^G` level at or below the G depth floor `a` (a measured floor can
    exceed a planned level) is refused before any process starts; before, a worker failed
    after other chunks had run.
- `dpt.platform.calib`: joint hand-eye / robot-world calibration (closed-form initialisation,
  Huber-robust bundle adjustment, bootstrap covariances, acceptance checks, tier-0 FK error,
  `calib.json`), ChArUco board definitions and detection; synthetic demo
  `python -m dpt.platform.calib`. The bootstrap cross-check never scales the covariance down and
  is followed by the Gauss-Newton floor and the small-sample factor (`gn_floor`,
  `small_sample`, on by default; README §5, ADR-071 E3). The tier-0 FK covariance subtracts the
  centred Y term by default (`y_term="centred"` in `fk_tier0`, `fk_tier0_from_measurements`,
  `FKTier0.y_term_mode` and `CalibrationOptions.fk_y_term`; ADR-071 E4); `"mean"`, the default
  of commit b7ff6c0 and the former README form, is kept for comparison and biases `Sigma_FK`
  low. `calib.json` records the mode in `report.fk_tier0.y_term` and gains the optional
  `covariance.bootstrap_samples` (the bootstrap replicates mapped to the final covariance, input
  of the measured-error file; ADR-070 D12); files without it load as before. Tested on synthetic
  sessions only.
- `dpt.platform.capture`: the capture layer with per-frame metadata checks (RealSense backend;
  Orbbec backend UNVERIFIED; fake devices; clock and timing checks) and the day-5 check,
  `python -m dpt.platform.capture.day5`. Never run on a camera.
- `dpt.platform.recorder` and `python -m dpt.cli.record`: the sidecar-only recorder (M0.7 lite)
  with episode manifests, sha256 for every file and integrity checks. Cameras G and W; fake joints
  only (the LeRobot joint reader is not implemented).
- Tests for all of the above under `tests/`, on synthetic and fake data only. `tests/conftest.py`
  skips tests marked `slow` unless the `-m` expression names `slow`
  (`.venv/bin/python -m pytest -m slow tests`); the `pyproject.toml` marker descriptions say so.
- Documents: the G0 pre-registration draft `docs/prereg/g0_draft.md` (not frozen; the tag
  `prereg/g0` does not exist; three items stay open, each with a proposed default: the
  `W*_prop` cap, the acceptance of ADR-070 as a whole and the real-data details); the G0 runbook
  `docs/gates/G0_runbook.md` with its Chinese translation; the M0.8 lite safety checklist
  `docs/safety/m0_8_lite_checklist.md` with its Chinese translation; the G0 bill of materials
  `hardware/bom_g0.csv` (only the SO-101 parts total is verified; every other price is est.);
  `DEVIATIONS.md` (empty log); this changelog.

### Changed

- `README.md` and `README_zh.md`: ADR-070 (proposed; to be accepted together with the G0
  pre-registration draft before the annotated tag `prereg/g0` is created) fixes the G0
  definitions that §9 leaves open, and ADR-071 (accepted) corrects three estimators: the M5 GLS
  weights, the bootstrap cross-check with its two safeguards, and the centred Y term of
  `Sigma_FK`. Other edits: §5 (G azimuth range, simulated, est.; colour frames as lossless PNG
  sidecars, with the disk sizes revised at the day-5 colour decision; the bootstrap resampling
  unit is the robot pose, as implemented), §6 (the
  pre-hardware G0 code is the one exception to "planned"), §7 and §14 R20
  (hosting and depth-storage estimates, est.), §9 (B3 lock frame, pooled B5 tuning, first-order
  B5p, the sanity tests, robot-side variants, pre-pose distances), §10 (the "Order parts" bar),
  §13 (the anchor, flag and GT boards; spare-servo price est.), §17 (the G0 kinematic dry run,
  and teleoperation only until the heartbeat watchdog exists) and §19 (the ADR rows, which point
  to the item table of the pre-registration draft, and the day-0 question on the G0 computer).

### Not done yet

- Hardware: nothing ordered, assembled, powered or measured.
- Code planned for G0: the LeRobot joint reader and the arm controller (speed limits, step clips,
  keep-out boxes, heartbeat watchdog); the keep-out and whole-trajectory minimum-height checks of
  the kinematic dry run (README §17), both as new modules outside the simulator code hash
  (`dpt.platform.arm`, `dpt.platform.safety`); MuJoCo dry runs (WP1.10); V1 capture; click annotation with
  SAM 2.1; real-data replay and NIS; the glue that writes `measured_errors.json` from
  `calib.json`, FK tier 0, the latency estimate and the G depth points (outside the code hash),
  and the inflation step; the DROID check; CI.
- Pre-registration: ADR-070 is proposed; the draft has three open items; there is no
  `prereg/g0` tag, and the code hash is computed from the committed tree at freeze.
