# Changelog

Notable changes to this project. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Code versions are SemVer tags `vX.Y.Z`,
0.x until PUB1 (README §12); the package version in `pyproject.toml` is `0.1.0.dev0`.

## [Unreleased]

> **Status on 2026-12-15:** pre-hardware code only. Nothing below has run on hardware, no part has
> been ordered, and the simulator has not been run on the realistic region R. There are no
> results. The entry is dated when the first version is tagged.

### Added

- Package scaffold (commit c1ba9eb): `pyproject.toml` and `uv.lock` (Python ≥ 3.12, uv; device
  SDKs as extras), `.gitignore` (`dpt-data/`, `outputs/` and `sim/g0/out/` stay out of git);
  `dpt.core` with SO(3) and SE(3) helpers (twists `[rho; theta]`, right perturbations; README §4),
  the pinhole camera with its Jacobian and the RGB-D variant, and statistics helpers (Wilson
  interval, chi-square gate, squared Mahalanobis distance, the chi-square band for a mean of
  samples); the SO-101 URDF pinned to upstream commit
  141aea7 with its sha256 and the upstream Apache-2.0 licence (`hardware/so101/`).
- `dpt.core.urdf`: a minimal URDF reader and batched kinematics of a serial chain.
- `dpt.platform.so101`: SO-101 kinematics in URDF radians, joint limits with a margin check, the
  nominal D405 wrist mount and look-at IK; `hardware/so101/mount_d405.yaml` (nominal X, est.).
- `dpt.platform.reach`: wrist view poses, straight-line approaches (`plan_approach`) and the WP0.3
  reach report, `python -m dpt.platform.reach` (nominal mount only).
- `dpt.prior`: the M2 kinematic projection prior with first-order propagated covariance S, its
  error model and a Monte Carlo reference (README §6, M2).
- `dpt.assoc`: M5 stage 1 per wrist frame (chi-square gating, dustbins, exact assignment solvers,
  the common correction; baselines B5 and B5p) and a throughput benchmark,
  `python -m dpt.assoc.bench` (synthetic frames only). Stage 2, the sliding-window ILP, is not
  implemented.
- `sim.g0`: the G0 go/no-go simulator (README §9, WP0.3): worlds, episodes, baselines B3, B5 and
  B5p, identity-based scoring, robustness variants, reports, the decision table with the override
  and the NIS screen, the pre-registration guard and the CLI `python -m sim.g0.run`; specification
  `sim/g0/SPEC.md`. Prior error model only (est.); never run on R.
- `dpt.platform.calib`: joint hand-eye / robot-world calibration (closed-form initialisation,
  Huber-robust bundle adjustment, bootstrap covariances, acceptance checks, tier-0 FK error,
  `calib.json`), ChArUco board definitions and detection; synthetic demo
  `python -m dpt.platform.calib`. Tested on synthetic sessions only.
- `dpt.platform.capture`: the capture layer with per-frame metadata checks (RealSense backend;
  Orbbec backend UNVERIFIED; fake devices; clock and timing checks) and the day-5 check,
  `python -m dpt.platform.capture.day5`. Never run on a camera.
- `dpt.platform.recorder` and `python -m dpt.cli.record`: the sidecar-only recorder (M0.7 lite)
  with episode manifests, sha256 for every file and integrity checks. Cameras G and W; fake joints
  only (the LeRobot joint reader is not implemented).
- Tests for all of the above under `tests/`, on synthetic and fake data only.
- Documents: the G0 pre-registration draft `docs/prereg/g0_draft.md` (not frozen; the tag
  `prereg/g0` does not exist); the G0 runbook `docs/gates/G0_runbook.md` with its Chinese
  translation; the M0.8 lite safety checklist `docs/safety/m0_8_lite_checklist.md` with its
  Chinese translation; the G0 bill of materials `hardware/bom_g0.csv` (only the SO-101 parts total
  is verified; every other price is est.); `DEVIATIONS.md` (empty log); this changelog.

### Changed

- `dpt.core.se3`: `(1 - cos a) / a^2` is computed in the half-angle form, which stays accurate
  near the switch to the series; `sample_twists` accepts singular positive semi-definite
  covariances (eigendecomposition instead of Cholesky) and rejects non-symmetric or indefinite
  ones.
- `dpt.core.camera`: the `PinholeCamera.from_fov` docstring states its principal-point convention
  (`(W / 2, H / 2)`, continuous pixel edges, half a pixel from the OpenCV pixel-centre image
  centre; for synthetic cameras only); the code is unchanged.
- `sim/g0/__init__.py`: a package docstring and lazy re-exports of the configuration, episode and
  world names (the scaffold file was empty).

### Not done yet

- Hardware: nothing ordered, assembled, powered or measured.
- Code planned for G0: the LeRobot joint reader and the arm controller (speed limits, step clips,
  keep-out boxes, watchdog), MuJoCo dry runs, V1 capture, click annotation with SAM 2.1, real-data
  replay and NIS, the measured-error loader and the inflation step, the DROID check, CI.
- Pre-registration: the draft has open items; no `prereg/g0` tag.
