"""Robot platform (M0): SO-101 kinematics and reach, calibration, capture and recording.

* :mod:`dpt.platform.so101`: SO-101 kinematics on the pinned URDF, the nominal D405 wrist
  mount and look-at IK (README sections 4 and 5; ADR-032);
* :mod:`dpt.platform.reach`: wrist view-pose sampling, straight-line approach paths and the
  WP0.3 reach report (README sections 9 and 11);
* :mod:`dpt.platform.calib`: the M0.3 joint hand-eye / robot-world calibration with bootstrap
  covariances and ``calib.json``, and the M0.5 tier-0 FK error (README section 5; ADR-028,
  ADR-029, ADR-071);
* :mod:`dpt.platform.capture`: the capture layer, with per-frame metadata checks, SDK
  backends and the G0 day-5 checks (M0, WP0.6; README sections 4, 5 and 12);
* :mod:`dpt.platform.recorder`: the sidecar-only episode recorder and its integrity checker
  (M0.7 lite, WP0.6; README section 5, "Recording format"; ADR-030, ADR-031).

Planned (README section 17): :mod:`dpt.platform.safety`, the G0 kinematic dry-run checks
(keep-out boxes, minimum height over whole trajectories), and :mod:`dpt.platform.arm`, the arm
controller with speed limits, step clips and the heartbeat watchdog. Both are new modules that
the simulator never imports; ``so101``, ``reach`` and this ``__init__`` are not edited for
them, so writing them after the tag ``prereg/g0`` changes no hashed file.

All of them are tested on synthetic or fake data only; none has run on hardware yet. This
``__init__`` imports nothing, so importing ``dpt.platform.so101`` or ``dpt.platform.reach``
(as the G0 simulator does) does not load ``calib``, ``capture`` or ``recorder``; that keeps
them out of the simulator's import closure and code hash (README section 8,
"Pre-registration"; ADR-070).
"""
