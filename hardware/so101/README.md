# SO-101 robot description (pinned)

`so101_new_calib.urdf` is copied unchanged from the SO-ARM100 repository and pinned for reproducibility.

| Field | Value |
|---|---|
| Source | https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/so101_new_calib.urdf |
| Commit | `141aea7bcac2744d92998e30268c413202a56f96` |
| sha256 | `3a65d2d35e68a8d2f0c2cc176d19b884506543c93ba72980145b80abe276022c` |
| Licence | Apache License 2.0; a copy of the upstream licence is in `LICENSE-SO-ARM100` |

The mesh files the URDF references are not copied; the code uses only the kinematic chain (joint origins, axes and limits). The end-effector frame E is `gripper_frame_link`, a fixed child of `gripper_link` (README ADR-032). The code checks the sha256 above when it loads the file, so an accidental edit fails loudly; a deliberate update of the pinned version must change both the file and this table.
