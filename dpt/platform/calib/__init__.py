"""Joint hand-eye / robot-world calibration with bootstrap covariances (README M0.3, ADR-028).

README section 5 "Calibration": W views of an anchor ChArUco board on the table give
``X = T_E_W`` and the board pose in B; G views of a flag board on the gripper give
``Y = T_G_B`` and the flag pose in E; G views of the anchor close the loop. OpenCV's
closed-form solvers initialise one Huber-robust bundle adjustment; covariances come from a
bootstrap over poses, cross-checked against the Gauss-Newton covariance, and are written to
``calib.json`` with the X-Y cross block. README section 5 (ADR-071) adds two safeguards after
the cross-check, which never scales the bootstrap down (see :mod:`.bootstrap`): the covariance
is never below the Gauss-Newton one in any direction, and its excess over it gets a
small-sample factor; a synthetic NEES study motivates both.

Status: implemented and tested on synthetic sessions only. No hardware exists and no recording
has been made; README section 9 plans the "joint BA with bootstrap, tested on synthetic
sessions until recordings exist" (:mod:`dpt.platform.calib.synthetic`). Board sizes,
camera fields of view, corner noise and every synthetic placement are estimates (est.) or
UNVERIFIED vendor figures.

Modules: :mod:`.boards` (boards, detection, PnP), :mod:`.data` (sessions, 60 / 40 split),
:mod:`.synthetic` (generator), :mod:`.closed_form` (OpenCV solvers in project conventions),
:mod:`.ba` (joint BA), :mod:`.bootstrap` (covariances, cross-check), :mod:`.acceptance`,
:mod:`.fk_error` (FK residuals, tier-0 Sigma_FK), :mod:`.calib_json`, :mod:`.pipeline`
(:func:`calibrate`). ``python -m dpt.platform.calib --help`` runs a synthetic demo.
"""

from dpt.platform.calib.acceptance import (
    AcceptanceReport,
    AcceptanceThresholds,
    Check,
    evaluate_acceptance,
    loop_closure_px,
)
from dpt.platform.calib.ba import (
    HUBER_K_95,
    PITCH_JOINTS,
    BAOptions,
    BAResult,
    CalibParams,
    ReprojStats,
    param_labels,
    reprojection_errors,
    solve_ba,
)
from dpt.platform.calib.boards import (
    ANCHOR_BOARD,
    FLAG_BOARD,
    BoardDetection,
    BoardSpec,
    PnPResult,
    detect_board,
    pnp_covariance,
    render_board_view,
    solve_pnp,
)
from dpt.platform.calib.bootstrap import (
    BootstrapOptions,
    BootstrapResult,
    CrossCheck,
    bootstrap_ba,
    gn_cross_check,
    loewner_floor,
    principal_half_width,
    stacked_labels,
)
from dpt.platform.calib.calib_json import (
    CalibFile,
    CalibFileError,
    calib_dict,
    read_calib_json,
    write_calib_json,
)
from dpt.platform.calib.closed_form import (
    ALL_METHODS,
    README_METHODS,
    ClosedForm,
    closed_form_X,
    closed_form_Y,
    hand_eye_eye_in_hand,
    hand_eye_eye_to_hand,
    mean_pose,
    pose_difference,
    robot_world_eye_in_hand,
    robot_world_eye_to_hand,
)
from dpt.platform.calib.data import GA, GF, KINDS, WA, BoardView, CalibData, split_poses
from dpt.platform.calib.fk_error import (
    FKTier0,
    WristPoseMeasurements,
    fk_residuals,
    fk_tier0,
    fk_tier0_from_measurements,
    inside_out_wrist_poses,
    outside_in_wrist_poses,
    static_anchor_pose,
    y_adjoints,
)
from dpt.platform.calib.pipeline import (
    CalibrationOptions,
    CalibrationResult,
    calibrate,
    solve_all_pnp,
)
from dpt.platform.calib.synthetic import (
    CAMERA_G_D435I,
    CAMERA_W_D405,
    GPlacement,
    SyntheticConfig,
    SyntheticScene,
    SyntheticTruth,
    default_scene,
    generate_synthetic,
    random_scene,
    with_noise_free,
)

__all__ = [
    "ALL_METHODS",
    "ANCHOR_BOARD",
    "CAMERA_G_D435I",
    "CAMERA_W_D405",
    "FLAG_BOARD",
    "GA",
    "GF",
    "HUBER_K_95",
    "KINDS",
    "PITCH_JOINTS",
    "README_METHODS",
    "WA",
    "AcceptanceReport",
    "AcceptanceThresholds",
    "BAOptions",
    "BAResult",
    "BoardDetection",
    "BoardSpec",
    "BoardView",
    "BootstrapOptions",
    "BootstrapResult",
    "CalibData",
    "CalibFile",
    "CalibFileError",
    "CalibParams",
    "CalibrationOptions",
    "CalibrationResult",
    "Check",
    "ClosedForm",
    "CrossCheck",
    "FKTier0",
    "GPlacement",
    "PnPResult",
    "ReprojStats",
    "SyntheticConfig",
    "SyntheticScene",
    "SyntheticTruth",
    "WristPoseMeasurements",
    "bootstrap_ba",
    "calib_dict",
    "calibrate",
    "closed_form_X",
    "closed_form_Y",
    "default_scene",
    "detect_board",
    "evaluate_acceptance",
    "fk_residuals",
    "fk_tier0",
    "fk_tier0_from_measurements",
    "generate_synthetic",
    "gn_cross_check",
    "hand_eye_eye_in_hand",
    "hand_eye_eye_to_hand",
    "inside_out_wrist_poses",
    "loewner_floor",
    "loop_closure_px",
    "mean_pose",
    "outside_in_wrist_poses",
    "param_labels",
    "pnp_covariance",
    "pose_difference",
    "principal_half_width",
    "random_scene",
    "read_calib_json",
    "render_board_view",
    "reprojection_errors",
    "robot_world_eye_in_hand",
    "robot_world_eye_to_hand",
    "solve_all_pnp",
    "solve_ba",
    "solve_pnp",
    "split_poses",
    "stacked_labels",
    "static_anchor_pose",
    "with_noise_free",
    "write_calib_json",
    "y_adjoints",
]
