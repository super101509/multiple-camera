"""M5 global data association, stage 1 (README section 6, M5).

Per-wrist-frame likelihood-ratio costs with dustbins, chi-square gating, an exact
assignment (``scipy.optimize.linear_sum_assignment`` on the augmented matrix, or a batched
exact DP for the G0 simulator) and the per-frame common correction (ADR-063). Stage 2 (the
sliding-window ILP) is not implemented here.
"""

from dpt.assoc.per_frame import (
    DetectionBatch,
    EntryBatch,
    Stage1Config,
    Stage1Result,
    b5_config,
    b5p_config,
    carry_common_correction,
    full_s_config,
    gls_common_correction,
    stage1,
    stage1_frame,
)
from dpt.assoc.solvers import (
    DP_MAX_SIDE,
    admissible_costs,
    assign_dp,
    assign_enum,
    assign_scipy,
    assign_scipy_batch,
    augmented_cost_matrix,
    invert_assignment,
    matching_cost,
    partial_matchings,
)

__all__ = [
    "DP_MAX_SIDE",
    "DetectionBatch",
    "EntryBatch",
    "Stage1Config",
    "Stage1Result",
    "admissible_costs",
    "assign_dp",
    "assign_enum",
    "assign_scipy",
    "assign_scipy_batch",
    "augmented_cost_matrix",
    "b5_config",
    "b5p_config",
    "carry_common_correction",
    "full_s_config",
    "gls_common_correction",
    "invert_assignment",
    "matching_cost",
    "partial_matchings",
    "stage1",
    "stage1_frame",
]
