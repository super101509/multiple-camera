"""M2 kinematic projection prior (README section 6, M2).

Predicts every ledger entry in the wrist frame with first-order covariance and exports the
shared-error structure ``(A_i, Sigma_c)`` that M5 stage 1 uses for its common correction.
"""

from dpt.prior.errors import (
    GROUP_ORDER,
    ErrorModel,
    QuadraticDepthNoise,
    diag_pose_cov,
    prior_error_model,
)
from dpt.prior.montecarlo import (
    perturbed_chain,
    sample_gaussian,
    sample_innovations,
    sample_shared_errors,
)
from dpt.prior.projection import (
    Projection,
    depth_contributions,
    predict_exact,
    project_entries,
    stacked_covariance,
    trace_contributions,
    trace_shares,
)

__all__ = [
    "GROUP_ORDER",
    "ErrorModel",
    "Projection",
    "QuadraticDepthNoise",
    "depth_contributions",
    "diag_pose_cov",
    "perturbed_chain",
    "predict_exact",
    "prior_error_model",
    "project_entries",
    "sample_gaussian",
    "sample_innovations",
    "sample_shared_errors",
    "stacked_covariance",
    "trace_contributions",
    "trace_shares",
]
