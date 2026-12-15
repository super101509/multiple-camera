"""Degenerate inputs of M5 stage 1 (README section 6, M5, "Stage 1, per wrist frame").

* Batches with no entries or no detections (an online frame where W sees nothing gives
  ``M = 0``) must leave every entry in its dustbin and return the carried prior of the
  common correction unchanged, for every configuration and both solvers.
* ``-inf`` costs (a singular ``S`` or ``ln L^a = +inf``) have no finite optimum: every
  solver rejects them with ``ValueError`` instead of returning NaN-driven assignments.

Hand-built random entries only; no wrong-twin rate is computed (README section 9).
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np
import pytest

from dpt.assoc import (
    DetectionBatch,
    EntryBatch,
    admissible_costs,
    assign_dp,
    assign_enum,
    assign_scipy,
    assign_scipy_batch,
    b5_config,
    b5p_config,
    full_s_config,
    stage1,
)

LAMBDA = 1e-6  # clutter density per px^2 for the tests (a simulator choice, est.)
N_C = 4


def _batch(F: int, N: int, M: int, seed: int = 0) -> tuple[EntryBatch, DetectionBatch]:
    rng = np.random.default_rng(seed)
    S = np.broadcast_to(np.diag([4.0, 4.0, 1e-6]), (F, N, 3, 3))
    ent = EntryBatch(
        u_hat=rng.uniform(0, 100, (F, N, 2)),
        p_vis=0.9,
        P_D=0.9,
        z_hat_s=rng.uniform(0.1, 0.3, (F, N)),
        S_indep=S,
        A=rng.normal(size=(F, N, 3, N_C)),
        Sigma_c=np.diag([0.01, 0.02, 0.03, 0.04]),
    )
    det = DetectionBatch(
        u=rng.uniform(0, 100, (F, M, 2)), R=np.eye(2), z=rng.uniform(0.1, 0.3, (F, M))
    )
    return ent, det


CONFIGS = {
    "b5p": lambda solver: b5p_config(LAMBDA, solver=solver),
    "full_s": lambda solver: full_s_config(LAMBDA, solver=solver),
    "b5": lambda solver: b5_config(LAMBDA, 5.0, solver=solver),
}


@pytest.mark.parametrize("shape", [(3, 0, 4), (3, 4, 0), (0, 3, 4)])
@pytest.mark.parametrize("config", sorted(CONFIGS))
@pytest.mark.parametrize("solver", ["dp", "scipy"])
def test_empty_sides_keep_dustbins_and_prior(
    shape: tuple[int, int, int], config: str, solver: str
) -> None:
    F, N, M = shape
    ent, det = _batch(F, N, M)
    rng = np.random.default_rng(1)
    c0 = 0.1 * rng.normal(size=(F, N_C))
    P0 = np.broadcast_to(np.diag([0.02, 0.01, 0.05, 0.03]), (F, N_C, N_C)).copy()
    res = stage1(ent, det, CONFIGS[config](solver), c0=c0, P0=P0)
    assert res.assignment.shape == (F, N) and (res.assignment == -1).all()
    assert res.det_assignment.shape == (F, M) and (res.det_assignment == -1).all()
    np.testing.assert_array_equal(res.total_cost, np.zeros(F))
    if config == "b5p":
        assert res.c_hat is not None and res.Sigma_c_post is not None
        np.testing.assert_array_equal(res.c_hat, c0)
        np.testing.assert_allclose(res.Sigma_c_post, P0, rtol=0, atol=1e-15)


def test_frame_with_only_padded_detections_equals_frame_without_detections() -> None:
    ent, det = _batch(2, 3, 2, seed=3)
    valid = np.array([[True, True], [False, False]])
    padded = stage1(ent, DetectionBatch(u=det.u, R=det.R, z=det.z, valid=valid), b5p_config(LAMBDA))
    empty = DetectionBatch(u=np.zeros((1, 0, 2)), R=np.eye(2), z=np.zeros((1, 0)))
    alone = stage1(ent.take(slice(1, 2)), empty, b5p_config(LAMBDA))
    assert (padded.assignment[1] == -1).all() and (alone.assignment == -1).all()
    assert padded.c_hat is not None and padded.Sigma_c_post is not None
    assert alone.c_hat is not None and alone.Sigma_c_post is not None
    np.testing.assert_allclose(padded.c_hat[1], alone.c_hat[0], rtol=0, atol=1e-15)
    np.testing.assert_allclose(padded.Sigma_c_post[1], alone.Sigma_c_post[0], rtol=0, atol=1e-15)


@pytest.mark.parametrize(
    "solve",
    [
        lambda c: assign_dp(c[None]),
        lambda c: assign_scipy_batch(c[None]),
        lambda c: assign_scipy(c),
        lambda c: assign_enum(c[None]),
        admissible_costs,
    ],
)
def test_minus_inf_cost_is_rejected(solve: Callable[[np.ndarray], object]) -> None:
    c = np.array([[-1.0, -np.inf], [0.5, -2.0]])
    with pytest.raises(ValueError, match="-inf"):
        solve(c)
