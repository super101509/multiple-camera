"""Tests of the exact stage-1 assignment solvers (README section 6, M5, "Stage 1").

The batched DP (:func:`assign_dp`) is the simulator's fast path; it must return the same
assignments as ``scipy.optimize.linear_sum_assignment`` on the README's augmented matrix
(:func:`assign_scipy`) and as brute-force enumeration (:func:`assign_enum`). The
enumeration check over 1,000+ random small frames is the stage-1 analogue of README
M5-A1 ("ILP equals brute force on 1,000 random small windows"; that test itself belongs to
stage 2, which is not implemented here).
"""

from __future__ import annotations

from math import comb, factorial

import numpy as np
import pytest

from dpt.assoc import (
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

SHAPES = [(0, 3), (3, 0), (1, 1), (2, 3), (3, 2), (4, 5), (5, 4), (5, 5), (1, 5), (5, 1), (6, 6)]


def random_costs(
    rng: np.random.Generator, F: int, N: int, M: int, p_inf: float = 0.3, p_pos: float = 0.2
) -> np.ndarray:
    """Continuous random costs with gated-out (+inf) and inadmissible (>= 0) pairs."""
    c = rng.normal(-3.0, 3.0, size=(F, N, M))
    pos = rng.random(c.shape) < p_pos
    c[pos] = rng.uniform(0.0, 3.0, size=int(pos.sum()))
    c[rng.random(c.shape) < p_inf] = np.inf
    return c


def check_valid(cost: np.ndarray, a: np.ndarray) -> None:
    """Each detection used at most once and only admissible (finite, negative) pairs used."""
    F, N, M = cost.shape
    for f in range(F):
        used = a[f][a[f] >= 0]
        assert len(np.unique(used)) == len(used)
        for i in range(N):
            if a[f, i] >= 0:
                assert np.isfinite(cost[f, i, a[f, i]]) and cost[f, i, a[f, i]] < 0


@pytest.mark.parametrize("shape", SHAPES)
def test_dp_equals_scipy_and_brute_force(shape: tuple[int, int]) -> None:
    rng = np.random.default_rng(sum(shape) * 7 + 1)
    N, M = shape
    F = 1200
    c = random_costs(rng, F, N, M)
    a_dp = assign_dp(c)
    a_sp = assign_scipy_batch(c)
    a_en = assign_enum(c)
    check_valid(c, a_dp)
    t_dp, t_sp, t_en = matching_cost(c, a_dp), matching_cost(c, a_sp), matching_cost(c, a_en)
    np.testing.assert_allclose(t_dp, t_sp, rtol=0, atol=1e-9)
    np.testing.assert_allclose(t_dp, t_en, rtol=0, atol=1e-9)
    # continuous random costs: the optimum is unique, so the assignments agree exactly
    np.testing.assert_array_equal(a_dp, a_sp)
    np.testing.assert_array_equal(a_dp, a_en)


def test_dp_on_dense_negative_costs_and_small_chunks() -> None:
    """No gating at all (every pair admissible), several chunk sizes."""
    rng = np.random.default_rng(3)
    c = -rng.random((1000, 5, 5)) * 10.0
    ref = assign_scipy_batch(c)
    for chunk in (1, 7, 2048):
        np.testing.assert_array_equal(assign_dp(c, chunk=chunk), ref)
    assert (ref >= 0).all()  # all negative costs: a full matching is optimal


def test_dp_with_ties_returns_an_optimal_matching() -> None:
    """Integer costs create ties; any optimal matching is acceptable (same total)."""
    rng = np.random.default_rng(4)
    c = -rng.integers(0, 3, size=(2000, 4, 4)).astype(float)
    c[rng.random(c.shape) < 0.3] = np.inf
    a_dp = assign_dp(c)
    check_valid(c, a_dp)
    np.testing.assert_allclose(matching_cost(c, a_dp), matching_cost(c, assign_enum(c)))


def test_all_gated_out_goes_to_dustbins() -> None:
    c = np.full((5, 3, 4), np.inf)
    assert (assign_dp(c) == -1).all()
    assert (assign_scipy_batch(c) == -1).all()
    assert (assign_enum(c) == -1).all()


def test_nonnegative_costs_are_never_matched() -> None:
    """README M5: a pair is kept only if c_t < 0 (dustbins cost 0)."""
    c = np.array([[[0.0, 1.0], [2.0, -0.5]]])
    for solve in (assign_dp, assign_scipy_batch, assign_enum):
        np.testing.assert_array_equal(solve(c), [[-1, 1]])


def test_gated_out_pairs_never_matched_even_if_attractive_elsewhere() -> None:
    """Entry 0's only cheap pair is gated out (+inf); it must stay in its dustbin."""
    c = np.array([[[np.inf, -1.0], [-5.0, -4.0]]])
    for solve in (assign_dp, assign_scipy_batch, assign_enum):
        a = solve(c)
        np.testing.assert_array_equal(a, [[1, 0]])
    c2 = np.array([[[np.inf, np.inf], [-5.0, -4.0]]])
    for solve in (assign_dp, assign_scipy_batch, assign_enum):
        np.testing.assert_array_equal(solve(c2), [[-1, 0]])


def test_augmented_matrix_structure() -> None:
    c = np.array([[-1.0, 2.0, np.inf], [-3.0, -2.0, -1.0]])
    aug = augmented_cost_matrix(c)
    N, M = c.shape
    assert aug.shape == (N + M, M + N)
    np.testing.assert_array_equal(aug[:N, :M], admissible_costs(c))
    assert aug[0, 1] == np.inf  # cost >= 0 is not admissible
    np.testing.assert_array_equal(np.diag(aug[:N, M:]), np.zeros(N))  # missed slots
    assert np.isinf(aug[:N, M:][~np.eye(N, dtype=bool)]).all()
    np.testing.assert_array_equal(np.diag(aug[N:, :M]), np.zeros(M))  # new / clutter slots
    assert np.isinf(aug[N:, :M][~np.eye(M, dtype=bool)]).all()
    assert (aug[N:, M:] == 0).all()
    np.testing.assert_array_equal(assign_scipy(c), [0, 1])  # -1 + -2 beats -3 + 0


def test_partial_matching_count() -> None:
    for N, M in [(1, 1), (2, 3), (3, 3), (5, 5), (4, 6)]:
        expect = sum(comb(N, k) * comb(M, k) * factorial(k) for k in range(min(N, M) + 1))
        P = partial_matchings(N, M)
        assert P.shape == (expect, N)
        assert len({tuple(r) for r in P}) == expect
    assert partial_matchings(5, 5).shape[0] == 1546


def test_large_side_falls_back_to_scipy() -> None:
    rng = np.random.default_rng(5)
    n = DP_MAX_SIDE + 1
    c = -rng.random((3, n, n))
    np.testing.assert_array_equal(assign_dp(c), assign_scipy_batch(c))


def test_invert_assignment_and_matching_cost() -> None:
    a = np.array([[2, -1, 0], [-1, -1, -1]])
    np.testing.assert_array_equal(invert_assignment(a, 4), [[2, -1, 0, -1], [-1, -1, -1, -1]])
    c = np.arange(24, dtype=float).reshape(2, 3, 4) * -1.0
    np.testing.assert_allclose(matching_cost(c, a), [-2.0 + -8.0, 0.0])
    assert matching_cost(np.zeros((2, 3, 0)), np.full((2, 3), -1)).tolist() == [0.0, 0.0]
