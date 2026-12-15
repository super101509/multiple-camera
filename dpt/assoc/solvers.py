"""Exact assignment with dustbins for M5 stage 1 (README section 6, M5, "Stage 1").

Every entry has a "missed" slot and every detection a "new or clutter" slot, both at cost
0 (dustbins, as in SuperGlue); gated-out pairs cost ``+inf`` and a pair is kept only if its
cost is negative. The optimum therefore minimises the summed cost of the matched pairs
over all partial matchings that use only negative-cost pairs.

Three exact solvers share that contract (cost array, ``+inf`` = forbidden, entries with
cost ``>= 0`` are never matched):

* :func:`assign_scipy` builds the README's augmented ``(N + M) x (M + N)`` matrix and calls
  ``scipy.optimize.linear_sum_assignment`` (reference; one frame at a time).
* :func:`assign_dp` is the fast batched path for the G0 simulator: dynamic programming over
  subsets of the smaller side (``2^min(N, M)`` states), vectorised over frames.
* :func:`assign_enum` enumerates every partial matching (1,546 for 5 x 5), vectorised over
  frames; it is the brute-force reference in the tests.

Ties between different optimal matchings (measure zero for continuous costs) may be broken
differently by different solvers; the optimal total is always the same.
"""

from __future__ import annotations

from functools import lru_cache

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.optimize import linear_sum_assignment

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]

#: Largest ``min(N, M)`` handled by :func:`assign_dp` (``2^12`` states per frame).
DP_MAX_SIDE = 12


def admissible_costs(cost: ArrayLike) -> F64:
    """Costs with every pair that may not be matched (``cost >= 0``, NaN) set to ``+inf``.

    ``-inf`` is rejected with ``ValueError``: it has no finite optimum (the DP would turn it
    into NaN and ``linear_sum_assignment`` refuses it). It arises only from a degenerate
    input, for example a singular ``S`` (``ln det S = -inf``) or ``ln L^a = +inf``.
    """
    c = np.asarray(cost, dtype=np.float64)
    if np.isneginf(c).any():
        raise ValueError("assignment costs must not be -inf (singular S or ln L^a = +inf?)")
    with np.errstate(invalid="ignore"):
        return np.where(c < 0.0, c, np.inf)


def augmented_cost_matrix(cost: ArrayLike) -> F64:
    """README M5 augmented matrix for one frame: rows = N entries + M dummies, cols = M + N.

    ``[:N, :M]`` holds the pair costs; entry ``i`` may take its own "missed" column
    ``M + i`` at cost 0; dummy row ``N + j`` takes detection ``j`` ("new or clutter") at
    cost 0; dummy rows and missed columns pair freely at cost 0.
    """
    c = admissible_costs(cost)
    N, M = c.shape
    out = np.full((N + M, M + N), np.inf)
    out[:N, :M] = c
    out[np.arange(N), M + np.arange(N)] = 0.0
    out[N + np.arange(M), np.arange(M)] = 0.0
    out[N:, M:] = 0.0
    return out


def assign_scipy(cost: ArrayLike) -> I64:
    """Assignment of one frame (``(N, M)`` costs) with ``linear_sum_assignment``; -1 = missed."""
    c = np.asarray(cost, dtype=np.float64)
    N, M = c.shape
    out = np.full(N, -1, dtype=np.int64)
    if N == 0 or M == 0:
        return out
    rows, cols = linear_sum_assignment(augmented_cost_matrix(c))
    sel = (rows < N) & (cols < M)
    out[rows[sel]] = cols[sel]
    return out


def assign_scipy_batch(cost: ArrayLike) -> I64:
    """:func:`assign_scipy` frame by frame over ``(F, N, M)`` costs."""
    c = np.asarray(cost, dtype=np.float64)
    return np.stack([assign_scipy(cf) for cf in c]) if len(c) else np.zeros((0, c.shape[1]), int)


def invert_assignment(assignment: ArrayLike, n_cols: int) -> I64:
    """Row-to-column assignment ``(F, N)`` to column-to-row ``(F, n_cols)`` (-1 = unmatched)."""
    a = np.asarray(assignment, dtype=np.int64)
    out = np.full((a.shape[0], n_cols), -1, dtype=np.int64)
    f, r = np.nonzero(a >= 0)
    out[f, a[f, r]] = r
    return out


def matching_cost(cost: ArrayLike, assignment: ArrayLike) -> F64:
    """Summed cost of the matched pairs of each frame (dustbins cost 0)."""
    c = np.asarray(cost, dtype=np.float64)
    a = np.asarray(assignment, dtype=np.int64)
    if c.shape[2] == 0 or c.shape[1] == 0:
        return np.zeros(c.shape[0])
    picked = np.take_along_axis(c, np.maximum(a, 0)[..., None], axis=2)[..., 0]
    return np.where(a >= 0, picked, 0.0).sum(axis=1)


@lru_cache(maxsize=64)
def _subset_tables(C: int) -> tuple[I64, I64, I64]:
    """Transitions into every non-empty state ``s`` of ``C`` columns, grouped by ``s``.

    Returns ``(src, col, starts)``: for each pair ``(s, j)`` with bit ``j`` in ``s`` the
    predecessor ``src = s ^ (1 << j)`` and the column ``j``, sorted by ``s``; ``starts`` are
    the segment starts of states ``1 .. 2^C - 1`` (for ``np.minimum.reduceat``).
    """
    src: list[int] = []
    col: list[int] = []
    starts: list[int] = []
    for state in range(1, 1 << C):
        starts.append(len(src))
        for j in range(C):
            if (state >> j) & 1:
                src.append(state ^ (1 << j))
                col.append(j)
    return (
        np.array(src, dtype=np.int64),
        np.array(col, dtype=np.int64),
        np.array(starts, dtype=np.int64),
    )


def _dp_chunk(c: F64) -> I64:
    """Exact DP for ``(F, R, C)`` admissible costs; returns each row's column (-1 = dustbin).

    ``dp_i[s]`` is the least cost of rows ``0..i-1`` using exactly the column set ``s``.
    The forward pass keeps only minima (a segmented ``minimum.reduceat`` over the valid
    transitions, state-major so every operation runs over contiguous frame vectors); the
    optimal path is recovered by exact equality, which holds because the same floating-point
    sums are recomputed. Ties prefer the dustbin, then the lowest column.
    """
    F, R, C = c.shape
    S = 1 << C
    src, col, starts = _subset_tables(C)
    cT = np.ascontiguousarray(np.moveaxis(c, 0, -1))  # (R, C, F)
    tables = np.empty((R + 1, S, F))
    tables[0] = np.inf
    tables[0, 0] = 0.0
    for i in range(R):
        dp = tables[i]
        cand = dp[src] + cT[i, col]  # (transitions, F)
        tables[i + 1, 0] = dp[0]
        np.minimum(dp[1:], np.minimum.reduceat(cand, starts, axis=0), out=tables[i + 1, 1:])
    ar = np.arange(F)
    s = np.argmin(tables[R], axis=0)
    out = np.full((F, R), -1, dtype=np.int64)
    for i in range(R - 1, -1, -1):
        prev, val = tables[i], tables[i + 1, s, ar]
        found = prev[s, ar] == val
        pick = np.full(F, -1, dtype=np.int64)
        for j in range(C):
            bit = np.int64(1) << j
            ok = ~found & ((s & bit) != 0) & (prev[s ^ bit, ar] + cT[i, j] == val)
            pick = np.where(ok, j, pick)
            found |= ok
        out[:, i] = pick
        s = np.where(pick >= 0, s ^ (np.int64(1) << np.maximum(pick, 0)), s)
    return out


def _solve_dense(c: F64, chunk: int = 2048) -> I64:
    """DP over subsets of the smaller side of ``(F, N, M)`` admissible costs."""
    F, N, M = c.shape
    if N == 0 or M == 0 or F == 0:
        return np.full((F, N), -1, dtype=np.int64)
    if min(N, M) > DP_MAX_SIDE:
        return assign_scipy_batch(c)
    if M > N:
        ct = np.swapaxes(c, 1, 2)
        rows = np.concatenate([_dp_chunk(ct[k : k + chunk]) for k in range(0, F, chunk)])
        return invert_assignment(rows, N)
    return np.concatenate([_dp_chunk(c[k : k + chunk]) for k in range(0, F, chunk)])


def assign_dp(cost: ArrayLike, chunk: int = 2048) -> I64:
    """Exact batched assignment by dynamic programming over subsets (fast path).

    ``cost`` is ``(F, N, M)``; returns ``(F, N)`` detection indices (-1 = missed). Each frame
    is first compacted to the rows and columns that have at least one admissible pair, and
    frames are grouped by that effective size; the DP then runs over subsets of the smaller
    side, ``max(n, m) * min(n, m) * 2^(min(n, m) - 1)`` transitions per frame (400 for 5 x 5).
    Frames whose smaller side exceeds :data:`DP_MAX_SIDE` fall back to :func:`assign_scipy`.
    """
    c = admissible_costs(cost)
    F, N, M = c.shape
    out = np.full((F, N), -1, dtype=np.int64)
    if N == 0 or M == 0 or F == 0:
        return out
    fin = np.isfinite(c)
    act_r = fin.any(axis=2)
    act_c = fin.any(axis=1)
    nr = act_r.sum(axis=1)
    nc = act_c.sum(axis=1)
    ro = np.argsort(~act_r, axis=1, kind="stable")  # active rows first
    co = np.argsort(~act_c, axis=1, kind="stable")
    key = nr * (M + 1) + nc
    for k in np.unique(key[(nr > 0) & (nc > 0)]):
        a, b = divmod(int(k), M + 1)
        idx = np.nonzero(key == k)[0]
        r_idx = ro[idx, :a]
        c_idx = co[idx, :b]
        sub = c[idx[:, None, None], r_idx[:, :, None], c_idx[:, None, :]]
        sol = _solve_dense(sub, chunk)
        mapped = np.where(sol >= 0, np.take_along_axis(c_idx, np.maximum(sol, 0), axis=1), -1)
        out[idx[:, None], r_idx] = mapped
    return out


@lru_cache(maxsize=64)
def partial_matchings(N: int, M: int) -> I64:
    """Every partial matching of N rows into M columns, ``(P, N)`` (-1 = dustbin)."""
    out: list[tuple[int, ...]] = []

    def rec(i: int, used: int, acc: tuple[int, ...]) -> None:
        if i == N:
            out.append(acc)
            return
        rec(i + 1, used, acc + (-1,))
        for j in range(M):
            if not (used >> j) & 1:
                rec(i + 1, used | (1 << j), acc + (j,))

    rec(0, 0, ())
    return np.array(out, dtype=np.int64).reshape(len(out), N)


def assign_enum(cost: ArrayLike, chunk: int = 1024) -> I64:
    """Exact batched assignment by enumerating all partial matchings (brute-force reference)."""
    c = admissible_costs(cost)
    F, N, M = c.shape
    if N == 0 or M == 0 or F == 0:
        return np.full((F, N), -1, dtype=np.int64)
    P = partial_matchings(N, M)
    cols = np.where(P >= 0, P, M)  # dustbin -> a zero-cost column
    rows = np.arange(N)
    out = []
    for k in range(0, F, chunk):
        cp = np.concatenate([c[k : k + chunk], np.zeros(c[k : k + chunk].shape[:2] + (1,))], 2)
        with np.errstate(invalid="ignore"):
            totals = cp[:, rows[None, :], cols].sum(axis=2)  # (f, P)
        out.append(P[np.argmin(totals, axis=1)])
    return np.concatenate(out, axis=0)
