"""M5 stage 1: per-wrist-frame association with dustbins and a common correction.

Implements README section 6, M5, "Stage 1, per wrist frame" and "Common correction
(ADR-063, ADR-071)", batched over frames for the G0 simulator, plus the baseline
configurations of README section 8 (B5, B5p) and the README's ablation that sums per-pair
costs with the full ``S_ij``.

Pair cost (README M5): the negative log-likelihood ratio of "i produced j" against "i was
missed and j is new fruit or clutter",

    c_t(i,j) = 1/2 d_ij^2 + 1/2 ln det(2 pi S_ij) - ln[p_i P_D,i / (1 - p_i P_D,i)]
               + ln lambda_clut - ln L^z_ij - ln L^a_ij,

defined on the 2-D pixel block (``S_ij`` is ``S_i`` with ``R = R_j``). With wrist depth,
``L^z_ij = N(z_j; z_hat_{i|u}, s^2_{z|u}) / f_clut(z_j)``, the depth density conditional on
the pixel innovation (Schur complement of the 3-D ``S_ij``) over a uniform clutter density
on the D405 valid range. Gates: ``d^2 <= gamma_2`` (2-D) or, when the pair has depth, the
3-D ``d^2 <= gamma_3``; ``gamma_m = chi2_m(1 - alpha)``, alpha = 0.003. Gated-out pairs cost
``+inf``; a pair is kept only if ``c_t < 0``; dustbins cost 0.

Common correction (README M5; ADR-063, ADR-071), per frame, ``n_iter`` (2-3) times: (i)
assignment on costs built from ``nu_ij - A_i c_hat`` with
``S^ind_ij = J_mu,i Sigma_i J_mu,i^T + R_j + A_i Sigma_c|t A_i^T``; (ii) generalised least
squares over the matched pairs ``k``, each weighted by the inverse of its independent part
``E_k = J_mu,k Sigma_k J_mu,k^T + R_k`` (plus the depth-row terms), not of ``S^ind_k``, which
also holds ``A_k Sigma_c|t A_k^T`` and would count the shared error twice (README M5 as
corrected by ADR-071). This is the linear-Gaussian posterior of ``c`` given
``nu_k = A_k c + e_k`` and the carried prior ``(c0, P0)`` (README: ``(c_bar_t, P_t)``, which
is ``(0, Sigma_c)`` at the first frame). It is evaluated in covariance (Kalman) form, so a
singular prior (for example ``sigma_s = 0``) is allowed::

    G = A P0 A^T + E,   Sigma_c|t = P0 - P0 A^T G^-1 A P0,   c_hat = c0 + P0 A^T G^-1 (nu - A c0)

which equals README's information form ``Sigma_c|t = (P_t^-1 + sum_k A_k^T E_k^-1 A_k)^-1``,
``c_hat = Sigma_c|t (P_t^-1 c_bar_t + sum_k A_k^T E_k^-1 nu_k)`` when the prior is
invertible. Inside the loop the same update runs in "entry space" (the stacked shifts
``A_i c`` of the frame's entries, ``G`` whitened by a Jacobi-scaled Cholesky factor), which is
all the costs need; frames whose assignment repeats are converged and are not re-solved. The
returned ``c_hat`` and ``Sigma_c|t`` are the GLS of the final assignment.

Known limitation, kept for G0 (README M5, ADR-071): from the second iteration on, a
matched pair's own innovation is already inside ``c_hat``, so scoring its residual with
``S^ind`` overstates its covariance (the right one is ``E_k - A_k Sigma_c|t A_k^T``); this
loosens the gate and favours the previous assignment. The leave-one-out update that would
avoid it is a WP5 ablation and is not implemented here.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Literal

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.assoc.solvers import assign_dp, assign_scipy_batch, invert_assignment, matching_cost
from dpt.core.stats import chi2_gate
from dpt.prior.projection import Projection

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]
B = NDArray[np.bool_]

_LN_2PI = float(np.log(2.0 * np.pi))


@dataclass(frozen=True)
class Stage1Config:
    """Configuration of stage 1 and of the B5 / B5p / full-S variants (README M5, section 8).

    Attributes:
        lambda_clut: density of unexplained wrist detections per px^2 (README M5); a value
            for G0 is a simulator choice (est.).
        covariance: ``"propagated"`` (M2's ``S_ij``) or ``"isotropic"`` (B5:
            ``S = sigma_iso^2 I`` in px, no propagation).
        common_correction: estimate the per-frame common correction (B5p); off for B5 and
            the full-S ablation.
        n_iter: assignment / GLS iterations of the common correction (README: 2-3).
        alpha: gate level; ``gamma_m = chi2_m(1 - alpha)`` (README M2: 0.003 cross-view).
        sigma_iso_px: B5 pixel standard deviation (tuned on held-out simulated episodes).
        sigma_z_iso_m: B5 depth standard deviation for the 3-D gate; None = no depth gate.
        iso_depth_in_cost: B5 also adds ``-ln L^z`` with the fixed depth std to the cost
            (default False: README section 9 gives B5 "a 3D gate when W depth exists").
        depth_range_m: D405 valid depth range for ``f_clut`` and for depth validity
            (about 0.07-0.5 m, UNVERIFIED vendor value).
        pd_clip: ``p_vis * P_D`` is clipped to ``[pd_clip, 1 - pd_clip]`` in the log odds.
        solver: ``"dp"`` (batched exact DP, fast) or ``"scipy"`` (augmented matrix with
            ``linear_sum_assignment``, reference).
        posterior_outputs: return ``c_hat`` and ``Sigma_c|t`` (B5p); False skips them
            (about 1.5x faster) when only the assignments and costs are needed.
        chunk: frames processed per vectorised block.
    """

    lambda_clut: float
    covariance: Literal["propagated", "isotropic"] = "propagated"
    common_correction: bool = True
    n_iter: int = 3
    alpha: float = 0.003
    sigma_iso_px: float | None = None
    sigma_z_iso_m: float | None = None
    iso_depth_in_cost: bool = False
    depth_range_m: tuple[float, float] = (0.07, 0.5)
    pd_clip: float = 1e-9
    solver: Literal["dp", "scipy"] = "dp"
    posterior_outputs: bool = True
    chunk: int = 2048

    def __post_init__(self) -> None:
        if self.lambda_clut <= 0:
            raise ValueError("lambda_clut must be positive")
        if self.covariance == "isotropic":
            if self.sigma_iso_px is None or self.sigma_iso_px <= 0:
                raise ValueError("the isotropic (B5) configuration needs sigma_iso_px > 0")
            if self.common_correction:
                raise ValueError("B5 has no common correction (no shared-error model)")
        if self.n_iter < 1:
            raise ValueError("n_iter must be >= 1")
        if not self.depth_range_m[0] < self.depth_range_m[1]:
            raise ValueError("depth_range_m must be increasing")

    @property
    def gamma2(self) -> float:
        """2-D gate ``chi2_2(1 - alpha)`` (11.62 at alpha = 0.003)."""
        return chi2_gate(2, self.alpha)

    @property
    def gamma3(self) -> float:
        """3-D gate ``chi2_3(1 - alpha)`` (13.93 at alpha = 0.003)."""
        return chi2_gate(3, self.alpha)


def b5p_config(lambda_clut: float, **kw: object) -> Stage1Config:
    """B5p: propagated ``S_ij``, common correction, gated Hungarian with dustbins (README §8)."""
    return Stage1Config(
        lambda_clut=lambda_clut, covariance="propagated", common_correction=True, **kw
    )  # type: ignore[arg-type]


def full_s_config(lambda_clut: float, **kw: object) -> Stage1Config:
    """Ablation: per-pair costs with the full propagated ``S_ij``, no common correction."""
    return Stage1Config(
        lambda_clut=lambda_clut, covariance="propagated", common_correction=False, **kw
    )  # type: ignore[arg-type]


def b5_config(
    lambda_clut: float, sigma_iso_px: float, sigma_z_iso_m: float | None = None, **kw: object
) -> Stage1Config:
    """B5: fixed isotropic covariance, chi2-gated Hungarian with a dustbin (README §8, §9).

    3-D gate rule (this implementation's reading of README section 9, "a 3D gate when W
    depth exists"): with a valid wrist depth and ``sigma_z_iso_m`` set, the pair is gated
    on ``|nu_u|^2 / sigma_iso^2 + nu_z^2 / sigma_z_iso^2 <= gamma_3``, a fixed diagonal
    covariance in ``(u, v, z^s)``; the cost stays the 2-D one unless ``iso_depth_in_cost``.
    """
    return Stage1Config(
        lambda_clut=lambda_clut,
        covariance="isotropic",
        common_correction=False,
        sigma_iso_px=sigma_iso_px,
        sigma_z_iso_m=sigma_z_iso_m,
        **kw,
    )  # type: ignore[arg-type]


def _frames(a: ArrayLike | None, F: int, tail: tuple[int, ...]) -> F64 | None:
    if a is None:
        return None
    arr = np.asarray(a, dtype=np.float64)
    return np.broadcast_to(arr, (F,) + tail)


@dataclass(frozen=True, eq=False)
class EntryBatch:
    """Predicted ledger entries for ``F`` frames of ``N`` entries (from M2).

    Attributes:
        u_hat: predicted centres, ``(F, N, 2)`` px.
        p_vis: visibility probability ``p^vis_i``, ``(F, N)``.
        P_D: detection probability at the predicted blur, ``(F, N)``.
        z_hat_s: predicted surface depth, ``(F, N)`` m (RGB-D), else None.
        S_indep: entry-specific independent covariance (ledger term and depth-row terms,
            no ``R``), ``(F, N, m, m)`` with ``m = 3`` when ``z_hat_s`` is given; not used by B5.
        A: shared-error Jacobian, ``(F, N, m, n_c)``; not used by B5.
        Sigma_c: prior covariance of ``c``, ``(n_c, n_c)`` or ``(F, n_c, n_c)``.
        valid: entries that take part, ``(F, N)``; padding rows are False (their ``A`` rows
            are ignored, other padding values may be anything, NaN included).
    """

    u_hat: F64
    p_vis: F64
    P_D: F64
    z_hat_s: F64 | None = None
    S_indep: F64 | None = None
    A: F64 | None = None
    Sigma_c: F64 | None = None
    valid: B | None = None

    def __post_init__(self) -> None:
        u = np.asarray(self.u_hat, dtype=np.float64)
        if u.ndim != 3 or u.shape[-1] != 2:
            raise ValueError(f"u_hat must be (F, N, 2), got {u.shape}")
        F, N = u.shape[:2]
        put = object.__setattr__
        put(self, "u_hat", u)
        put(self, "p_vis", np.broadcast_to(np.asarray(self.p_vis, np.float64), (F, N)))
        put(self, "P_D", np.broadcast_to(np.asarray(self.P_D, np.float64), (F, N)))
        if self.z_hat_s is not None:
            put(self, "z_hat_s", np.broadcast_to(np.asarray(self.z_hat_s, np.float64), (F, N)))
        if self.S_indep is not None:
            S = np.asarray(self.S_indep, dtype=np.float64)
            put(self, "S_indep", np.broadcast_to(S, (F, N) + S.shape[-2:]))
        if self.A is not None:
            A = np.asarray(self.A, dtype=np.float64)
            put(self, "A", np.broadcast_to(A, (F, N) + A.shape[-2:]))
        if self.Sigma_c is not None:
            Sc = np.asarray(self.Sigma_c, dtype=np.float64)
            put(self, "Sigma_c", Sc if Sc.ndim == 2 else np.broadcast_to(Sc, (F,) + Sc.shape[-2:]))
        if self.valid is not None:
            put(self, "valid", np.broadcast_to(np.asarray(self.valid, dtype=bool), (F, N)))
        if self.S_indep is not None and self.A is not None:
            if self.S_indep.shape[-1] != self.A.shape[-2]:
                raise ValueError("S_indep and A must have the same number of rows m")

    @property
    def shape(self) -> tuple[int, int]:
        return self.u_hat.shape[0], self.u_hat.shape[1]

    @classmethod
    def from_projection(
        cls,
        proj: Projection,
        p_vis: ArrayLike,
        P_D: ArrayLike,
        valid: ArrayLike | None = None,
    ) -> EntryBatch:
        """Build from an M2 :class:`~dpt.prior.projection.Projection` with a frame axis.

        An unbatched projection (``u_hat`` of shape ``(N, 2)``) gets a frame axis of 1.
        """
        add = proj.u_hat.ndim == 2

        def fr(a: F64) -> F64:
            return a[None] if add else a

        return cls(
            u_hat=fr(proj.u_hat),
            p_vis=np.asarray(p_vis, dtype=np.float64),
            P_D=np.asarray(P_D, dtype=np.float64),
            z_hat_s=fr(proj.z_hat_s) if proj.with_depth else None,
            S_indep=fr(proj.S_indep),
            A=fr(proj.A),
            Sigma_c=proj.Sigma_c,
            valid=None if valid is None else np.asarray(valid, dtype=bool),
        )

    def take(self, sl: slice | I64) -> EntryBatch:
        """Frames ``sl`` (a slice or an index array); a shared ``Sigma_c`` is kept as is."""
        Sc = self.Sigma_c
        if Sc is not None and Sc.ndim == 3:
            Sc = Sc[sl]  # per-frame Sigma_c (normalised to (F, n_c, n_c))
        return EntryBatch(
            u_hat=self.u_hat[sl],
            p_vis=self.p_vis[sl],
            P_D=self.P_D[sl],
            z_hat_s=None if self.z_hat_s is None else self.z_hat_s[sl],
            S_indep=None if self.S_indep is None else self.S_indep[sl],
            A=None if self.A is None else self.A[sl],
            Sigma_c=Sc,
            valid=None if self.valid is None else self.valid[sl],
        )


@dataclass(frozen=True, eq=False)
class DetectionBatch:
    """Wrist detections for ``F`` frames of ``M`` detections (from M3 or the simulator).

    Attributes:
        u: detected centres, ``(F, M, 2)`` px.
        R: detection-noise covariance, ``(F, M, 2, 2)`` or broadcastable (one ``R_det``).
        z: robust surface depth, ``(F, M)`` m; NaN or outside ``depth_range_m`` = no depth.
        valid: detections that take part, ``(F, M)``; padding columns are False.
    """

    u: F64
    R: F64
    z: F64 | None = None
    valid: B | None = None

    def __post_init__(self) -> None:
        u = np.asarray(self.u, dtype=np.float64)
        if u.ndim != 3 or u.shape[-1] != 2:
            raise ValueError(f"u must be (F, M, 2), got {u.shape}")
        F, M = u.shape[:2]
        put = object.__setattr__
        put(self, "u", u)
        R = np.asarray(self.R, dtype=np.float64)
        if R.shape[-2:] != (2, 2) or R.ndim > 4:
            raise ValueError(f"R must be (2, 2), (M, 2, 2) or (F, M, 2, 2), got {R.shape}")
        R4 = R.reshape((1,) * (4 - R.ndim) + R.shape)
        put(self, "R", np.broadcast_to(R4, (F, R4.shape[1] if R4.shape[1] == M else 1, 2, 2)))
        if self.z is not None:
            put(self, "z", np.broadcast_to(np.asarray(self.z, dtype=np.float64), (F, M)))
        if self.valid is not None:
            put(self, "valid", np.broadcast_to(np.asarray(self.valid, dtype=bool), (F, M)))

    @property
    def shape(self) -> tuple[int, int]:
        return self.u.shape[0], self.u.shape[1]

    def take(self, sl: slice | I64) -> DetectionBatch:
        """Frames ``sl`` (a slice or an index array)."""
        return DetectionBatch(
            u=self.u[sl],
            R=self.R[sl],
            z=None if self.z is None else self.z[sl],
            valid=None if self.valid is None else self.valid[sl],
        )


@dataclass(frozen=True, eq=False)
class Stage1Result:
    """Stage-1 output for ``F`` frames (README M5: assignments, costs, c_hat, candidates).

    Attributes:
        assignment: ``(F, N)`` detection index per entry, -1 = missed (dustbin).
        det_assignment: ``(F, M)`` entry index per detection, -1 = new fruit or clutter.
        cost: ``(F, N, M)`` final-iteration ``c_t(i, j)``; ``+inf`` where gated out or
            invalid (gated pairs keep finite costs even when ``>= 0``).
        d2: ``(F, N, M)`` gating statistic (2-D, or 3-D when the pair has depth).
        gate: ``(F, N, M)`` pairs inside the chi-square gate.
        used_depth: ``(F, N, M)`` pairs gated with the 3-D innovation.
        total_cost: ``(F,)`` summed cost of the matched pairs.
        c_hat: ``(F, n_c)`` common correction (B5p), else None.
        Sigma_c_post: ``(F, n_c, n_c)`` its covariance ``Sigma_c|t`` (B5p), else None.
        converged: ``(F,)`` the last two assignments agree; True for single-pass variants
            (B5, full S); False for B5p run with ``n_iter = 1``.
        n_iter: iterations run.
    """

    assignment: I64
    det_assignment: I64
    cost: F64
    d2: F64
    gate: B
    used_depth: B
    total_cost: F64
    c_hat: F64 | None
    Sigma_c_post: F64 | None
    converged: B
    n_iter: int

    def candidates(self, frame: int = 0) -> list[I64]:
        """Gated candidate detections of each entry in ``frame``, sorted by cost (for stage 2)."""
        out = []
        for i in range(self.cost.shape[1]):
            js = np.nonzero(self.gate[frame, i])[0]
            out.append(js[np.argsort(self.cost[frame, i, js], kind="stable")])
        return out

    @property
    def admissible(self) -> B:
        """Pairs that may be matched: inside the gate and with ``c_t < 0``."""
        return self.gate & (self.cost < 0)


@dataclass(frozen=True)
class _Terms:
    cost: F64
    d2: F64
    gate: B
    used_depth: B


def _depth_ok(dets: DetectionBatch, cfg: Stage1Config, F: int, M: int) -> B:
    if dets.z is None:
        return np.zeros((F, M), dtype=bool)
    z = np.asarray(dets.z, dtype=np.float64)
    lo, hi = cfg.depth_range_m
    with np.errstate(invalid="ignore"):
        return np.isfinite(z) & (z >= lo) & (z <= hi)


def _common_terms(ent: EntryBatch, dets: DetectionBatch, cfg: Stage1Config) -> tuple[F64, B]:
    """``-ln odds_i + ln lambda_clut`` per entry and the pair validity mask."""
    F, N = ent.shape
    M = dets.shape[1]
    pd = np.asarray(ent.p_vis, dtype=np.float64) * np.asarray(ent.P_D, dtype=np.float64)
    pdc = np.clip(pd, cfg.pd_clip, 1.0 - cfg.pd_clip)
    base = -np.log(pdc / (1.0 - pdc)) + np.log(cfg.lambda_clut)
    ve = pd > 0.0
    if ent.valid is not None:
        ve = ve & ent.valid
    vd = np.ones((F, M), dtype=bool) if dets.valid is None else np.asarray(dets.valid, bool)
    return base, ve[:, :, None] & vd[:, None, :]


def _shared_blocks(A: F64, P: F64) -> F64:
    """Per-entry shared covariance ``A_i P A_i^T``, ``(F, N, m, m)`` for ``P`` ``(F, n_c, n_c)``."""
    return A @ P[:, None] @ np.swapaxes(A, -1, -2)


def _diag_blocks(C: F64, N: int, m: int) -> F64:
    """Diagonal ``m x m`` blocks of stacked ``(F, N m, N m)`` matrices, ``(F, N, m, m)``."""
    ar = np.arange(N)
    return np.moveaxis(C.reshape(C.shape[0], N, m, N, m)[:, ar, :, ar, :], 0, 1)


def _propagated_terms(
    ent: EntryBatch,
    dets: DetectionBatch,
    cfg: Stage1Config,
    shift: F64 | None,
    S_sh: F64 | None,
    ln_La: F64 | None,
) -> _Terms:
    """Costs, gate statistics and gates with M2's propagated covariance (B5p, full S).

    ``shift`` (``(F, N, m)``) is the common-correction offset ``A_i c_hat`` added to the
    prediction and ``S_sh`` (``(F, N, m, m)``) the shared covariance ``A_i Sigma A_i^T``
    added to ``S_indep``; ``R_j`` is added per detection on the pixel block.
    """
    if ent.S_indep is None:
        raise ValueError("the propagated configuration needs S_indep (and A) from M2")
    F, N = ent.shape
    M = dets.shape[1]
    S_i = ent.S_indep if S_sh is None else ent.S_indep + S_sh
    m = S_i.shape[-1]
    u_pred = ent.u_hat if shift is None else ent.u_hat + shift[..., :2]
    R = dets.R  # (F, M or 1, 2, 2)
    a = S_i[:, :, None, 0, 0] + R[:, None, :, 0, 0]
    b = 0.5 * (S_i[:, :, None, 0, 1] + S_i[:, :, None, 1, 0]) + R[:, None, :, 0, 1]
    c = S_i[:, :, None, 1, 1] + R[:, None, :, 1, 1]
    det = a * c - b * b
    nu = dets.u[:, None, :, :] - u_pred[:, :, None, :]
    n0, n1 = nu[..., 0], nu[..., 1]
    base, valid = _common_terms(ent, dets, cfg)
    with np.errstate(divide="ignore", invalid="ignore"):
        d2u = (c * n0 * n0 - 2.0 * b * n0 * n1 + a * n1 * n1) / det
        cost = 0.5 * d2u + _LN_2PI + 0.5 * np.log(det) + base[:, :, None]
        ok = valid & (det > 0.0)
        d2 = d2u
        gamma = np.full(d2.shape, cfg.gamma2)
        used = np.zeros(d2.shape, dtype=bool)
        if m == 3 and ent.z_hat_s is not None and dets.z is not None:
            has = _depth_ok(dets, cfg, F, M)[:, None, :] & np.ones((F, N, 1), dtype=bool)
            s0 = S_i[:, :, None, 0, 2]
            s1 = S_i[:, :, None, 1, 2]
            w0 = (c * s0 - b * s1) / det
            w1 = (a * s1 - b * s0) / det
            s2 = S_i[:, :, None, 2, 2] - (s0 * w0 + s1 * w1)  # Schur complement s^2_{z|u}
            z_pred = ent.z_hat_s if shift is None else ent.z_hat_s + shift[..., 2]
            nu_z = np.asarray(dets.z, dtype=np.float64)[:, None, :] - z_pred[:, :, None]
            nu_zu = nu_z - (w0 * n0 + w1 * n1)
            d2z = nu_zu * nu_zu / s2
            lo, hi = cfg.depth_range_m
            neg_ln_Lz = 0.5 * d2z + 0.5 * (_LN_2PI + np.log(s2)) - np.log(hi - lo)
            used = has & (s2 > 0.0)
            ok = ok & (~has | (s2 > 0.0))
            d2 = np.where(used, d2u + d2z, d2u)
            gamma = np.where(used, cfg.gamma3, cfg.gamma2)
            cost = np.where(used, cost + neg_ln_Lz, cost)
        if ln_La is not None:
            cost = cost - ln_La
        gate = ok & (d2 <= gamma)
        cost = np.where(gate, cost, np.inf)
    return _Terms(cost=cost, d2=np.where(ok, d2, np.inf), gate=gate, used_depth=used & gate)


def _isotropic_terms(
    ent: EntryBatch, dets: DetectionBatch, cfg: Stage1Config, ln_La: F64 | None
) -> _Terms:
    """B5: ``S = sigma_iso^2 I`` in px, optional fixed-diagonal 3-D gate with depth."""
    F, N = ent.shape
    M = dets.shape[1]
    s2u = float(cfg.sigma_iso_px) ** 2  # type: ignore[arg-type]
    nu = dets.u[:, None, :, :] - ent.u_hat[:, :, None, :]
    d2u = (nu * nu).sum(-1) / s2u
    base, valid = _common_terms(ent, dets, cfg)
    cost = 0.5 * d2u + _LN_2PI + np.log(s2u) + base[:, :, None]
    d2 = d2u
    gamma = np.full(d2.shape, cfg.gamma2)
    used = np.zeros(d2.shape, dtype=bool)
    if cfg.sigma_z_iso_m is not None and ent.z_hat_s is not None and dets.z is not None:
        s2z = float(cfg.sigma_z_iso_m) ** 2
        used = _depth_ok(dets, cfg, F, M)[:, None, :] & np.ones((F, N, 1), dtype=bool)
        with np.errstate(invalid="ignore"):
            nu_z = np.asarray(dets.z, dtype=np.float64)[:, None, :] - ent.z_hat_s[:, :, None]
            d2z = nu_z * nu_z / s2z
        d2 = np.where(used, d2u + d2z, d2u)
        gamma = np.where(used, cfg.gamma3, cfg.gamma2)
        if cfg.iso_depth_in_cost:
            lo, hi = cfg.depth_range_m
            neg_ln_Lz = 0.5 * d2z + 0.5 * (_LN_2PI + np.log(s2z)) - np.log(hi - lo)
            cost = np.where(used, cost + neg_ln_Lz, cost)
    if ln_La is not None:
        cost = cost - ln_La
    with np.errstate(invalid="ignore"):
        gate = valid & (d2 <= gamma)
    cost = np.where(gate, cost, np.inf)
    return _Terms(cost=cost, d2=np.where(valid, d2, np.inf), gate=gate, used_depth=used & gate)


def _pair_observations(
    ent: EntryBatch, dets: DetectionBatch, assignment: I64, cfg: Stage1Config
) -> tuple[B, F64, F64]:
    """Rows observed by matched pairs, their innovations and independent covariances.

    Returns ``rowmask`` ``(F, N, m)`` (pixel rows of matched entries, plus the depth row
    when the pair has a valid depth), the raw innovations ``nu`` ``(F, N, m)`` (zero on
    unobserved rows) and ``E = S_indep + R_j`` ``(F, N, m, m)`` restricted to observed rows,
    with an identity on unobserved rows so that they decouple.
    """
    assert ent.S_indep is not None
    F, N = ent.shape
    m = ent.S_indep.shape[-1]
    matched = assignment >= 0
    j = np.maximum(assignment, 0)
    rowmask = np.zeros((F, N, m), dtype=bool)
    nu = np.zeros((F, N, m))
    if dets.shape[1] == 0:  # no detections: nothing is observed (and nothing to index)
        return rowmask, nu, np.broadcast_to(np.eye(m), (F, N, m, m)).copy()
    rowmask[..., :2] = matched[..., None]
    nu[..., :2] = np.take_along_axis(dets.u, j[..., None], axis=1) - ent.u_hat
    if m == 3 and ent.z_hat_s is not None and dets.z is not None:
        has_z = matched & np.take_along_axis(_depth_ok(dets, cfg, F, dets.shape[1]), j, axis=1)
        z_j = np.take_along_axis(np.asarray(dets.z, dtype=np.float64), j, axis=1)
        with np.errstate(invalid="ignore"):
            nu[..., 2] = np.where(has_z, z_j - ent.z_hat_s, 0.0)
        rowmask[..., 2] = has_z
    nu = np.where(rowmask, nu, 0.0)
    R = dets.R  # (F, M or 1, 2, 2)
    if R.shape[1] == dets.shape[1] and R.shape[1] > 1:
        R_j = np.take_along_axis(R, j[..., None, None], axis=1)
    else:
        R_j = np.broadcast_to(R[:, :1], (F, N, 2, 2))
    E = np.array(ent.S_indep, copy=True)
    E[..., :2, :2] += R_j
    both = rowmask[..., :, None] & rowmask[..., None, :]
    E = np.where(both, E, 0.0) + np.eye(m) * (~rowmask)[..., None, :]
    return rowmask, nu, E


def _block_diag(E: F64) -> F64:
    """``(F, N, m, m)`` blocks to block-diagonal ``(F, N m, N m)`` matrices."""
    F, N, m = E.shape[:3]
    return np.einsum("fiab,ij->fiajb", E, np.eye(N)).reshape(F, N * m, N * m)


def _valid_A(ent: EntryBatch) -> F64:
    """``A`` with the rows of padding entries (``valid`` False) set to zero."""
    assert ent.A is not None
    if ent.valid is None:
        return ent.A
    return np.where(ent.valid[..., None, None], ent.A, 0.0)


def _sym(a: F64) -> F64:
    return 0.5 * (a + np.swapaxes(a, -1, -2))


def _whitener(G: F64, jitter: float = 1e-12) -> F64:
    """``W`` with ``W^T W = G^-1`` for a batch of SPD matrices ``G`` (shape ``(F, n, n)``).

    ``G`` is Jacobi-scaled first (pixel and depth rows differ by about 1e8 in scale) and a
    relative ``jitter`` is added to the unit diagonal so that a noise-free degenerate row
    does not stop a whole batch. ``W = L^-1 diag(sc)`` with ``L L^T = diag(sc) G diag(sc)``;
    the triangular inverse is a forward substitution vectorised over the batch, which is
    cheaper than one LAPACK inverse per frame for ``n <= 15``.
    """
    n = G.shape[-1]
    if n == 0:
        return np.zeros_like(G)
    dg = np.diagonal(G, axis1=-2, axis2=-1)
    sc = 1.0 / np.sqrt(np.where(dg > 0, dg, 1.0))
    L = np.linalg.cholesky(G * sc[..., :, None] * sc[..., None, :] + jitter * np.eye(n))
    d = 1.0 / np.diagonal(L, axis1=-2, axis2=-1)
    X = np.zeros_like(L)
    X[..., 0, 0] = d[..., 0]
    for i in range(1, n):
        X[..., i, :i] = -(L[..., i, None, :i] @ X[..., :i, :i])[..., 0, :] * d[..., i, None]
        X[..., i, i] = d[..., i]
    return X * sc[..., None, :]


@dataclass(frozen=True)
class _EntryGLS:
    """Entry-space GLS of one batch of frames (stacked shifts ``s = A c``, ``n = N m`` rows)."""

    s_hat: F64  # (F, n) posterior mean of the stacked shifts A_i c
    C_post: F64  # (F, n, n) posterior covariance of the stacked shifts
    W: F64  # (F, n, n) whitener, W^T W = (D C D + E)^-1
    v: F64  # (F, n) W D (nu - s0), the whitened innovation of the matched rows
    D: F64  # (F, n) observed-row mask (0/1)

    def take(self, idx: I64) -> _EntryGLS:
        return _EntryGLS(self.s_hat[idx], self.C_post[idx], self.W[idx], self.v[idx], self.D[idx])


def _gls_entry_space(
    ent: EntryBatch, dets: DetectionBatch, assignment: I64, cfg: Stage1Config, C: F64, s0: F64
) -> _EntryGLS:
    """Common-correction GLS in entry space: posterior of the stacked shifts ``s = A c``.

    ``C = A P0 A^T`` and ``s0 = A c0`` are the frame's prior over the stacked ``N m`` shifts.
    With ``D`` the observed-row mask and ``G = D C D + E`` (identity on unobserved rows), the
    posterior mean ``s0 + C D G^-1 D (nu - s0)`` is ``A_i c_hat`` and the diagonal blocks of
    ``C - C D G^-1 D C`` are ``A_i Sigma_c|t A_i^T``, identical to the parameter-space update
    (see :func:`_posterior_from_entry_gls`).
    """
    F, N = ent.shape
    rowmask, nu, E = _pair_observations(ent, dets, assignment, cfg)
    D = rowmask.reshape(F, -1).astype(np.float64)
    W = _whitener(C * D[:, :, None] * D[:, None, :] + _block_diag(E))
    v = (W @ ((nu.reshape(F, -1) - s0) * D)[..., None])[..., 0]
    U = W @ (C * D[:, :, None])  # W D C
    Ut = np.swapaxes(U, -1, -2)
    s_hat = s0 + (Ut @ v[..., None])[..., 0]
    return _EntryGLS(s_hat, _sym(C - Ut @ U), W, v, D)


def _posterior_from_entry_gls(gls: _EntryGLS, AP: F64, c0: F64, P0: F64) -> tuple[F64, F64]:
    """``c_hat`` and ``Sigma_c|t`` from an entry-space GLS (``AP = A P0``, stacked rows).

    ``c_hat = c0 + P0 A^T D G^-1 D (nu - A c0)`` and ``Sigma_c|t = P0 - P0 A^T D G^-1 D A P0``
    with ``G^-1 = W^T W``.
    """
    U = gls.W @ (AP * gls.D[..., None])  # W D A P0
    Ut = np.swapaxes(U, -1, -2)
    c_hat = c0 + (Ut @ gls.v[..., None])[..., 0]
    return c_hat, _sym(P0 - Ut @ U)


def gls_common_correction(
    ent: EntryBatch,
    dets: DetectionBatch,
    assignment: ArrayLike,
    cfg: Stage1Config,
    c0: ArrayLike | None = None,
    P0: ArrayLike | None = None,
) -> tuple[F64, F64]:
    """GLS estimate of the common correction from matched pairs (README M5; ADR-063, ADR-071).

    Returns ``(c_hat, Sigma_c|t)``, shapes ``(F, n_c)`` and ``(F, n_c, n_c)``. Matched pairs
    contribute ``nu_k = A_k c + e_k`` with independent ``e_k ~ N(0, E_k)``,
    ``E_k = S_indep,k + R_k`` on the rows the pair observes (pixel rows, plus the depth row
    when the pair has a valid depth), so each pair is weighted by ``E_k^-1`` (ADR-071).
    ``c0`` / ``P0`` are the carried prior ``(c_bar_t, P_t)`` and default to ``0`` /
    ``Sigma_c``, the first-frame prior. Frames without a matched pair return the prior
    unchanged.
    """
    if ent.A is None or ent.S_indep is None:
        raise ValueError("the common correction needs A and S_indep from M2")
    a = np.asarray(assignment, dtype=np.int64).reshape(ent.shape)
    F, N = ent.shape
    m, n_c = ent.A.shape[-2:]
    P0f = _frames(ent.Sigma_c if P0 is None else P0, F, (n_c, n_c))
    c0f = np.zeros((F, n_c)) if c0 is None else _frames(c0, F, (n_c,))
    assert P0f is not None and c0f is not None
    A_st = _valid_A(ent).reshape(F, N * m, n_c)
    AP = A_st @ P0f
    C = AP @ np.swapaxes(A_st, -1, -2)
    s0 = (A_st @ c0f[..., None])[..., 0]
    g = _gls_entry_space(ent, dets, a, cfg, C, s0)
    return _posterior_from_entry_gls(g, AP, np.array(c0f, copy=True), P0f)


def _solve(cost: F64, cfg: Stage1Config) -> I64:
    return assign_dp(cost) if cfg.solver == "dp" else assign_scipy_batch(cost)


def _stage1_chunk(
    ent: EntryBatch,
    dets: DetectionBatch,
    cfg: Stage1Config,
    c0: F64 | None,
    P0: F64 | None,
    ln_La: F64 | None,
) -> Stage1Result:
    F, N = ent.shape
    M = dets.shape[1]
    converged = np.zeros(F, dtype=bool)
    n_run = 1
    if cfg.covariance == "isotropic":
        terms = _isotropic_terms(ent, dets, cfg, ln_La)
        assign = _solve(terms.cost, cfg)
        converged[:] = True  # single pass: nothing left to iterate
        return _result(terms, assign, M, None, None, converged, n_run)
    if ent.A is None or ent.Sigma_c is None or ent.S_indep is None:
        raise ValueError("the propagated configurations need S_indep, A and Sigma_c from M2")
    n_c = ent.A.shape[-1]
    m = ent.S_indep.shape[-1]
    P0f = _frames(ent.Sigma_c if P0 is None else P0, F, (n_c, n_c))
    assert P0f is not None
    if not cfg.common_correction:
        # full-S ablation: a carried state (c0, P0) shifts the prediction but is not updated
        shift = None if c0 is None else ent.A @ _frames(c0, F, (n_c,))[:, None, :, None]
        shift = None if shift is None else shift[..., 0]
        terms = _propagated_terms(ent, dets, cfg, shift, _shared_blocks(ent.A, P0f), ln_La)
        assign = _solve(terms.cost, cfg)
        converged[:] = True
        return _result(terms, assign, M, None, None, converged, n_run)

    c0f = np.zeros((F, n_c)) if c0 is None else _frames(c0, F, (n_c,))
    assert c0f is not None
    A_st = _valid_A(ent).reshape(F, N * m, n_c)
    AP = A_st @ P0f
    C = AP @ np.swapaxes(A_st, -1, -2)  # prior covariance of the stacked shifts A_i c
    s0 = (A_st @ c0f[..., None])[..., 0]
    s_hat, C_post = s0.copy(), C.copy()
    cost = np.full((F, N, M), np.inf)
    d2 = np.full((F, N, M), np.inf)
    gate = np.zeros((F, N, M), dtype=bool)
    used = np.zeros((F, N, M), dtype=bool)
    assign = np.full((F, N), -1, dtype=np.int64)
    c_out = np.array(c0f, copy=True) if cfg.posterior_outputs else None
    P_out = np.array(P0f, copy=True) if cfg.posterior_outputs else None
    last: tuple[I64, _EntryGLS] | None = None  # frames and their latest GLS
    active = np.arange(F)
    for it in range(cfg.n_iter):
        e_a, d_a = ent.take(active), dets.take(active)
        terms = _propagated_terms(
            e_a,
            d_a,
            cfg,
            s_hat[active].reshape(active.size, N, m),  # explicit: N may be 0
            _diag_blocks(C_post[active], N, m),
            None if ln_La is None else ln_La[active],
        )
        a_new = _solve(terms.cost, cfg)
        n_run = it + 1
        same = (a_new == assign[active]).all(axis=1) if it > 0 else np.zeros(active.size, bool)
        cost[active], d2[active], gate[active], used[active] = (
            terms.cost,
            terms.d2,
            terms.gate,
            terms.used_depth,
        )
        assign[active] = a_new
        if it > 0 and last is not None and c_out is not None and P_out is not None and same.any():
            # converged frames: their latest GLS used exactly this assignment
            fr = active[same]
            sub = last[1].take(np.searchsorted(last[0], fr))
            c_out[fr], P_out[fr] = _posterior_from_entry_gls(sub, AP[fr], c0f[fr], P0f[fr])
        converged[active[same]] = True
        active, a_new = active[~same], a_new[~same]
        if active.size == 0 or it == cfg.n_iter - 1:
            break
        g = _gls_entry_space(ent.take(active), dets.take(active), a_new, cfg, C[active], s0[active])
        s_hat[active], C_post[active] = g.s_hat, g.C_post
        last = (active, g)
    if c_out is not None and P_out is not None and active.size:
        # frames whose final assignment has no GLS yet (not converged, or n_iter = 1)
        g = _gls_entry_space(
            ent.take(active), dets.take(active), assign[active], cfg, C[active], s0[active]
        )
        c_out[active], P_out[active] = _posterior_from_entry_gls(
            g, AP[active], c0f[active], P0f[active]
        )
    return _result(_Terms(cost, d2, gate, used), assign, M, c_out, P_out, converged, n_run)


def _result(
    terms: _Terms,
    assign: I64,
    M: int,
    c_hat: F64 | None,
    Sig_post: F64 | None,
    converged: B,
    n_run: int,
) -> Stage1Result:
    return Stage1Result(
        assignment=assign,
        det_assignment=invert_assignment(assign, M),
        cost=terms.cost,
        d2=terms.d2,
        gate=terms.gate,
        used_depth=terms.used_depth,
        total_cost=matching_cost(terms.cost, assign),
        c_hat=c_hat,
        Sigma_c_post=Sig_post,
        converged=converged,
        n_iter=n_run,
    )


def stage1(
    entries: EntryBatch,
    detections: DetectionBatch,
    cfg: Stage1Config,
    *,
    c0: ArrayLike | None = None,
    P0: ArrayLike | None = None,
    ln_La: ArrayLike | None = None,
) -> Stage1Result:
    """Run M5 stage 1 on ``F`` frames (README M5, "Stage 1, per wrist frame").

    Args:
        entries: predicted entries (``F`` frames, ``N`` entries; pad with ``valid=False``).
        detections: wrist detections (``F`` frames, ``M`` detections; pad with ``valid=False``).
        cfg: configuration (:func:`b5p_config`, :func:`b5_config`, :func:`full_s_config`).
        c0, P0: carried prior of the common correction (``(n_c,)``/``(F, n_c)`` and
            ``(n_c, n_c)``/``(F, n_c, n_c)``); default ``0`` and ``Sigma_c``. README M5
            (ADR-071): across frames ``c_hat`` is a slowly varying state whose propagated
            posterior gives the next prior ``(c_bar_t, P_t)``, ``(0, Sigma_c)`` at the first
            frame (see :func:`carry_common_correction`); the GLS update starts from it. The
            full-S ablation uses them as a fixed prior (shift ``A_i c0``, covariance
            ``A_i P0 A_i^T``); B5 ignores them.
        ln_La: M4b appearance log-ratios ``ln L^a_ij``, ``(F, N, M)``; default 0.

    Returns:
        :class:`Stage1Result` with assignments, costs, gates, ``c_hat`` and ``Sigma_c|t``.
    """
    F, N = entries.shape
    if detections.shape[0] != F:
        raise ValueError("entries and detections must have the same number of frames")
    if entries.u_hat.shape[-1] != 2 or detections.u.shape[-1] != 2:
        raise ValueError("u_hat and u must end in 2 (pixels)")
    lnLa = (
        None
        if ln_La is None
        else np.broadcast_to(np.asarray(ln_La, float), (F, N, detections.shape[1]))
    )
    c0a = None if c0 is None else np.asarray(c0, dtype=np.float64)
    P0a = None if P0 is None else np.asarray(P0, dtype=np.float64)
    parts = []
    step = max(1, cfg.chunk)
    for k in range(0, max(F, 1), step):
        sl = slice(k, min(k + step, F))
        parts.append(
            _stage1_chunk(
                entries.take(sl),
                detections.take(sl),
                cfg,
                None if c0a is None else (c0a[sl] if c0a.ndim == 2 else c0a),
                None if P0a is None else (P0a[sl] if P0a.ndim == 3 else P0a),
                None if lnLa is None else lnLa[sl],
            )
        )
    if len(parts) == 1:
        return parts[0]

    def cat(name: str) -> F64 | None:
        vals = [getattr(p, name) for p in parts]
        return None if vals[0] is None else np.concatenate(vals, axis=0)

    return Stage1Result(
        assignment=cat("assignment"),  # type: ignore[arg-type]
        det_assignment=cat("det_assignment"),  # type: ignore[arg-type]
        cost=cat("cost"),  # type: ignore[arg-type]
        d2=cat("d2"),  # type: ignore[arg-type]
        gate=cat("gate"),  # type: ignore[arg-type]
        used_depth=cat("used_depth"),  # type: ignore[arg-type]
        total_cost=cat("total_cost"),  # type: ignore[arg-type]
        c_hat=cat("c_hat"),
        Sigma_c_post=cat("Sigma_c_post"),
        converged=cat("converged"),  # type: ignore[arg-type]
        n_iter=max(p.n_iter for p in parts),
    )


def stage1_frame(
    entries: EntryBatch,
    detections: DetectionBatch,
    cfg: Stage1Config,
    **kw: ArrayLike | None,
) -> Stage1Result:
    """Single-frame reference: like :func:`stage1` with the scipy augmented-matrix solver."""
    return stage1(entries, detections, replace(cfg, solver="scipy"), **kw)


def carry_common_correction(
    c_hat: ArrayLike, Sigma_post: ArrayLike, Q: ArrayLike
) -> tuple[F64, F64]:
    """Random-walk prediction of the common correction to the next frame (README M5).

    Returns ``(c0, P0) = (c_hat, Sigma_post + Q)`` for the next frame's :func:`stage1`; the
    process noise ``Q`` (for example the latency jitter on the ``d_delta`` entry) is a
    configuration choice, not fixed by the README.
    """
    return np.asarray(c_hat, dtype=np.float64), np.asarray(Sigma_post, float) + np.asarray(Q, float)
