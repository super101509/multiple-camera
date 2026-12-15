"""G0 simulator world: look-alike fruit, the fixed camera G and ray-cast visibility.

Implements the scene part of README section 9 ("Simulator specification"): fruit are
ellipsoids with mean diameter ``d_bar ~ U(25, 35) mm`` (est.); a target and a twin at
``rho * d_bar`` in a direction uniform on the sphere, subject to G visibility of the target
``>= 50 %``; plus 0-3 extra fruit at ``rho >= 1`` from every other fruit. The plant sits
0.25-0.30 m in front of the robot base and G is pitched down 20-35 deg (README section 5,
"Placement"), at the distance ``D`` whose depth std is the cell's ``sigma_z^G``. G is
placed so that the 3D angle between the W viewing ray at handoff and the G optical axis
follows the approach-angle distribution, uniform 40-80 deg (README sections 5 and 9).

Visibility (README section 7, "Labelling procedure": amodal ellipsoids projected and
z-buffered against the other fruit) is computed by ray casting: every ellipsoid's
perspective silhouette is an exact ellipse; a fruit whose silhouette is inside the image
and overlaps no possible occluder is evaluated analytically, the others by casting rays
through ``K`` Vogel-spiral points spread uniformly over the silhouette and testing them
against the image border and every candidate occluder. The visible fraction ``nu`` is the
share of the amodal silhouette that is inside the image and unoccluded, ``A`` the visible
area in px and the visible centre the centroid of the visible part.

Conventions (README section 4): ``T_a_b`` maps frame b into frame a; B = ``base_link``
(x forward, y left, z up); camera frames are OpenCV optical frames; SI units. Every choice
README section 9 leaves open is listed in ``sim/g0/SPEC.md`` ("World").
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.core.se3 import inv_se3, make_pose, transform_points
from dpt.platform.reach import direction_from_angles, sample_view_poses
from dpt.platform.so101 import SO101, unit
from sim.g0.config import Cell, SimConfig

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]
B = NDArray[np.bool_]

TARGET, TWIN = 0, 1  # fruit slots; slots 2.. hold the extra fruit


# --------------------------------------------------------------------------- small helpers


def vogel_disk(n: int) -> F64:
    """``n`` Vogel-spiral points uniformly spread over the unit disk, centred, ``(n, 2)``.

    Point ``k`` sits at radius ``sqrt((k + 0.5) / n)`` and angle ``k`` times the golden
    angle; the set's mean is subtracted so a fully visible disk has its centroid at 0.
    """
    if n < 1:
        raise ValueError("need at least one sample")
    k = np.arange(n, dtype=np.float64)
    r = np.sqrt((k + 0.5) / n)
    phi = k * np.pi * (3.0 - np.sqrt(5.0))
    pts = np.stack([r * np.cos(phi), r * np.sin(phi)], axis=-1)
    return pts - pts.mean(axis=0)


def random_unit_vectors(n: int, rng: np.random.Generator) -> F64:
    """``n`` directions uniform on the sphere, ``(n, 3)``."""
    return unit(rng.standard_normal((n, 3)))


def random_rotations(n: int, rng: np.random.Generator) -> F64:
    """``n`` rotations uniform on SO(3) (Haar, from uniform unit quaternions), ``(n, 3, 3)``."""
    q = unit(rng.standard_normal((n, 4)))
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((n, 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z)
    R[:, 0, 1] = 2 * (x * y - z * w)
    R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w)
    R[:, 1, 1] = 1 - 2 * (x * x + z * z)
    R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w)
    R[:, 2, 1] = 2 * (y * z + x * w)
    R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def angle_between(a: ArrayLike, b: ArrayLike) -> F64:
    """Angle (rad) between vectors along the last axis (robust ``atan2`` form)."""
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    cross = np.linalg.norm(np.cross(a, b), axis=-1)
    return np.arctan2(cross, np.einsum("...i,...i->...", a, b))


def ellipsoid_semi_axes(d_bar: ArrayLike, elongation: ArrayLike) -> F64:
    """Semi-axes ``(a, a, c)`` with ``c = e a`` and mean diameter ``2 (2a + c) / 3 = d_bar``.

    The mean diameter is the arithmetic mean of the three principal diameters (est.; the
    README defines ``d_bar`` only as the mean diameter). Shape ``(..., 3)``.
    """
    d_bar = np.asarray(d_bar, dtype=np.float64)
    e = np.asarray(elongation, dtype=np.float64)
    a = 3.0 * d_bar / (2.0 * (2.0 + e))
    a, e = np.broadcast_arrays(a, e)
    return np.stack([a, a, e * a], axis=-1)


def shape_matrices(R: ArrayLike, semi_axes: ArrayLike) -> tuple[F64, F64]:
    """``(Q, C)``: the ellipsoid is ``(p - c)^T Q (p - c) <= 1`` and ``C = Q^-1``.

    ``R`` holds the principal axes as columns (``(..., 3, 3)``), ``semi_axes`` the
    semi-axis lengths (``(..., 3)``).
    """
    R = np.asarray(R, dtype=np.float64)
    s = np.asarray(semi_axes, dtype=np.float64)
    Rt = np.swapaxes(R, -1, -2)
    Q = (R * (1.0 / s**2)[..., None, :]) @ Rt
    C = (R * (s**2)[..., None, :]) @ Rt
    return Q, C


def rotate_shapes(R_a_b: ArrayLike, M_b: ArrayLike) -> F64:
    """Express quadric matrices given in frame b in frame a: ``R M R^T``."""
    R = np.asarray(R_a_b, dtype=np.float64)
    return R @ np.asarray(M_b, dtype=np.float64) @ np.swapaxes(R, -1, -2)


def _contact_search(c1: F64, C1: F64, c2: F64, C2: F64) -> tuple[F64, F64]:
    """Golden-section maximiser ``(l*, F(l*))`` of the Perram-Wertheim function (see below)."""
    r = c2 - c1

    def f(lam: F64) -> F64:
        M = (1.0 - lam)[..., None, None] * C1 + lam[..., None, None] * C2
        sol = np.linalg.solve(M, r[..., None])[..., 0]
        return lam * (1.0 - lam) * np.einsum("...i,...i->...", r, sol)

    shape = np.broadcast_shapes(r.shape[:-1], C1.shape[:-2], C2.shape[:-2])
    lo, hi = np.zeros(shape), np.ones(shape)
    g = 0.5 * (np.sqrt(5.0) - 1.0)
    x1, x2 = hi - g * (hi - lo), lo + g * (hi - lo)
    f1, f2 = f(x1), f(x2)
    for _ in range(40):  # the bracket shrinks to 0.618^40, about 4e-9
        right = f1 < f2
        lo = np.where(right, x1, lo)
        hi = np.where(right, hi, x2)
        new = np.where(right, lo + g * (hi - lo), hi - g * (hi - lo))
        fn = f(new)
        x1, f1, x2, f2 = (
            np.where(right, x2, new),
            np.where(right, f2, fn),
            np.where(right, new, x1),
            np.where(right, fn, f1),
        )
    return np.where(f1 >= f2, x1, x2), np.maximum(f1, f2)


def ellipsoid_contact(c1: ArrayLike, C1: ArrayLike, c2: ArrayLike, C2: ArrayLike) -> F64:
    """Perram-Wertheim contact value ``max_l F(l)``: > 1 disjoint, = 1 touching, < 1 overlap.

    ``F(l) = l (1 - l) r^T [(1 - l) C1 + l C2]^-1 r`` with ``r = c2 - c1`` and ``C = Q^-1``
    (J. W. Perram and M. S. Wertheim, J. Comput. Phys. 58, 1985); ``F`` is concave on
    [0, 1], so a golden-section search finds the maximum. For spheres it equals
    ``(|r| / (r1 + r2))^2``. Batched over leading axes.
    """
    c1, C1, c2, C2 = (np.asarray(a, dtype=np.float64) for a in (c1, C1, c2, C2))
    return _contact_search(c1, C1, c2, C2)[1]


def separating_planes(
    centre: ArrayLike, R: ArrayLike, semi_axes: ArrayLike, valid: ArrayLike
) -> tuple[F64, F64]:
    """A separating plane for every pair of (disjoint) fruit.

    Returns unit normals ``(..., N, N, 3)`` and offsets ``(..., N, N)`` such that
    ``h_ij(p) = n_ij^T p - b_ij`` is negative on fruit ``i`` and positive on fruit ``j``
    (antisymmetric in ``i, j``). A camera centre ``o`` with ``h_ij(o) > 0`` lies on fruit
    ``j``'s side, so ``j`` may hide part of ``i`` but never the reverse (a ray from ``o``
    crosses the plane once). The plane is the common tangent plane of the two ellipsoids
    scaled about their centres until they touch, at the Perram-Wertheim contact point
    ``x(l*)``, the minimiser of ``l (x - c_i)^T Q_i (x - c_i) + (1 - l) (x - c_j)^T Q_j
    (x - c_j)``. Pairs with an invalid fruit get a zero normal and offset.
    """
    centre = np.asarray(centre, dtype=np.float64)
    valid = np.asarray(valid, dtype=bool)
    batch, N = centre.shape[:-2], centre.shape[-2]
    iu, ju = np.triu_indices(N, 1)
    pair_ok = valid[..., iu] & valid[..., ju]
    Q, C = shape_matrices(
        np.where(valid[..., None, None], R, np.eye(3)),
        np.where(valid[..., None], semi_axes, 1.0),
    )
    c = np.where(valid[..., None], centre, 0.0)
    c1 = c[..., iu, :]
    c2 = np.where(pair_ok[..., None], c[..., ju, :], c1 + np.array([10.0, 0.0, 0.0]))
    Q1, Q2 = Q[..., iu, :, :], Q[..., ju, :, :]
    lam, _ = _contact_search(c1, C[..., iu, :, :], c2, C[..., ju, :, :])
    A = lam[..., None, None] * Q1 + (1.0 - lam)[..., None, None] * Q2
    rhs = lam[..., None] * (Q1 @ c1[..., None])[..., 0]
    rhs += (1.0 - lam)[..., None] * (Q2 @ c2[..., None])[..., 0]
    x = np.linalg.solve(A, rhs[..., None])[..., 0]
    n = unit((Q1 @ (x - c1)[..., None])[..., 0])
    b = np.einsum("...i,...i->...", n, x)
    n = np.where(pair_ok[..., None], n, 0.0)
    b = np.where(pair_ok, b, 0.0)
    normal = np.zeros(batch + (N, N, 3))
    offset = np.zeros(batch + (N, N))
    normal[..., iu, ju, :] = n
    normal[..., ju, iu, :] = -n
    offset[..., iu, ju] = b
    offset[..., ju, iu] = -b
    return normal, offset


def occluder_mask(normal: ArrayLike, offset: ArrayLike, camera_centre: ArrayLike) -> B:
    """``mask[..., i, j]``: fruit ``j`` may occlude fruit ``i`` seen from ``camera_centre``.

    ``normal``/``offset`` from :func:`separating_planes` (``(..., N, N, 3)``, ``(..., N, N)``),
    ``camera_centre`` ``(..., 3)`` in the same frame. Conservative within 1 mm of a plane.
    """
    o = np.asarray(camera_centre, dtype=np.float64)
    h = np.einsum("...ijk,...k->...ij", np.asarray(normal, dtype=np.float64), o)
    return (h - np.asarray(offset, dtype=np.float64)) > -1e-3


# ------------------------------------------------------------------------------ visibility


@dataclass(frozen=True, eq=False)
class Visibility:
    """Per-fruit visibility in one camera; arrays have the batch shape ``(..., N)``.

    Attributes:
        nu: visible fraction of the amodal silhouette (inside the image, unoccluded).
        area_visible: visible area in px^2 (``nu * area_amodal``); README's ``A_W`` in W.
        area_amodal: area of the whole projected silhouette in px^2.
        centre_visible: centroid of the visible part, px (NaN where ``nu == 0``).
        centre_amodal: centre of the silhouette ellipse, px (NaN if not rendered).
        centre_projected: projection of the 3D centre, px (NaN if not rendered).
        box: bounding box ``(u0, v0, u1, v1)`` of the visible part, px (NaN if ``nu == 0``).
        z_centre: depth (optical z) of the ellipsoid centre, m.
        z_surface: depth of the visible surface along the ray through the visible centre
            (or, if that ray hits an occluder or misses the fruit, at the visible sample
            nearest to the visible centre), m; NaN where ``nu == 0``.
        rendered: the silhouette is defined (valid fruit, camera outside the ellipsoid and
            the whole ellipsoid at least ``z_near`` in front of the camera).
    """

    nu: F64
    area_visible: F64
    area_amodal: F64
    centre_visible: F64
    centre_amodal: F64
    centre_projected: F64
    box: F64
    z_centre: F64
    z_surface: F64
    rendered: B


def _ray_hits(x: F64, Q: F64, w: F64, gamma: F64) -> tuple[F64, F64]:
    """Near intersection depth ``t`` and discriminant of rays ``(x, y, 1) t`` with ellipsoids.

    ``x`` is ``(..., 2)`` in normalised image coordinates; ``Q`` ``(..., 3, 3)``,
    ``w = Q c`` ``(..., 3)`` and ``gamma = c^T Q c - 1`` broadcast against ``x[..., 0]``.
    The ray hits where ``disc >= 0``; the hit point has optical depth ``t``.
    """
    x0, x1 = x[..., 0], x[..., 1]
    dQd = (
        Q[..., 0, 0] * x0 * x0
        + 2.0 * Q[..., 0, 1] * x0 * x1
        + Q[..., 1, 1] * x1 * x1
        + 2.0 * Q[..., 0, 2] * x0
        + 2.0 * Q[..., 1, 2] * x1
        + Q[..., 2, 2]
    )
    dw = w[..., 0] * x0 + w[..., 1] * x1 + w[..., 2]
    disc = dw * dw - dQd * gamma
    t = (dw - np.sqrt(np.maximum(disc, 0.0))) / dQd
    return t, disc


def visibility(
    cam: PinholeCamera,
    centre: ArrayLike,
    Q: ArrayLike,
    valid: ArrayLike | None = None,
    *,
    extent: ArrayLike | None = None,
    occluders: ArrayLike | None = None,
    n_samples: int = 512,
    z_near: float = 0.01,
    block: int = 2048,
) -> Visibility:
    """Ray-cast visibility of ``N`` ellipsoids per view (README section 9; see module doc).

    Args:
        cam: pinhole intrinsics of the view (OpenCV optical frame).
        centre: ellipsoid centres in the camera frame, ``(..., N, 3)`` m.
        Q: shape matrices in the camera frame, ``(..., N, 3, 3)`` (``x^T Q x <= 1``).
        valid: fruit that exist, ``(..., N)``; others are invisible and never occlude.
        extent: largest semi-axis of every fruit, ``(..., N)`` m (computed from ``Q`` if
            None); used for the near-plane test and the depth pre-screen of occluders.
        occluders: ``(..., N, N)``, ``[i, j]`` True where fruit ``j`` may occlude fruit
            ``i`` (:func:`occluder_mask`); None: every pair may (slower, same result).
        n_samples: Vogel points per partially visible silhouette.
        z_near: a fruit is rendered only if it lies entirely beyond this depth (m).
        block: partially visible fruit processed per vectorised block.
    """
    centre = np.asarray(centre, dtype=np.float64)
    Q = np.asarray(Q, dtype=np.float64)
    batch, N = centre.shape[:-2], centre.shape[-2]
    c = centre.reshape(-1, N, 3)
    Qf = np.broadcast_to(Q, batch + (N, 3, 3)).reshape(-1, N, 3, 3)
    nb = c.shape[0]
    val = (
        np.ones((nb, N), dtype=bool)
        if valid is None
        else np.broadcast_to(np.asarray(valid, dtype=bool), batch + (N,)).reshape(nb, N)
    )
    fx, fy, cx, cy = cam.fx, cam.fy, cam.cx, cam.cy

    w = (Qf @ c[..., None])[..., 0]
    gamma = np.einsum("...i,...i->...", c, w) - 1.0
    if extent is None:
        lam = np.linalg.eigvalsh(Qf)
        ext = 1.0 / np.sqrt(np.maximum(lam[..., 0], 1e-300))  # largest semi-axis
    else:
        ext = np.broadcast_to(np.asarray(extent, dtype=np.float64), batch + (N,)).reshape(nb, N)
        ext = np.where(val, ext, 0.0)
    zc = c[..., 2]
    rendered = val & (gamma > 0.0) & (zc - ext > z_near)

    A = gamma[..., None, None] * Qf - w[..., :, None] * w[..., None, :]
    eye2 = np.eye(2)
    Axx = np.where(rendered[..., None, None], A[..., :2, :2], eye2)
    det = Axx[..., 0, 0] * Axx[..., 1, 1] - Axx[..., 0, 1] * Axx[..., 1, 0]
    rendered &= (det > 0.0) & (Axx[..., 0, 0] > 0.0)
    Axx = np.where(rendered[..., None, None], Axx, eye2)
    det = np.where(rendered, det, 1.0)
    inv = np.empty_like(Axx)
    inv[..., 0, 0] = Axx[..., 1, 1] / det
    inv[..., 1, 1] = Axx[..., 0, 0] / det
    inv[..., 0, 1] = -Axx[..., 0, 1] / det
    inv[..., 1, 0] = -Axx[..., 1, 0] / det
    Ax1 = np.where(rendered[..., None], A[..., :2, 2], 0.0)
    m = -(inv @ Ax1[..., None])[..., 0]  # silhouette centre, normalised coordinates
    kappa = np.einsum("...i,...ij,...j->...", m, Axx, m) - np.where(rendered, A[..., 2, 2], -1.0)
    rendered &= kappa > 0.0
    kappa = np.where(rendered, kappa, 1.0)
    S_n = kappa[..., None, None] * inv  # (x - m)^T S_n^-1 (x - m) <= 1
    Fd = np.array([fx, fy])
    S_px = S_n * np.outer(Fd, Fd)
    cpx = m * Fd + np.array([cx, cy])
    det_px = S_px[..., 0, 0] * S_px[..., 1, 1] - S_px[..., 0, 1] ** 2
    area = np.where(rendered, np.pi * np.sqrt(np.maximum(det_px, 0.0)), 0.0)
    hx, hy = np.sqrt(S_px[..., 0, 0]), np.sqrt(S_px[..., 1, 1])
    bbox = np.stack([cpx[..., 0] - hx, cpx[..., 1] - hy, cpx[..., 0] + hx, cpx[..., 1] + hy], -1)
    W, H = float(cam.width), float(cam.height)
    inside = (bbox[..., 0] >= 0.0) & (bbox[..., 1] >= 0.0) & (bbox[..., 2] <= W)
    inside &= bbox[..., 3] <= H
    outside = (bbox[..., 2] < 0.0) | (bbox[..., 0] > W) | (bbox[..., 3] < 0.0) | (bbox[..., 1] > H)
    tr = S_px[..., 0, 0] + S_px[..., 1, 1]
    r_circ = np.sqrt(0.5 * (tr + np.sqrt(np.maximum(tr * tr - 4.0 * det_px, 0.0))))

    # candidate occluders: cand[b, i, j] = fruit j may hide part of fruit i
    dcen = np.linalg.norm(cpx[:, :, None, :] - cpx[:, None, :, :], axis=-1)
    cand = rendered[:, :, None] & rendered[:, None, :] & ~np.eye(N, dtype=bool)
    cand &= dcen < (r_circ[:, :, None] + r_circ[:, None, :])
    cand &= (zc - ext)[:, None, :] < (zc + ext)[:, :, None]
    if occluders is not None:
        cand &= np.broadcast_to(np.asarray(occluders, dtype=bool), batch + (N, N)).reshape(nb, N, N)
    clean = rendered & inside & ~cand.any(axis=-1)
    partial = rendered & ~clean & ~outside

    nu = np.zeros((nb, N))
    area_vis = np.zeros((nb, N))
    c_vis = np.full((nb, N, 2), np.nan)
    box = np.full((nb, N, 4), np.nan)
    z_surf = np.full((nb, N), np.nan)

    # fully visible: analytic
    nu[clean] = 1.0
    area_vis[clean] = area[clean]
    c_vis[clean] = cpx[clean]
    box[clean] = bbox[clean]
    t_c, _ = _ray_hits(m[clean], Qf[clean], w[clean], gamma[clean])
    z_surf[clean] = t_c

    # partially visible: Vogel samples over the silhouette
    idx_all = np.flatnonzero(partial.ravel())
    if idx_all.size:
        s = vogel_disk(n_samples)
        K = len(s)
        Ln = np.linalg.cholesky(S_n.reshape(-1, 2, 2)[idx_all])
        m_f = m.reshape(-1, 2)
        Q_f = Qf.reshape(-1, 3, 3)
        w_f = w.reshape(-1, 3)
        g_f = gamma.reshape(-1)
        for lo in range(0, idx_all.size, block):
            idx = idx_all[lo : lo + block]
            L = Ln[lo : lo + block]
            b_i, i_i = np.divmod(idx, N)
            mp = m_f[idx]
            x0 = mp[:, 0:1] + L[:, 0, 0:1] * s[:, 0]
            x1 = mp[:, 1:2] + L[:, 1, 0:1] * s[:, 0] + L[:, 1, 1:2] * s[:, 1]
            x = np.stack([x0, x1], axis=-1)  # (P, K, 2), L is lower triangular
            u = x[..., 0] * fx + cx
            v = x[..., 1] * fy + cy
            inimg = (u >= 0.0) & (u <= W) & (v >= 0.0) & (v <= H)
            t_own, _ = _ray_hits(x, Q_f[idx][:, None], w_f[idx][:, None], g_f[idx][:, None])
            occl = np.zeros(inimg.shape, dtype=bool)
            for j in range(N):
                rows = np.flatnonzero(cand[b_i, i_i, j])
                if rows.size == 0:
                    continue
                bj = b_i[rows]
                t_j, disc_j = _ray_hits(
                    x[rows], Qf[bj, j][:, None], w[bj, j][:, None], gamma[bj, j][:, None]
                )
                occl[rows] |= (disc_j >= 0.0) & (t_j > 0.0) & (t_j < t_own[rows])
            vis = inimg & ~occl
            cnt = vis.sum(axis=1)
            frac = cnt / K
            has = cnt > 0
            safe = np.maximum(cnt, 1)
            uc = np.where(vis, u, 0.0).sum(axis=1) / safe
            vc = np.where(vis, v, 0.0).sum(axis=1) / safe
            bb = np.stack(
                [
                    np.where(vis, u, np.inf).min(axis=1),
                    np.where(vis, v, np.inf).min(axis=1),
                    np.where(vis, u, -np.inf).max(axis=1),
                    np.where(vis, v, -np.inf).max(axis=1),
                ],
                axis=-1,
            )
            # surface depth along the ray through the visible centre (if it hits this fruit
            # unoccluded), else at the visible sample nearest to the visible centre
            xc = np.stack([(uc - cx) / fx, (vc - cy) / fy], axis=-1)
            tc, discc = _ray_hits(xc, Q_f[idx], w_f[idx], g_f[idx])
            occ_c = np.zeros(idx.size, dtype=bool)
            for j in range(N):
                rows = np.flatnonzero(cand[b_i, i_i, j])
                if rows.size == 0:
                    continue
                bj = b_i[rows]
                t_j, disc_j = _ray_hits(xc[rows], Qf[bj, j], w[bj, j], gamma[bj, j])
                occ_c[rows] |= (disc_j >= 0.0) & (t_j > 0.0) & (t_j < tc[rows])
            d2 = (x[..., 0] - xc[:, None, 0]) ** 2 + (x[..., 1] - xc[:, None, 1]) ** 2
            near = np.argmin(np.where(vis, d2, np.inf), axis=1)
            t_near = t_own[np.arange(idx.size), near]
            zs = np.where((discc >= 0.0) & ~occ_c, tc, t_near)

            fl = (b_i, i_i)
            nu[fl] = frac
            area_vis[fl] = frac * area[fl]
            c_vis[fl] = np.where(has[:, None], np.stack([uc, vc], axis=-1), np.nan)
            box[fl] = np.where(has[:, None], bb, np.nan)
            z_surf[fl] = np.where(has, zs, np.nan)

    with np.errstate(divide="ignore", invalid="ignore"):
        proj = cam.project(c)
    proj = np.where(rendered[..., None], proj, np.nan)
    out = {
        "nu": nu,
        "area_visible": area_vis,
        "area_amodal": area,
        "centre_visible": c_vis,
        "centre_amodal": np.where(rendered[..., None], cpx, np.nan),
        "centre_projected": proj,
        "box": box,
        "z_centre": zc,
        "z_surface": z_surf,
        "rendered": rendered,
    }
    return Visibility(**{k: v.reshape(batch + v.shape[1:]) for k, v in out.items()})


def fruit_in_camera(T_cam_B: ArrayLike, centre_B: ArrayLike, Q_B: ArrayLike) -> tuple[F64, F64]:
    """Fruit centres and shape matrices expressed in a camera frame.

    ``T_cam_B`` is ``(..., 4, 4)``; ``centre_B`` ``(..., N, 3)`` and ``Q_B``
    ``(..., N, 3, 3)`` are in B. Returns ``(centre_cam, Q_cam)``.
    """
    T = np.asarray(T_cam_B, dtype=np.float64)
    c = transform_points(T[..., None, :, :], centre_B)
    Qc = rotate_shapes(T[..., None, :3, :3], Q_B)
    return c, Qc


# ---------------------------------------------------------------------------- G placement


def feasible_pitch(
    elevation: ArrayLike, theta: ArrayLike, pitch_range: tuple[float, float]
) -> tuple[F64, F64]:
    """Interval of G pitches (rad, looking down) that admit the approach angle ``theta``.

    With W looking down at elevation ``e`` and G at pitch ``p``, the angle between the two
    viewing directions ranges over ``[|e - p|, pi - e - p]`` as their azimuth difference
    goes from 0 to pi; returns ``(lo, hi)`` (empty where ``lo > hi``).
    """
    e = np.asarray(elevation, dtype=np.float64)
    th = np.asarray(theta, dtype=np.float64)
    lo = np.maximum(pitch_range[0], e - th)
    hi = np.minimum(np.minimum(pitch_range[1], e + th), np.pi - th - e)
    return lo, hi


def g_axis_from_view(
    view_dir: ArrayLike, theta: ArrayLike, pitch: ArrayLike, sign: ArrayLike
) -> tuple[F64, F64]:
    """G optical axis (looking direction, in B) at angle ``theta`` from ``view_dir``.

    ``pitch`` (rad, looking down) is the G elevation; the azimuth offset ``da`` from the W
    viewing azimuth solves ``cos theta = cos e cos p cos da + sin e sin p`` and ``sign``
    (+1 or -1) puts G to the left or right of the W approach. Returns ``(g, signed da)``.
    """
    v = unit(view_dir)
    th = np.asarray(theta, dtype=np.float64)
    p = np.asarray(pitch, dtype=np.float64)
    az = np.arctan2(v[..., 1], v[..., 0])
    e = np.arcsin(np.clip(-v[..., 2], -1.0, 1.0))
    den = np.cos(e) * np.cos(p)
    num = np.cos(th) - np.sin(e) * np.sin(p)
    with np.errstate(divide="ignore", invalid="ignore"):
        cos_da = np.where(np.abs(den) > 1e-12, num / den, 1.0)
    da = np.sign(np.asarray(sign, dtype=np.float64)) * np.arccos(np.clip(cos_da, -1.0, 1.0))
    return direction_from_angles(az + da, p), da


def g_camera_pose(target: ArrayLike, g_axis: ArrayLike, distance: ArrayLike) -> F64:
    """``Y = T_G_B`` of a G camera at ``distance`` from ``target`` looking along ``g_axis``.

    The optical axis passes through the target; image x is horizontal (no roll), image y
    points down (OpenCV). ``target``, ``g_axis`` are ``(..., 3)`` in B.
    """
    g = unit(g_axis)
    up = np.array([0.0, 0.0, 1.0])
    x = unit(np.cross(g, up))
    y = np.cross(g, x)
    R_B_G = np.stack([x, y, g], axis=-1)
    centre = np.asarray(target, dtype=np.float64) - np.asarray(distance, float)[..., None] * g
    return inv_se3(make_pose(R_B_G, centre))


def cone_directions(axis: ArrayLike, theta: ArrayLike, phi: ArrayLike) -> F64:
    """Unit vectors at angle ``theta`` from ``axis``, at azimuth ``phi`` around it."""
    a = unit(axis)
    ref = np.where(np.abs(a[..., 2:3]) < 0.9, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
    e1 = unit(np.cross(a, ref))
    e2 = np.cross(a, e1)
    th = np.asarray(theta, dtype=np.float64)[..., None]
    ph = np.asarray(phi, dtype=np.float64)[..., None]
    return np.cos(th) * a + np.sin(th) * (np.cos(ph) * e1 + np.sin(ph) * e2)


# ---------------------------------------------------------------------------------- world


@dataclass(frozen=True, eq=False)
class World:
    """Scene of ``E`` episodes with ``N`` fruit slots (README section 9); frame B, SI units.

    Slot 0 is the target, slot 1 the twin and slots 2.. the extra fruit (valid slots are
    contiguous). Attributes:
        d_bar: mean fruit diameter (all fruit of an episode), ``(E,)`` m.
        rho: twin spacing ``|c_twin - c_target| / d_bar``, ``(E,)``.
        fruit_valid: ``(E, N)``; centre_B ``(E, N, 3)`` (NaN in empty slots); R_B_F
            ``(E, N, 3, 3)`` principal axes (column 2 = long axis); semi_axes ``(E, N, 3)``.
        n_extra, n_extra_dropped: extra fruit placed, and drawn but not placeable, ``(E,)``.
        twin_dir_B: unit direction target -> twin, ``(E, 3)``.
        view_dir_B, view_distance, view_q: the natural wrist view at the true target used
            to place G (``dpt.platform.reach.sample_view_poses``), ``(E, 3)``, ``(E,)``,
            ``(E, 5)``.
        approach_angle: drawn angle ``theta`` between the W viewing direction and the G
            optical axis, ``(E,)`` rad (README sections 5 and 9).
        g_pitch, g_azimuth_offset: G pitch (looking down) and azimuth offset from the W
            viewing azimuth, ``(E,)`` rad; g_distance ``D`` ``(E,)`` m; g_axis_B ``(E, 3)``.
        T_G_B: true robot-world pose ``Y`` (G optical frame from B), ``(E, 4, 4)``.
        vis_G: visibility of every fruit in G, ``(E, N)`` arrays.
        sep_normal, sep_offset: separating plane of every fruit pair in B,
            ``(E, N, N, 3)`` and ``(E, N, N)`` (:func:`separating_planes`; occlusion order).
        n_view_rounds, n_twin_rounds: rejection-sampling diagnostics, ``(E,)``.
    """

    d_bar: F64
    rho: F64
    fruit_valid: B
    centre_B: F64
    R_B_F: F64
    semi_axes: F64
    n_extra: I64
    n_extra_dropped: I64
    twin_dir_B: F64
    view_dir_B: F64
    view_distance: F64
    view_q: F64
    approach_angle: F64
    g_pitch: F64
    g_azimuth_offset: F64
    g_distance: F64
    g_axis_B: F64
    T_G_B: F64
    vis_G: Visibility
    sep_normal: F64
    sep_offset: F64
    n_view_rounds: I64
    n_twin_rounds: I64

    @property
    def n_episodes(self) -> int:
        return int(self.d_bar.shape[0])

    @property
    def n_slots(self) -> int:
        return int(self.fruit_valid.shape[1])

    @property
    def target_B(self) -> F64:
        return self.centre_B[:, TARGET]

    @property
    def nu_G(self) -> F64:
        return self.vis_G.nu

    def shapes(self) -> tuple[F64, F64]:
        """``(Q_B, C_B)`` shape matrices in B, ``(E, N, 3, 3)`` (identity in empty slots)."""
        semi = np.where(self.fruit_valid[..., None], self.semi_axes, 1.0)
        R = np.where(self.fruit_valid[..., None, None], self.R_B_F, np.eye(3))
        return shape_matrices(R, semi)

    def take(self, idx: ArrayLike) -> World:
        """Episodes ``idx`` (index array or boolean mask)."""
        return take_rows(self, idx)

    def extent(self) -> F64:
        """Largest semi-axis of every fruit, ``(E, N)`` m (0 in empty slots)."""
        return np.where(self.fruit_valid, np.nanmax(np.nan_to_num(self.semi_axes), -1), 0.0)


def _static(obj: object) -> tuple[str, ...]:
    return tuple(getattr(type(obj), "_static_fields", ()))


def take_rows[T](obj: T, idx: ArrayLike) -> T:
    """Index every array field (and nested dataclass) of ``obj`` along its first axis.

    Fields named in the class attribute ``_static_fields`` and non-array fields are kept.
    """
    static = _static(obj)
    kw = {}
    for f in dataclasses.fields(obj):  # type: ignore[arg-type]
        val = getattr(obj, f.name)
        if f.name in static:
            kw[f.name] = val
        elif isinstance(val, np.ndarray):
            kw[f.name] = val[idx]
        elif dataclasses.is_dataclass(val) and not isinstance(val, type):
            kw[f.name] = take_rows(val, idx)
        else:
            kw[f.name] = val
    return type(obj)(**kw)


def concat_rows[T](parts: list[T]) -> T:
    """Concatenate dataclasses of one type along the first axis (inverse of :func:`take_rows`)."""
    first = parts[0]
    static = _static(first)
    kw = {}
    for f in dataclasses.fields(first):  # type: ignore[arg-type]
        val = getattr(first, f.name)
        if f.name in static:
            kw[f.name] = val
        elif isinstance(val, np.ndarray):
            kw[f.name] = np.concatenate([getattr(p, f.name) for p in parts], axis=0)
        elif dataclasses.is_dataclass(val) and not isinstance(val, type):
            kw[f.name] = concat_rows([getattr(p, f.name) for p in parts])
        else:
            kw[f.name] = val
    return type(first)(**kw)


def _sample_targets(n: int, rng: np.random.Generator, cfg: SimConfig) -> F64:
    wc = cfg.world
    return np.stack(
        [
            rng.uniform(*wc.target_x, n),
            rng.uniform(*wc.target_y, n),
            rng.uniform(*wc.target_z, n),
        ],
        axis=-1,
    )


def _views_and_pitch(
    robot: SO101,
    target: F64,
    theta: F64,
    rng: np.random.Generator,
    cfg: SimConfig,
    cam_W: PinholeCamera,
) -> tuple[F64, F64, F64, F64, F64, I64]:
    """Natural wrist views at the true targets that admit a G pitch for ``theta``.

    For each episode a view is drawn with :func:`dpt.platform.reach.sample_view_poses`
    (the default proposal restricted to the reachable set, aim = true target); views whose
    elevation admits no G pitch in the configured range for the episode's ``theta`` are
    redrawn (``theta`` is never redrawn, so its distribution is exact). Targets without
    any reachable view are redrawn. Returns
    ``(target, view_dir, distance, q, pitch, n_rounds)``.
    """
    wc = cfg.world
    E = len(target)
    p_rng = np.deg2rad(wc.g_pitch_deg)
    view_dir = np.full((E, 3), np.nan)
    dist = np.full(E, np.nan)
    q = np.full((E, robot.n_dof), np.nan)
    pitch = np.full(E, np.nan)
    rounds = np.zeros(E, dtype=np.int64)
    target = target.copy()
    pending = np.arange(E)
    for _ in range(wc.max_view_rounds):
        if pending.size == 0:
            break
        rounds[pending] += 1
        vp = sample_view_poses(
            robot,
            target[pending],
            rng,
            1,
            targets=target[pending],
            config=cfg.episode.view,
            camera=cam_W,
        )
        lo, hi = feasible_pitch(vp.elevation, theta[pending], (p_rng[0], p_rng[1]))
        ok = vp.success & (lo <= hi)
        rows = pending[ok]
        view_dir[rows] = vp.view_dir[ok]
        dist[rows] = vp.aim_distance[ok]
        q[rows] = vp.q[ok]
        pitch[rows] = rng.uniform(lo[ok], hi[ok])
        unreachable = pending[~vp.success]
        if unreachable.size:
            target[unreachable] = _sample_targets(unreachable.size, rng, cfg)
        pending = pending[~ok]
    if pending.size:
        raise RuntimeError(
            f"{pending.size} episodes found no wrist view admitting a G pitch in "
            f"{wc.g_pitch_deg} deg after {wc.max_view_rounds} rounds"
        )
    return target, view_dir, dist, q, pitch, rounds


def _place_twin(
    target: F64,
    d_bar: F64,
    rho: float,
    semi: F64,
    g_axis: F64,
    T_G_B: F64,
    rng: np.random.Generator,
    cfg: SimConfig,
    cam_G: PinholeCamera,
) -> tuple[F64, F64, F64, I64]:
    """Twin direction, target and twin orientations, with G visibility of the target.

    The direction is uniform on the sphere and is redrawn only when the target's G
    visibility (with the twin as occluder) is below ``min_target_vis_G`` (README section
    9); intersecting ellipsoids redraw both orientations first (up to
    ``max_orientation_tries``), then the direction.
    """
    wc = cfg.world
    E = len(target)
    behind = wc.twin_direction == "behind_on_g_ray"
    u = g_axis.copy() if behind else random_unit_vectors(E, rng)
    R_T = random_rotations(E, rng)
    R_W = random_rotations(E, rng)
    rounds = np.zeros(E, dtype=np.int64)
    orient_tries = np.zeros(E, dtype=np.int64)
    pending = np.arange(E)
    for _ in range(wc.max_twin_rounds):
        if pending.size == 0:
            break
        p = pending
        rounds[p] += 1
        c_t = target[p]
        c_w = c_t + (rho * d_bar[p])[:, None] * u[p]
        Q_t, C_t = shape_matrices(R_T[p], semi[p, TARGET])
        Q_w, C_w = shape_matrices(R_W[p], semi[p, TWIN])
        disjoint = ellipsoid_contact(c_t, C_t, c_w, C_w) >= 1.0 - 1e-9
        ok = np.zeros(p.size, dtype=bool)
        if disjoint.any():
            k = np.flatnonzero(disjoint)
            cen = np.stack([c_t[k], c_w[k]], axis=1)
            QB = np.stack([Q_t[k], Q_w[k]], axis=1)
            cG, QG = fruit_in_camera(T_G_B[p[k]], cen, QB)
            vis = visibility(cam_G, cG, QG, n_samples=wc.n_samples_G, z_near=wc.z_near)
            ok[k] = vis.nu[:, TARGET] >= wc.min_target_vis_G
        rejected_vis = p[disjoint & ~ok]
        clash = p[~disjoint]
        orient_tries[clash] += 1
        new_dir = np.concatenate(
            [rejected_vis, clash[orient_tries[clash] >= wc.max_orientation_tries]]
        )
        orient_tries[new_dir] = 0
        if new_dir.size and not behind:
            u[new_dir] = random_unit_vectors(new_dir.size, rng)
        redo = np.concatenate([rejected_vis, clash])
        if redo.size:
            R_T[redo] = random_rotations(redo.size, rng)
            R_W[redo] = random_rotations(redo.size, rng)
        pending = redo
    if pending.size:
        raise RuntimeError(f"{pending.size} episodes found no admissible twin placement")
    return u, R_T, R_W, rounds


def lowest_point_z(centre: F64, R: F64, semi: F64) -> F64:
    """Lowest z of ellipsoids with centres ``(..., 3)``, principal axes ``R`` ``(..., 3, 3)``
    and semi-axes ``(..., 3)`` (support function along ``-e_z``)."""
    return centre[..., 2] - np.sqrt(np.sum((R[..., 2, :] * semi) ** 2, axis=-1))


def _place_extras(
    centre: F64,
    R: F64,
    semi: F64,
    valid: B,
    d_bar: F64,
    rho: float,
    n_want: I64,
    T_G_B: F64,
    rng: np.random.Generator,
    cfg: SimConfig,
    cam_G: PinholeCamera,
) -> tuple[I64, I64]:
    """Fill slots 2.. in place: volume-uniform in the shell around the target (SPEC.md).

    A candidate is accepted if its centre is at least ``extra_min_rho * d_bar`` from every
    other fruit, it does not intersect any of them, it lies entirely above the table plane
    ``WorldConfig.table_z`` and the target keeps its G visibility; after
    ``max_extra_tries`` the extra fruit is dropped (and the later slots with it).
    Returns ``(n_placed, n_dropped)``.
    """
    wc = cfg.world
    E, N = valid.shape
    placed = np.zeros(E, dtype=np.int64)
    target = centre[:, TARGET]
    r_in = rho * d_bar
    r_out = (rho + wc.extra_shell) * d_bar
    for slot in range(2, N):
        pending = np.flatnonzero((n_want >= slot - 1) & (placed == slot - 2))
        for _ in range(wc.max_extra_tries):
            if pending.size == 0:
                break
            p = pending
            r3 = rng.uniform(r_in[p] ** 3, r_out[p] ** 3)
            cand = target[p] + np.cbrt(r3)[:, None] * random_unit_vectors(p.size, rng)
            R_c = random_rotations(p.size, rng)
            Q_c, C_c = shape_matrices(R_c, semi[p, slot])
            ok = np.ones(p.size, dtype=bool)
            if wc.table_z is not None:
                ok &= lowest_point_z(cand, R_c, semi[p, slot]) >= wc.table_z
            for j in range(slot):
                d = np.linalg.norm(cand - centre[p, j], axis=-1)
                ok &= d >= wc.extra_min_rho * d_bar[p] - 1e-12
            for j in range(slot):
                k = np.flatnonzero(ok)
                if k.size == 0:
                    break
                _, C_j = shape_matrices(R[p[k], j], semi[p[k], j])
                ok[k] &= ellipsoid_contact(centre[p[k], j], C_j, cand[k], C_c[k]) >= 1.0 - 1e-9
            k = np.flatnonzero(ok)
            if k.size:
                pk = p[k]
                cen = np.concatenate([centre[pk, :slot], cand[k][:, None]], axis=1)
                Q_old, _ = shape_matrices(R[pk, :slot], semi[pk, :slot])
                QB = np.concatenate([Q_old, Q_c[k][:, None]], axis=1)
                cG, QG = fruit_in_camera(T_G_B[pk], cen, QB)
                vis = visibility(cam_G, cG, QG, n_samples=wc.n_samples_G, z_near=wc.z_near)
                ok[k] = vis.nu[:, TARGET] >= wc.min_target_vis_G
            acc = np.flatnonzero(ok)
            pa = p[acc]
            centre[pa, slot] = cand[acc]
            R[pa, slot] = R_c[acc]
            valid[pa, slot] = True
            placed[pa] += 1
            pending = p[~ok]
    n_want_eff = np.minimum(n_want, N - 2)
    return placed, n_want_eff - placed


def generate_worlds(
    n: int,
    cell: Cell,
    cfg: SimConfig,
    rng: np.random.Generator,
    robot: SO101,
    cam_W: PinholeCamera,
    cam_G: PinholeCamera,
) -> World:
    """Draw ``n`` scenes for one grid cell (README section 9; order and rules in SPEC.md).

    Steps: mean diameter, elongations and target centre; a natural wrist view at the
    target; the approach angle ``theta`` and a G pitch that admits it; G placed at the
    cell's distance ``D`` with its optical axis through the target at angle ``theta`` from
    the wrist viewing direction; the twin at ``rho * d_bar`` (uniform direction, target G
    visibility >= 50 %); the extra fruit; and the G visibility of every fruit.
    """
    wc = cfg.world
    E, N = n, wc.n_slots
    D = cell.g_distance(cfg.errors)
    d_bar = rng.uniform(*wc.d_bar_range, E)
    elong = rng.uniform(*wc.elongation_range, (E, N))
    semi = ellipsoid_semi_axes(d_bar[:, None], elong)
    target = _sample_targets(E, rng, cfg)
    theta = np.deg2rad(rng.uniform(*wc.approach_angle_deg, E))
    target, view_dir, view_dist, view_q, pitch, n_view = _views_and_pitch(
        robot, target, theta, rng, cfg, cam_W
    )
    sign = np.where(rng.random(E) < 0.5, -1.0, 1.0)
    g_axis, daz = g_axis_from_view(view_dir, theta, pitch, sign)
    T_G_B = g_camera_pose(target, g_axis, np.full(E, D))

    twin_dir, R_T, R_W, n_twin = _place_twin(
        target, d_bar, cell.rho, semi, g_axis, T_G_B, rng, cfg, cam_G
    )
    centre = np.full((E, N, 3), np.nan)
    R = np.tile(np.eye(3), (E, N, 1, 1))
    valid = np.zeros((E, N), dtype=bool)
    centre[:, TARGET] = target
    centre[:, TWIN] = target + (cell.rho * d_bar)[:, None] * twin_dir
    R[:, TARGET], R[:, TWIN] = R_T, R_W
    valid[:, :2] = True
    n_want = rng.integers(wc.n_extra[0], wc.n_extra[1] + 1, E)
    n_extra, n_dropped = _place_extras(
        centre, R, semi, valid, d_bar, cell.rho, n_want, T_G_B, rng, cfg, cam_G
    )
    semi = np.where(valid[..., None], semi, np.nan)
    Q_B, _ = shape_matrices(
        np.where(valid[..., None, None], R, np.eye(3)), np.where(valid[..., None], semi, 1.0)
    )
    cG, QG = fruit_in_camera(T_G_B, np.where(valid[..., None], centre, 0.0), Q_B)
    sep_n, sep_b = separating_planes(centre, R, semi, valid)
    occl = occluder_mask(sep_n, sep_b, inv_se3(T_G_B)[:, :3, 3])
    vis_G = visibility(
        cam_G, cG, QG, valid, occluders=occl, n_samples=wc.n_samples_G, z_near=wc.z_near
    )
    return World(
        d_bar=d_bar,
        rho=np.linalg.norm(centre[:, TWIN] - centre[:, TARGET], axis=-1) / d_bar,
        fruit_valid=valid,
        centre_B=centre,
        R_B_F=R,
        semi_axes=semi,
        n_extra=n_extra,
        n_extra_dropped=n_dropped,
        twin_dir_B=twin_dir,
        view_dir_B=view_dir,
        view_distance=view_dist,
        view_q=view_q,
        approach_angle=theta,
        g_pitch=pitch,
        g_azimuth_offset=daz,
        g_distance=np.full(E, D),
        g_axis_B=g_axis,
        T_G_B=T_G_B,
        vis_G=vis_G,
        sep_normal=sep_n,
        sep_offset=sep_b,
        n_view_rounds=n_view,
        n_twin_rounds=n_twin,
    )
