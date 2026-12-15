"""Throughput benchmark of M2 + M5 stage 1 on synthetic tiny frames (README section 9).

The G0 simulator calls stage 1 about 1e7 times on frames with at most about 5 entries and
5 detections. This benchmark times the batched path (DP solver) against the per-frame
reference (``linear_sum_assignment`` on the augmented matrix) and checks that both give
the same assignments.

Pre-registration discipline (README section 9): frames are synthetic, fruit are spaced at
``rho >= 3`` mean diameters (outside the realistic region R), and only runtime and solver
agreement are reported, never wrong-twin rates. The chain uses a random flange pose and a
random 6x5 Jacobian (no robot model): only the arithmetic is timed.

Run with ``python -m dpt.assoc.bench [--frames 20000] [--entries 5]``.
"""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass, replace

import numpy as np

from dpt.assoc.per_frame import (
    DetectionBatch,
    EntryBatch,
    Stage1Config,
    b5_config,
    b5p_config,
    full_s_config,
    stage1,
)
from dpt.assoc.solvers import assign_dp, assign_scipy_batch
from dpt.core.camera import PinholeCamera
from dpt.core.se3 import exp_se3, make_pose, transform_points
from dpt.prior.errors import ErrorModel, prior_error_model
from dpt.prior.projection import Projection, project_entries


@dataclass(frozen=True)
class SyntheticScene:
    """Inputs of :func:`~dpt.prior.projection.project_entries` for ``F`` synthetic frames."""

    mu_G: np.ndarray  # (F, N, 3)
    Sigma_G: np.ndarray  # (F, N, 3, 3)
    T_B_E: np.ndarray  # (F, 4, 4)
    X: np.ndarray  # (4, 4)
    Y: np.ndarray  # (4, 4)
    J_b: np.ndarray  # (F, 6, 5)
    q_dot: np.ndarray  # (F, 5)
    radius: np.ndarray  # (F, N)
    rho_min_realised: float


@dataclass(frozen=True)
class SyntheticBatch:
    """Synthetic frames for timing: M2 projection, stage-1 inputs and true pairings."""

    proj: Projection
    entries: EntryBatch
    detections: DetectionBatch
    true_det_of_entry: np.ndarray


def errors_are_zero(model: ErrorModel, sigma_z_G: float) -> bool:
    """True when every robot and G error is zero (README section 9 smoke-run exception)."""
    blocks = [model.Sigma_XY, model.Sigma_EE, model.Sigma_q, model.Sigma_XY_fk]
    robot = all(b is None or not np.any(b) for b in blocks)
    return robot and model.sigma_delta == 0.0 and model.sigma_s == 0.0 and sigma_z_G == 0.0


def synthetic_scene(
    F: int,
    N: int,
    rng: np.random.Generator,
    *,
    rho_min: float = 3.0,
    d_bar: float = 0.030,
    sigma_z_G: float = 0.025,
    jitter: float = 0.002,
) -> SyntheticScene:
    """``F`` frames of ``N`` fruit on a jittered grid with every pair at ``rho >= rho_min``.

    Grid spacing is ``rho_min d_bar + 4 jitter``, so the centre distance of every pair stays
    at least ``rho_min d_bar`` after the uniform +-``jitter`` in x and y (checked). Depth
    0.18-0.30 m in W (est.); the chain uses a random flange pose and a random 6x5 Jacobian
    (no robot model). G noise: ``sigma_z_G`` along the G ray, 2 px laterally at an assumed
    ``f_G`` of 1400 px (est.).
    """
    spacing = rho_min * d_bar + 4.0 * jitter
    ncol = int(np.ceil(np.sqrt(max(N, 1))))
    nrow = int(np.ceil(N / ncol)) if N else 0
    k = np.arange(N)
    gx = (k % ncol - 0.5 * (ncol - 1)) * spacing
    gy = (k // ncol - 0.5 * (nrow - 1)) * spacing
    depth = rng.uniform(0.18, 0.30, size=(F, 1))
    p_W = np.stack(
        [
            gx + rng.uniform(-jitter, jitter, (F, N)),
            gy + rng.uniform(-jitter, jitter, (F, N)),
            depth + rng.uniform(-0.01, 0.01, (F, N)),
        ],
        axis=-1,
    )
    rho_real = np.inf
    if N > 1:
        iu = np.triu_indices(N, 1)
        dist = np.linalg.norm(p_W[:, iu[0]] - p_W[:, iu[1]], axis=-1)
        rho_real = float(dist.min() / d_bar)
        if rho_real < rho_min:
            raise AssertionError("grid layout broke the rho_min guarantee")
    T_B_E = exp_se3(rng.normal(scale=[0.1, 0.1, 0.1, 0.3, 0.3, 0.3], size=(F, 6)))
    X = make_pose(np.eye(3), [0.0, 0.04, -0.06])
    Y = make_pose(np.eye(3), [0.0, 0.0, 1.0]) @ exp_se3([0.0, 0.0, 0.0, 0.4, -0.3, 0.1])
    mu_G = transform_points((Y @ T_B_E @ X)[:, None], p_W)
    ray = mu_G / np.linalg.norm(mu_G, axis=-1, keepdims=True)
    sig_lat = 2.0 * np.linalg.norm(mu_G, axis=-1) / 1400.0
    if sigma_z_G == 0.0:
        sig_lat = np.zeros_like(sig_lat)
    rr = ray[..., :, None] * ray[..., None, :]
    Sigma_G = (sigma_z_G**2 - sig_lat[..., None, None] ** 2) * rr + sig_lat[
        ..., None, None
    ] ** 2 * np.eye(3)
    return SyntheticScene(
        mu_G=mu_G,
        Sigma_G=Sigma_G,
        T_B_E=T_B_E,
        X=X,
        Y=Y,
        J_b=rng.normal(scale=0.15, size=(F, 6, 5)),
        q_dot=rng.normal(scale=0.3, size=(F, 5)),
        radius=np.full((F, N), 0.5 * d_bar),
        rho_min_realised=rho_real,
    )


def project_scene(
    sc: SyntheticScene, cam: PinholeCamera, model: ErrorModel, with_depth: bool = True
) -> Projection:
    """M2 projection of a :class:`SyntheticScene`."""
    return project_entries(
        sc.mu_G,
        sc.Sigma_G,
        sc.T_B_E,
        sc.X,
        sc.Y,
        cam,
        model,
        J_b=sc.J_b,
        q_dot=sc.q_dot,
        radius=sc.radius,
        with_depth=with_depth,
    )


def synthetic_batch(
    F: int,
    N: int,
    rng: np.random.Generator,
    *,
    model: ErrorModel | None = None,
    cam: PinholeCamera | None = None,
    with_depth: bool = True,
    rho_min: float = 3.0,
    d_bar: float = 0.030,
    sigma_z_G: float = 0.025,
    n_clutter: int = 0,
) -> SyntheticBatch:
    """``F`` frames with ``N`` fruit at ``rho >= rho_min`` (est. geometry), for timing.

    Detections are the predicted centres plus 2 px noise (est.) in a shuffled order, with
    every fruit detected; ``n_clutter`` uniform clutter detections are appended. README
    section 9 allows runtime benchmarks only at ``rho >= 3.0`` or with every robot and G
    error set to zero, so a smaller ``rho_min`` with non-zero errors is refused.
    """
    model = prior_error_model() if model is None else model
    cam = PinholeCamera.from_fov(848, 480, 87.0, 58.0) if cam is None else cam
    if rho_min < 3.0 and not errors_are_zero(model, sigma_z_G):
        raise ValueError(
            "README section 9: benchmarks run only at rho >= 3.0 or with all robot and G "
            "errors set to zero"
        )
    sc = synthetic_scene(F, N, rng, rho_min=rho_min, d_bar=d_bar, sigma_z_G=sigma_z_G)
    proj = project_scene(sc, cam, model, with_depth)
    entries = EntryBatch.from_projection(proj, p_vis=0.9, P_D=0.95)
    perm = np.argsort(rng.random((F, N)), axis=1)
    u = np.take_along_axis(proj.u_hat, perm[..., None], axis=1)
    u = u + rng.normal(scale=2.0, size=u.shape)
    z = np.take_along_axis(proj.z_hat_s, perm, axis=1) + rng.normal(scale=1e-3, size=(F, N))
    if n_clutter:
        uc = rng.uniform([0, 0], [cam.width, cam.height], size=(F, n_clutter, 2))
        zc = rng.uniform(0.07, 0.5, size=(F, n_clutter))
        u = np.concatenate([u, uc], axis=1)
        z = np.concatenate([z, zc], axis=1)
    detections = DetectionBatch(u=u, R=model.R_det, z=z if with_depth else None)
    true_det = np.argsort(perm, axis=1)
    return SyntheticBatch(proj, entries, detections, true_det)


def _rate(fn, n: int, repeat: int = 3) -> float:
    best = np.inf
    for _ in range(repeat):
        t0 = time.perf_counter()
        fn()
        best = min(best, time.perf_counter() - t0)
    return n / best


def run(frames: int = 20000, entries: int = 5, seed: int = 0, n_scipy: int = 2000) -> dict:
    """Time M2 and stage 1 (B5p, full S, B5) on ``frames`` synthetic frames; frames per s."""
    rng = np.random.default_rng(seed)
    batch = synthetic_batch(frames, entries, rng)
    model = prior_error_model()
    cam = PinholeCamera.from_fov(848, 480, 87.0, 58.0)
    scene = synthetic_scene(frames, entries, np.random.default_rng(seed + 1))
    out: dict[str, float] = {}
    out["m2_project_entries"] = _rate(lambda: project_scene(scene, cam, model), frames)
    cfgs: dict[str, Stage1Config] = {
        "b5p_3iter": b5p_config(1e-5),
        "full_s": full_s_config(1e-5),
        "b5": b5_config(1e-5, sigma_iso_px=15.0, sigma_z_iso_m=0.01),
    }
    agree = {}
    for name, cfg in cfgs.items():
        out[f"stage1_{name}_dp"] = _rate(
            lambda c=cfg: stage1(batch.entries, batch.detections, c), frames
        )
        sub_e, sub_d = (
            batch.entries.take(slice(0, n_scipy)),
            batch.detections.take(slice(0, n_scipy)),
        )
        cfg_sp = replace(cfg, solver="scipy")
        out[f"stage1_{name}_scipy"] = _rate(
            lambda c=cfg_sp, e=sub_e, d=sub_d: stage1(e, d, c), n_scipy, repeat=1
        )
        a_dp = stage1(sub_e, sub_d, cfg).assignment
        a_sp = stage1(sub_e, sub_d, cfg_sp).assignment
        agree[name] = float((a_dp == a_sp).all(axis=1).mean())
    res = stage1(batch.entries, batch.detections, cfgs["full_s"])
    out["assign_dp_only"] = _rate(lambda: assign_dp(res.cost), frames)
    out["assign_scipy_only"] = _rate(
        lambda: assign_scipy_batch(res.cost[:n_scipy]), n_scipy, repeat=1
    )
    out.update({f"agree_{k}": v for k, v in agree.items()})
    return out


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--frames", type=int, default=20000)
    ap.add_argument("--entries", type=int, default=5)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)
    res = run(args.frames, args.entries, args.seed)
    for k, v in res.items():
        unit = "" if k.startswith("agree") else " frames/s"
        print(f"{k:28s} {v:14,.3f}{unit}" if k.startswith("agree") else f"{k:28s} {v:14,.0f}{unit}")


if __name__ == "__main__":
    main()
