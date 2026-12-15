"""Synthetic demo of the M0.3 calibration: ``python -m dpt.platform.calib --out calib.json``.

Generates one synthetic session (every number est.; no hardware or recording exists), runs
:func:`dpt.platform.calib.calibrate` and prints the errors against the synthetic truth and the
provisional acceptance report (README section 5). The written ``calib.json`` has
``status: synthetic``.
"""

from __future__ import annotations

import argparse
import sys
import time

import numpy as np

from dpt.core.se3 import inv_se3, log_se3
from dpt.platform.calib.bootstrap import BootstrapOptions
from dpt.platform.calib.closed_form import pose_difference
from dpt.platform.calib.pipeline import CalibrationOptions, calibrate
from dpt.platform.calib.synthetic import SyntheticConfig, generate_synthetic


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", default=None, help="write calib.json here")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--n-boot", type=int, default=200, help="bootstrap replicates (README: 200)")
    ap.add_argument("--sigma-q-deg", type=float, default=0.0, help="per-pose joint noise (est.)")
    ap.add_argument("--outlier-rate", type=float, default=0.0)
    args = ap.parse_args(argv)

    cfg = SyntheticConfig(
        sigma_q_rad=float(np.deg2rad(args.sigma_q_deg)), outlier_rate=args.outlier_rate
    )
    t0 = time.perf_counter()
    data, truth = generate_synthetic(config=cfg, rng=args.seed)
    res = calibrate(
        data, options=CalibrationOptions(bootstrap=BootstrapOptions(args.n_boot, args.seed))
    )
    dt = time.perf_counter() - t0
    print("SYNTHETIC session (est. geometry and noise; not a measurement)")
    print(f"views: {data.counts()}  train/held-out: {res.counts}  time {dt:.1f} s")
    print(
        f"init: X by {res.init_methods[0]}, Y by {res.init_methods[1]}; dq kept: "
        f"{res.delta_q_kept}; sigma used (px): {res.fit.sigma_px}"
    )
    sc = truth.scene
    for name, est, tru, S in (("X", res.X, sc.X, res.Sigma_X), ("Y", res.Y, sc.Y, res.Sigma_Y)):
        dt_, dr_ = pose_difference(tru, est)
        e = log_se3(inv_se3(est) @ tru)
        nees = float(e @ np.linalg.solve(S, e))
        print(
            f"{name}: error {dt_ * 1e3:.3f} mm, {np.rad2deg(dr_):.4f} deg; NEES {nees:.2f} (6 dof)"
        )
    assert res.acceptance is not None
    print(res.acceptance.summary())
    if args.out:
        print(f"wrote {res.to_json(args.out)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
