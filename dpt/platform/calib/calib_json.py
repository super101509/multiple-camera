"""``calib.json``: the hand-eye / robot-world calibration with its covariances (README 5, 7, 12).

README section 5: the joint covariance ``Sigma_XYDelta`` of ``[xi_X; xi_Y; Delta q]``, "X-Y
cross block included, is stored in calib.json (Delta q only when the BA fits it)". README
section 12: "poses as 4x4 row-major float64, no Euler angles in files"; SI units. README
section 7 lists ``calib.json`` in every sidecar with "K, distortion, X, Y, covariances, delta,
sigma_delta, depth_scale_m, URDF sha256"; this module writes the M0.3 part (intrinsics as
used, X, Y, board poses, Delta q, covariances, URDF sha256) and keeps any further fields that
other modules add under ``extra``.

Twists follow README section 4: ``xi = [rho; theta]``, right perturbation ``T = T_hat
Exp(xi)``; ``xi_X`` is expressed in W and ``xi_Y`` in B. ``code_commit`` is a placeholder
(``null``) unless the caller passes the commit of the code that produced the file. Floats are
written with Python's shortest round-trip repr, so reading returns the same float64 values.

Optional ``covariance.bootstrap_samples`` (ADR-070 D12): the ``n x len(labels)`` bootstrap
replicates of ``[xi_X; xi_Y; Delta q]`` in the order of ``covariance.labels``, mapped by the
Gauss-Newton cross-check (``CrossCheck.transform_samples``: centred on their mean and
transformed so that their sample covariance with ``1/(n - 1)`` equals ``Sigma_XYDelta``;
checked to a relative 1e-6 of its largest entry). The pipeline writes them; the glue that
builds the simulator's ``measured_errors.json`` (:mod:`sim.g0.measured`) takes their first 12
columns. Files without the field load as before (``CalibFile.bootstrap_samples`` is None).
Replicates that cannot reproduce ``Sigma_XYDelta`` (:func:`check_bootstrap_samples`; for
example no more replicates than parameters) are left out by the pipeline, which writes the
reason as ``covariance.bootstrap_samples_omitted`` instead.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.platform.so101 import ARM_JOINTS

F64 = NDArray[np.float64]

SCHEMA = "dpt.calib"
SCHEMA_VERSION = 1
XY_LABELS = tuple(
    f"{c}.{a}"
    for c in ("X", "Y")
    for a in ("rho_x", "rho_y", "rho_z", "theta_x", "theta_y", "theta_z")
)

CONVENTIONS = {
    "T_a_b": "4x4 row-major float64; maps points from frame b into frame a (README section 4)",
    "X": "T_E_W: hand-eye, wrist colour optical frame W into end effector E",
    "Y": "T_G_B: robot-world, robot base B into global colour optical frame G",
    "twist": "xi = [rho; theta], translation first; right perturbation T = T_hat @ Exp(xi)",
    "xi_X_frame": "W",
    "xi_Y_frame": "B",
    "delta_q": "added to the recorded joints: fk(q + delta_q); URDF radians",
    "bootstrap_samples": (
        "optional covariance.bootstrap_samples: bootstrap replicates in the label order, "
        "centred and mapped so that their covariance with 1/(n - 1) is Sigma_XYDelta"
    ),
    "units": "m, rad, px",
    "frames": {
        "B": "base_link of hardware/so101/so101_new_calib.urdf",
        "E": "gripper_frame_link (ADR-032)",
        "W": "wrist colour optical frame (OpenCV: x right, y down, z forward)",
        "G": "global colour optical frame (OpenCV)",
    },
}


class CalibFileError(ValueError):
    """``calib.json`` is malformed or inconsistent."""


def _mat(a: ArrayLike) -> list[list[float]]:
    return [[float(x) for x in row] for row in np.asarray(a, dtype=np.float64)]


def _camera_dict(cam: PinholeCamera, dist: ArrayLike | None, source: str) -> dict[str, object]:
    return {
        "width": int(cam.width),
        "height": int(cam.height),
        "K": _mat(cam.K),
        "dist": [] if dist is None else [float(x) for x in np.ravel(dist)],
        "model": "pinhole on undistorted pixels (README section 4)",
        "source": source,
    }


def _check_finite(obj: object, where: str = "") -> None:
    if isinstance(obj, float) and not math.isfinite(obj):
        raise CalibFileError(f"non-finite number at {where or 'top level'}")
    if isinstance(obj, dict):
        for k, v in obj.items():
            _check_finite(v, f"{where}.{k}" if where else str(k))
    elif isinstance(obj, list | tuple):
        for i, v in enumerate(obj):
            _check_finite(v, f"{where}[{i}]")


def _pose_checked(a: ArrayLike, name: str, tol: float = 1e-9) -> F64:
    """A 4 x 4 rigid transform, returned unchanged (no re-orthonormalisation)."""
    T = np.array(a, dtype=np.float64)
    if T.shape != (4, 4) or not np.all(np.isfinite(T)):
        raise CalibFileError(f"{name} must be a finite 4 x 4 matrix")
    R = T[:3, :3]
    if (
        np.abs(T[3] - [0.0, 0.0, 0.0, 1.0]).max() > tol
        or np.abs(R.T @ R - np.eye(3)).max() > tol
        or np.linalg.det(R) <= 0.0
    ):
        raise CalibFileError(f"{name} is not a rigid transform")
    return T


def _validate_cov(S: F64, n: int, name: str, tol: float = 1e-9) -> F64:
    if S.shape != (n, n):
        raise CalibFileError(f"{name} must be {n} x {n}, got {S.shape}")
    if not np.all(np.isfinite(S)):
        raise CalibFileError(f"{name} has non-finite entries (was the bootstrap run?)")
    scale = max(float(np.abs(S).max()), 1e-300)
    if np.abs(S - S.T).max() > tol * scale:
        raise CalibFileError(f"{name} is not symmetric")
    if np.linalg.eigvalsh(0.5 * (S + S.T)).min() < -tol * scale:
        raise CalibFileError(f"{name} is not positive semi-definite")
    return S


#: Relative tolerance (of the largest absolute covariance entry) between the sample
#: covariance of ``bootstrap_samples`` and ``Sigma_XYDelta``; round-off of the cross-check
#: transform is far below it, a mismatched array far above.
SAMPLES_REL_TOL = 1e-6


def _validate_samples(B: F64, S: F64, name: str = "bootstrap_samples") -> F64:
    """Bootstrap samples whose ``1/(n - 1)`` sample covariance is ``S`` (see the module
    docstring); returned unchanged."""
    if B.ndim != 2 or B.shape[1] != S.shape[0] or B.shape[0] < 2:
        raise CalibFileError(f"{name} must be n x {S.shape[0]} with n >= 2, got {B.shape}")
    if not np.all(np.isfinite(B)):
        raise CalibFileError(f"{name} has non-finite entries")
    C = np.cov(B, rowvar=False, ddof=1)
    if np.abs(C - S).max() > SAMPLES_REL_TOL * max(float(np.abs(S).max()), 1e-300):
        raise CalibFileError(f"the sample covariance of {name} is not Sigma_XYDelta")
    return B


def check_bootstrap_samples(samples: ArrayLike, Sigma_XYDelta: ArrayLike) -> F64:
    """The check :func:`calib_dict` and :func:`read_calib_json` apply to
    ``covariance.bootstrap_samples`` (ADR-070 D12): an ``n x d`` finite array whose
    ``1/(n - 1)`` sample covariance equals ``Sigma_XYDelta`` within :data:`SAMPLES_REL_TOL`.
    Returns the samples as float64; raises :class:`CalibFileError`. Replicates that span
    fewer than ``d`` directions (``n <= d``, or a degenerate bootstrap) cannot pass, because
    the final covariance (README section 5, with the Gauss-Newton floor of ADR-071) is full
    rank."""
    return _validate_samples(
        np.asarray(samples, dtype=np.float64), np.asarray(Sigma_XYDelta, dtype=np.float64)
    )


def calib_dict(
    *,
    X: ArrayLike,
    Y: ArrayLike,
    Sigma_XYDelta: ArrayLike,
    labels: tuple[str, ...] = XY_LABELS,
    T_B_anchor: ArrayLike | None = None,
    T_E_flag: ArrayLike | None = None,
    delta_q: ArrayLike | None = None,
    delta_q_fitted: bool = False,
    cameras: dict[str, PinholeCamera] | None = None,
    dist: dict[str, ArrayLike] | None = None,
    intrinsics_source: str = "fixed during the BA",
    urdf_sha256: str | None = None,
    code_commit: str | None = None,
    status: str = "synthetic",
    covariance_meta: dict[str, object] | None = None,
    report: dict[str, object] | None = None,
    extra: dict[str, object] | None = None,
    created_utc: str | None = None,
    bootstrap_samples: ArrayLike | None = None,
) -> dict[str, object]:
    """Assemble the JSON document (see the module docstring); validates shapes first.

    ``bootstrap_samples`` (optional, ADR-070 D12): the transformed bootstrap replicates in
    the order of ``labels`` (``CrossCheck.transform_samples``); their ``1/(n - 1)`` sample
    covariance must equal ``Sigma_XYDelta``. Written as ``covariance.bootstrap_samples``.
    """
    S = _validate_cov(np.asarray(Sigma_XYDelta, dtype=np.float64), len(labels), "Sigma_XYDelta")
    if tuple(labels[:12]) != XY_LABELS:
        raise CalibFileError("the first 12 labels must be X then Y twists")
    samples = (
        None
        if bootstrap_samples is None
        else _validate_samples(np.asarray(bootstrap_samples, dtype=np.float64), S)
    )
    dq = np.zeros(5) if delta_q is None else np.asarray(delta_q, dtype=np.float64)
    if dq.shape != (5,):
        raise CalibFileError("delta_q must have 5 entries")
    if status not in ("synthetic", "measured", "nominal"):
        raise CalibFileError(f"unknown status {status!r}")
    doc: dict[str, object] = {
        "schema": SCHEMA,
        "schema_version": SCHEMA_VERSION,
        "status": status,
        "created_utc": created_utc or datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "code_commit": code_commit,
        "urdf_sha256": urdf_sha256,
        "conventions": CONVENTIONS,
        "T_E_W": _mat(_pose_checked(X, "X")),
        "T_G_B": _mat(_pose_checked(Y, "Y")),
        "T_B_anchor": None if T_B_anchor is None else _mat(_pose_checked(T_B_anchor, "T_B_anchor")),
        "T_E_flag": None if T_E_flag is None else _mat(_pose_checked(T_E_flag, "T_E_flag")),
        "delta_q": {
            "fitted": bool(delta_q_fitted),
            "joints": list(ARM_JOINTS),
            "values_rad": [float(x) for x in dq],
        },
        "covariance": {
            "labels": list(labels),
            "Sigma_XYDelta": _mat(S),
            "Sigma_X": _mat(S[:6, :6]),
            "Sigma_Y": _mat(S[6:12, 6:12]),
            **(covariance_meta or {}),
            **({} if samples is None else {"bootstrap_samples": _mat(samples)}),
        },
        "intrinsics": {
            name: _camera_dict(cam, (dist or {}).get(name), intrinsics_source)
            for name, cam in (cameras or {}).items()
        },
        "report": report or {},
        "extra": extra or {},
    }
    _check_finite({k: v for k, v in doc.items() if k not in ("report", "extra")}, "calib.json")
    return doc


def write_calib_json(path: str | Path, doc: dict[str, object]) -> Path:
    """Write a document from :func:`calib_dict` (``allow_nan=False``; NaN in reports is
    written as null)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(format_json(_nan_to_none(doc)) + "\n", "utf-8")
    return path


def format_json(obj: object, indent: int = 2, _level: int = 0) -> str:
    """JSON text with nested containers indented and lists of scalars (matrix rows) on one
    line; equivalent to ``json.dumps`` for parsing (``allow_nan=False``)."""
    pad, inner = " " * (indent * _level), " " * (indent * (_level + 1))
    if isinstance(obj, dict):
        if not obj:
            return "{}"
        items = [
            f"{inner}{json.dumps(str(k))}: {format_json(v, indent, _level + 1)}"
            for k, v in obj.items()
        ]
        return "{\n" + ",\n".join(items) + "\n" + pad + "}"
    if isinstance(obj, list | tuple):
        if all(not isinstance(v, dict | list | tuple) for v in obj):
            return json.dumps(list(obj), allow_nan=False)
        items = [inner + format_json(v, indent, _level + 1) for v in obj]
        return "[\n" + ",\n".join(items) + "\n" + pad + "]"
    return json.dumps(obj, allow_nan=False)


def _nan_to_none(obj: object) -> object:
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    if isinstance(obj, np.floating | np.integer | np.bool_):
        return _nan_to_none(obj.item())
    if isinstance(obj, np.ndarray):
        return _nan_to_none(obj.tolist())
    if isinstance(obj, dict):
        return {str(k): _nan_to_none(v) for k, v in obj.items()}
    if isinstance(obj, list | tuple):
        return [_nan_to_none(v) for v in obj]
    return obj


@dataclass(frozen=True)
class CalibFile:
    """A validated ``calib.json``."""

    X: F64
    Y: F64
    Sigma_XYDelta: F64
    labels: tuple[str, ...]
    delta_q: F64
    delta_q_fitted: bool
    T_B_anchor: F64 | None = None
    T_E_flag: F64 | None = None
    cameras: dict[str, PinholeCamera] = field(default_factory=dict)
    dist: dict[str, F64] = field(default_factory=dict)
    doc: dict[str, object] = field(default_factory=dict, repr=False)
    #: ``covariance.bootstrap_samples`` (n x len(labels)) if the file has them, else None.
    bootstrap_samples: F64 | None = field(default=None, repr=False)

    @property
    def Sigma_X(self) -> F64:
        return self.Sigma_XYDelta[:6, :6]

    @property
    def Sigma_Y(self) -> F64:
        return self.Sigma_XYDelta[6:12, 6:12]

    @property
    def Sigma_XY(self) -> F64:
        """The joint 12 x 12 covariance of ``[xi_X; xi_Y]`` (cross block included)."""
        return self.Sigma_XYDelta[:12, :12]


def read_calib_json(path: str | Path) -> CalibFile:
    """Read and validate a ``calib.json`` (schema, rigid poses, symmetric PSD covariances)."""
    doc = json.loads(Path(path).read_text(encoding="utf-8"))
    if doc.get("schema") != SCHEMA:
        raise CalibFileError(f"not a {SCHEMA} file")
    if doc.get("schema_version") != SCHEMA_VERSION:
        raise CalibFileError(f"unsupported schema_version {doc.get('schema_version')}")
    try:
        X = _pose_checked(doc["T_E_W"], "T_E_W")
        Y = _pose_checked(doc["T_G_B"], "T_G_B")
        T_a = None if doc.get("T_B_anchor") is None else _pose_checked(doc["T_B_anchor"], "anchor")
        T_f = None if doc.get("T_E_flag") is None else _pose_checked(doc["T_E_flag"], "flag")
    except KeyError as e:
        raise CalibFileError(f"missing pose {e}") from e
    cov = doc.get("covariance", {})
    labels = tuple(cov.get("labels", ()))
    if labels[:12] != XY_LABELS:
        raise CalibFileError("covariance labels must start with the X and Y twists")
    S = _validate_cov(np.asarray(cov["Sigma_XYDelta"], dtype=np.float64), len(labels), "Sigma")
    samples = None
    if cov.get("bootstrap_samples") is not None:
        try:
            B = np.asarray(cov["bootstrap_samples"], dtype=np.float64)
        except (TypeError, ValueError) as e:
            raise CalibFileError(f"bootstrap_samples is not a numeric array ({e})") from e
        samples = _validate_samples(B, S)
    dqd = doc.get("delta_q", {})
    dq = np.asarray(dqd.get("values_rad", [0.0] * 5), dtype=np.float64)
    if dq.shape != (5,) or tuple(dqd.get("joints", ARM_JOINTS)) != ARM_JOINTS:
        raise CalibFileError("delta_q must list the five arm joints")
    fitted = bool(dqd.get("fitted", False))
    if fitted != any(lab.startswith("dq.") for lab in labels):
        raise CalibFileError("delta_q.fitted disagrees with the covariance labels")
    cams, dists = {}, {}
    for name, c in doc.get("intrinsics", {}).items():
        K = np.asarray(c["K"], dtype=np.float64)
        cams[name] = PinholeCamera(
            float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]), c["width"], c["height"]
        )
        dists[name] = np.asarray(c.get("dist", []), dtype=np.float64)
    return CalibFile(X, Y, S, labels, dq, fitted, T_a, T_f, cams, dists, doc, samples)
