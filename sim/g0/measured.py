"""Measured-error input of the G0 simulator: ``measured_errors.json`` (README section 9).

README section 9, "Simulator specification": "Robot errors are drawn per episode for X and Y
jointly from the measured bootstrap and for the FK residual net of X, Y and measurement noise
(M0.5); the latency offset is drawn per episode ... and jitter per frame"; its realistic-region
table: "FK, hand-eye and latency errors: measured on the SO-101 (days 5-8),
bootstrap-resampled"; days 13-14: "final maps under measured errors". ADR-070 D12 (proposed,
accepted with the pre-registration) fixes how, before the ``prereg/g0`` tag, so this module is
inside the analysis-code hash (D11). Status: implemented and tested on synthetic files only;
nothing has been measured on the robot yet.

**File format** (schema ``dpt.g0.measured``, ``schema_version`` 1; JSON with SI units; twists
``[rho; theta]``, translation first, right perturbations ``T = T_hat Exp(xi)``, README
section 4):

* ``status``: ``"measured"`` (rig data) or ``"synthetic"`` (examples and tests).
* ``xy``: exactly one of ``bootstrap``, an ``n x 12`` array of replicates of
  ``[xi_X; xi_Y]`` (``n >= 50``; ``xi_X`` in W, ``xi_Y`` in B) already mapped so that their
  covariance is the calibration's final covariance (the first 12 columns of ``calib.json``'s
  ``covariance.bootstrap_samples``, i.e. ``CrossCheck.transform_samples`` of the bootstrap
  replicates, :mod:`dpt.platform.calib.pipeline`), or ``covariance``, the ``12 x 12``
  covariance of ``[xi_X; xi_Y]`` with its X-Y cross block. Optional ``labels``: the twelve
  ``calib.json`` labels ``X.rho_x .. Y.theta_z`` (checked if present).
* ``fk``: ``covariance``, the tier-0 ``6 x 6`` FK covariance (README section 5 "FK chain
  error", with the centred Y term of ADR-071 E4), and ``frame``: ``"E"`` for a flange twist
  (right perturbation of ``T_B_E = fk(q)``, the simulator's ``xi_E``) or ``"W"`` for the
  wrist-frame residual twist of :mod:`dpt.platform.calib.fk_error` (right perturbation of
  ``T_G_W``), which then needs ``T_E_W``, the 4 x 4 hand-eye X the residuals were computed
  with, and is mapped into E as ``Sigma_EE = Ad(X) Sigma_W Ad(X)^T``
  (``fk X Exp(eps_W) = fk Exp(Ad(X) eps_W) X``).
* ``latency``: ``offset_sigma_s`` (the standard error of the delta_W estimate) and
  ``jitter_sigma_s`` (sigma_delta), both positive.
* ``g_depth``: either ``a_m`` and ``b_per_m`` of ``sigma_z(D) = a + b D^2`` (a in m, b in 1/m,
  README section 9), or ``points``, two or more measured ``[D_m, sigma_m]`` with at least two
  distinct D, to which ``a + b D^2`` is fitted by least squares (:func:`fit_g_depth`);
  ``a >= 0`` and ``b > 0`` are required (``b = 0`` cannot place G at a cell's sigma).
* optional ``source`` (an object of free-text ids and sha256 of the inputs; no names),
  ``created_utc`` and ``conventions`` (informative).

Unknown or duplicate keys, NaN or Infinity, wrong shapes, too few replicates, non-positive
stds and covariances that are not symmetric positive semi-definite (relative tolerance
``dpt.prior.errors.COV_REL_TOL`` = 1e-9, round-off only) raise :class:`MeasuredFileError`.

**Sampling** (ADR-070 D12; :func:`sim.g0.episode.draw_robot_errors`): per episode one
``[xi_X; xi_Y]`` row resampled with replacement from the centred replicates (or Gaussian from
the covariance), the flange twist Gaussian from ``Sigma_EE``, the latency offset Gaussian per
episode and the jitter Gaussian per frame; the G depth noise from the refitted
``sigma_z(D)``, so each cell's ``sigma_z^G`` level picks its own distance
``D = sqrt((sigma - a) / b)`` as before. The centred replicates are multiplied by
``sqrt(n / (n - 1))`` (:attr:`MeasuredErrors.xy_rows`), so that the covariance of the
resampled rows equals the bootstrap covariance ``1/(n - 1) sum (xi - xi_bar)(xi - xi_bar)^T``
of README section 5, which is also the methods' ``Sigma_XY``. The robustness variants act on
these draws through :class:`sim.g0.config.ErrorConfig`: ``scale`` multiplies every
robot-side draw (covariances by its square); the Student-t variant multiplies each centred
draw by ``sqrt((nu - 2) / g)``, ``g ~ chi2_nu``, so the covariances are unchanged. The methods
(B5p's ``Sigma_c``, ``R``, depth row) use the same measured covariances
(:meth:`sim.g0.config.ErrorConfig.error_model`). Terms the file does not hold keep the prior
model of ADR-070 D8 (est.): G depth scale ``s_G = 0``, G lateral 2 px, ledger radius 1.5 mm,
wrist detection and depth noise.

**Identity and guard.** :attr:`MeasuredErrors.sha256` is the sha256 of the file's bytes (of
the canonical JSON of the content when built from a dict); it enters
:meth:`sim.g0.config.SimConfig.generation_hash` together with the content sha256, so every
random stream changes with the file (re-formatting the file changes the streams too). A
measured configuration is never "robot errors zero" unless all its covariances are zero, so
:func:`sim.g0.config.check_prereg` keeps refusing R before the tag.

Producing the file from ``calib.json``, the FK tier-0 result, the latency estimator and the G
depth measurements is glue written during G0 (outside the code hash); :func:`measured_dict`
and :func:`write_measured` give it the format.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field, replace
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.se3 import adjoint_se3
from dpt.prior.errors import QuadraticDepthNoise, check_covariance
from sim.g0.config import REPO_ROOT, ErrorConfig, SimConfig

F64 = NDArray[np.float64]

#: Schema name and version of ``measured_errors.json`` (ADR-070 D12).
SCHEMA = "dpt.g0.measured"
SCHEMA_VERSION = 1
#: Allowed ``status`` values: rig measurements, or synthetic examples and tests.
STATUSES: tuple[str, ...] = ("measured", "synthetic")
#: Fewest bootstrap replicates accepted (ADR-070 D12; README section 5: n_boot = 200 at G0).
MIN_REPLICATES = 50
#: Frames of the FK covariance in the file: flange E, or wrist W (mapped into E with T_E_W).
FK_FRAMES: tuple[str, ...] = ("E", "W")
#: Column labels of the ``xy`` block (the first twelve ``calib.json`` covariance labels).
XY_LABELS: tuple[str, ...] = tuple(
    f"{c}.{a}"
    for c in ("X", "Y")
    for a in ("rho_x", "rho_y", "rho_z", "theta_x", "theta_y", "theta_z")
)
#: Conventions block written by :func:`measured_dict` (informative; README section 4).
CONVENTIONS: dict[str, str] = {
    "units": "m, rad, s",
    "twist": "xi = [rho; theta], translation first; right perturbation T = T_hat @ Exp(xi)",
    "xy": "[xi_X; xi_Y]: xi_X perturbs X = T_E_W (twist in W), xi_Y perturbs Y = T_G_B (in B)",
    "xy.bootstrap": "replicates mapped to the final calibration covariance; resampled centred",
    "fk": "tier-0 covariance; frame E: twist of T_B_E = fk(q); frame W: twist of T_G_W",
    "latency": "offset_sigma_s per episode, jitter_sigma_s per frame",
    "g_depth": "sigma_z(D) = a + b D^2 (a in m, b in 1/m, D in m)",
}

_TOP_REQUIRED = ("schema", "schema_version", "status", "xy", "fk", "latency", "g_depth")
_TOP_OPTIONAL = ("source", "created_utc", "conventions")
_SHA256 = re.compile(r"[0-9a-f]{64}")


class MeasuredFileError(ValueError):
    """A ``measured_errors.json`` (or its in-memory content) is malformed or inconsistent."""


# ------------------------------------------------------------------------------- helpers


def _number(x: object, where: str) -> float:
    if isinstance(x, bool) or not isinstance(x, int | float | np.integer | np.floating):
        raise MeasuredFileError(f"{where} must be a number, got {type(x).__name__}")
    v = float(x)
    if not math.isfinite(v):
        raise MeasuredFileError(f"{where} must be finite")
    return v


def _array(x: object, where: str) -> F64:
    try:
        a = np.array(x, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise MeasuredFileError(f"{where} must be a numeric array ({exc})") from exc
    if not np.all(np.isfinite(a)):
        raise MeasuredFileError(f"{where} must be finite")
    return a


def _covariance(x: object, shape: tuple[int, int], where: str) -> F64:
    try:
        return check_covariance(_array(x, where), shape, where)
    except MeasuredFileError:
        raise
    except ValueError as exc:
        raise MeasuredFileError(str(exc)) from exc


def _frozen(a: F64) -> F64:
    out = np.array(a, dtype=np.float64, copy=True)
    out.setflags(write=False)
    return out


def _rigid(T: object, where: str, tol: float = 1e-9) -> F64:
    m = _array(T, where)
    if m.shape != (4, 4):
        raise MeasuredFileError(f"{where} must be a 4 x 4 matrix, got {m.shape}")
    R = m[:3, :3]
    if (
        np.abs(m[3] - [0.0, 0.0, 0.0, 1.0]).max() > tol
        or np.abs(R.T @ R - np.eye(3)).max() > tol
        or np.linalg.det(R) <= 0.0
    ):
        raise MeasuredFileError(f"{where} is not a rigid transform")
    return m


def _doc_sha256(doc: Mapping[str, Any]) -> str:
    text = json.dumps(_plain(doc), sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _plain(obj: object) -> object:
    """JSON-able copy: numpy arrays and scalars to lists and Python numbers."""
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.generic):
        return obj.item()
    if isinstance(obj, Mapping):
        return {str(k): _plain(v) for k, v in obj.items()}
    if isinstance(obj, list | tuple):
        return [_plain(v) for v in obj]
    return obj


def flange_covariance(Sigma_W: ArrayLike, T_E_W: ArrayLike) -> F64:
    """Map a wrist-frame FK residual covariance into the flange frame E (README section 4).

    ``T_G_W = Y fk(q) X Exp(eps_W)`` equals ``Y fk(q) Exp(Ad(X) eps_W) X`` (``X = T_E_W``,
    :func:`dpt.core.se3.adjoint_se3`), so the simulator's flange twist ``xi_E = Ad(X) eps_W``
    has covariance ``Ad(X) Sigma_W Ad(X)^T`` (returned symmetrised).
    """
    S = _covariance(Sigma_W, (6, 6), "fk.covariance")
    Ad = adjoint_se3(_rigid(T_E_W, "fk.T_E_W"))
    out = Ad @ S @ Ad.T
    return 0.5 * (out + out.T)


def fit_g_depth(points: ArrayLike) -> tuple[float, float]:
    """Least-squares fit of ``sigma_z(D) = a + b D^2`` to measured ``[D_m, sigma_m]`` rows.

    README section 9 fits this form for the G fruit-centre depth (``2.2 + 10.0 D^2`` mm in the
    prior); G0 days 5-7 measure it at about 0.6 and 1.5 m. Needs at least two distinct
    positive distances and positive sigmas; returns ``(a, b)`` in m and 1/m without checking
    their signs (:class:`MeasuredErrors` requires ``a >= 0`` and ``b > 0``).
    """
    p = _array(points, "g_depth.points")
    if p.ndim != 2 or p.shape[1] != 2 or p.shape[0] < 2:
        raise MeasuredFileError(f"g_depth.points must be k x 2 with k >= 2, got {p.shape}")
    D, s = p[:, 0], p[:, 1]
    if (D <= 0.0).any() or (s <= 0.0).any():
        raise MeasuredFileError("g_depth.points need positive distances and sigmas")
    if np.unique(D).size < 2:
        raise MeasuredFileError("g_depth.points need at least two distinct distances D")
    A = np.stack([np.ones_like(D), D**2], axis=1)
    (a, b), *_ = np.linalg.lstsq(A, s, rcond=None)
    return float(a), float(b)


# -------------------------------------------------------------------------- the content


@dataclass(frozen=True, eq=False)
class MeasuredErrors:
    """Validated content of a ``measured_errors.json`` (see the module docstring).

    Construct it with :func:`load_measured` (from a file) or :func:`parse_measured` (from a
    dict); direct construction validates the same way. Arrays are stored read-only.
    Equality and ``hash()`` follow the identity at the end of this docstring.

    Attributes:
        status: ``"measured"`` or ``"synthetic"``.
        Sigma_EE: tier-0 flange-twist covariance in E, ``(6, 6)`` (mapped from W if the
            file gave frame ``"W"``).
        offset_sigma_s: latency offset std per episode, s (> 0).
        jitter_sigma_s: latency jitter std per frame, s (> 0).
        g_depth_a, g_depth_b: ``sigma_z(D) = a + b D^2`` (m, 1/m); fitted if the file gave
            points.
        xy_bootstrap: the ``n x 12`` replicates as given (None for the covariance form).
        xy_covariance: the ``12 x 12`` covariance as given (None for the bootstrap form).
        g_depth_points: the measured ``[D, sigma]`` rows (m) of the fit form, else None.
        fk_frame: frame of the FK covariance in the file (``"E"`` or ``"W"``).
        source: the file's free-text ``source`` block.
        sha256: sha256 of the file bytes (:func:`load_measured`); when empty (built in
            memory) it is set to :attr:`content_sha256`.
        path: the file read (informative; not part of the identity).
        Sigma_XY: derived ``12 x 12`` covariance of ``[xi_X; xi_Y]``: for replicates
            ``1/(n - 1) sum c c^T`` of the centred rows ``c``, else the given covariance.
        xy_rows: derived rows that are resampled, ``c sqrt(n / (n - 1))`` (None for the
            covariance form); their resampling covariance equals :attr:`Sigma_XY`.
        content_sha256: derived sha256 of the canonical JSON of :meth:`to_document`, so
            content changed in memory (``dataclasses.replace``) never keeps an identity.

    Identity (equality, ``hash()``, :meth:`hash_record`): ``(sha256, content_sha256)``.
    """

    status: str
    Sigma_EE: F64
    offset_sigma_s: float
    jitter_sigma_s: float
    g_depth_a: float
    g_depth_b: float
    xy_bootstrap: F64 | None = None
    xy_covariance: F64 | None = None
    g_depth_points: F64 | None = None
    fk_frame: str = "E"
    source: Mapping[str, Any] = field(default_factory=dict)
    sha256: str = ""
    path: str | None = None
    Sigma_XY: F64 = field(init=False, repr=False)
    xy_rows: F64 | None = field(init=False, repr=False)
    content_sha256: str = field(init=False, repr=False)

    def __post_init__(self) -> None:
        put = object.__setattr__
        if self.status not in STATUSES:
            raise MeasuredFileError(f"status must be one of {STATUSES}, got {self.status!r}")
        if (self.xy_bootstrap is None) == (self.xy_covariance is None):
            raise MeasuredFileError("xy needs exactly one of 'bootstrap' and 'covariance'")
        if self.xy_bootstrap is not None:
            B = _array(self.xy_bootstrap, "xy.bootstrap")
            if B.ndim != 2 or B.shape[1] != 12:
                raise MeasuredFileError(f"xy.bootstrap must be n x 12, got {B.shape}")
            n = B.shape[0]
            if n < MIN_REPLICATES:
                raise MeasuredFileError(
                    f"xy.bootstrap needs at least {MIN_REPLICATES} replicates, got {n}"
                )
            c = B - B.mean(axis=0)
            S = c.T @ c / (n - 1)
            put(self, "xy_bootstrap", _frozen(B))
            put(self, "Sigma_XY", _frozen(0.5 * (S + S.T)))
            put(self, "xy_rows", _frozen(c * math.sqrt(n / (n - 1))))
        else:
            C = _covariance(self.xy_covariance, (12, 12), "xy.covariance")
            put(self, "xy_covariance", _frozen(np.asarray(self.xy_covariance, dtype=np.float64)))
            put(self, "Sigma_XY", _frozen(C))
            put(self, "xy_rows", None)
        put(self, "Sigma_EE", _frozen(_covariance(self.Sigma_EE, (6, 6), "fk.covariance")))
        for name in ("offset_sigma_s", "jitter_sigma_s"):
            v = _number(getattr(self, name), f"latency.{name}")
            if v <= 0.0:
                raise MeasuredFileError(f"latency.{name} must be positive, got {v}")
            put(self, name, v)
        a = _number(self.g_depth_a, "g_depth a")
        b = _number(self.g_depth_b, "g_depth b")
        how = "fitted from the points" if self.g_depth_points is not None else "given"
        if a < 0.0 or b <= 0.0:
            raise MeasuredFileError(
                f"g_depth needs a >= 0 and b > 0 in sigma_z(D) = a + b D^2; {how}: "
                f"a = {a:.6g} m, b = {b:.6g} 1/m"
            )
        put(self, "g_depth_a", a)
        put(self, "g_depth_b", b)
        if self.g_depth_points is not None:
            a_fit, b_fit = fit_g_depth(self.g_depth_points)
            if not (
                math.isclose(a, a_fit, rel_tol=1e-9, abs_tol=1e-15)
                and math.isclose(b, b_fit, rel_tol=1e-9, abs_tol=1e-15)
            ):
                raise MeasuredFileError("g_depth a, b disagree with the fit of g_depth.points")
            put(self, "g_depth_points", _frozen(_array(self.g_depth_points, "g_depth.points")))
        if self.fk_frame not in FK_FRAMES:
            raise MeasuredFileError(f"fk.frame must be one of {FK_FRAMES}, got {self.fk_frame!r}")
        if not isinstance(self.source, Mapping):
            raise MeasuredFileError("source must be an object")
        try:
            put(self, "source", json.loads(json.dumps(_plain(self.source), allow_nan=False)))
        except (TypeError, ValueError) as exc:
            raise MeasuredFileError(f"source must be plain JSON ({exc})") from exc
        put(self, "content_sha256", _doc_sha256(self.to_document()))
        if not self.sha256:
            put(self, "sha256", self.content_sha256)
        elif not (isinstance(self.sha256, str) and _SHA256.fullmatch(self.sha256)):
            raise MeasuredFileError("sha256 must be 64 lowercase hex digits")

    # -- identity ------------------------------------------------------------------------

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, MeasuredErrors):
            return NotImplemented
        return (self.sha256, self.content_sha256) == (other.sha256, other.content_sha256)

    def __hash__(self) -> int:
        return hash((SCHEMA, self.sha256, self.content_sha256))

    def hash_record(self) -> dict[str, object]:
        """What represents these errors in :meth:`sim.g0.config.SimConfig.generation_hash`:
        the schema, the file's sha256 and the content sha256 (ADR-070 D12)."""
        return {
            "__class__": type(self).__name__,
            "schema": SCHEMA,
            "schema_version": SCHEMA_VERSION,
            "sha256": self.sha256,
            "content_sha256": self.content_sha256,
        }

    # -- derived quantities --------------------------------------------------------------

    @property
    def xy_kind(self) -> str:
        """``"bootstrap"`` (rows resampled) or ``"covariance"`` (Gaussian draws)."""
        return "bootstrap" if self.xy_rows is not None else "covariance"

    @property
    def n_replicates(self) -> int | None:
        """Number of bootstrap replicates (None for the covariance form)."""
        return None if self.xy_rows is None else int(self.xy_rows.shape[0])

    def g_depth_noise(self) -> QuadraticDepthNoise:
        """The measured G depth model ``sigma_z(D) = a + b D^2`` (README section 9)."""
        return QuadraticDepthNoise(self.g_depth_a, self.g_depth_b)

    @property
    def robot_errors_zero(self) -> bool:
        """True only if every robot-side covariance and std in the file is zero."""
        return (
            not np.any(self.Sigma_XY)
            and (self.xy_rows is None or not np.any(self.xy_rows))
            and not np.any(self.Sigma_EE)
            and self.offset_sigma_s == 0.0
            and self.jitter_sigma_s == 0.0
        )

    def resample_xy(self, n: int, rng: np.random.Generator) -> F64:
        """``n`` rows of :attr:`xy_rows` drawn uniformly with replacement, ``(n, 12)``.

        One ``rng.integers`` call; unscaled (``ErrorConfig.scale`` and the Student-t factor
        are applied by :func:`sim.g0.episode.draw_robot_errors`).
        """
        if self.xy_rows is None:
            raise ValueError("these measured errors hold a covariance, not replicates")
        return self.xy_rows[rng.integers(0, self.xy_rows.shape[0], size=int(n))]

    # -- configurations ------------------------------------------------------------------

    def error_config(self, base: ErrorConfig | None = None) -> ErrorConfig:
        """``base`` (default: the prior :class:`~sim.g0.config.ErrorConfig`) with these
        measured errors; ``scale``, ``g_scale``, ``distribution`` and the terms the file does
        not hold are kept. A sanity base (``scale`` or ``g_scale`` 0, or a fixed axial G std)
        is refused: it would hide or override the measured errors."""
        base = ErrorConfig() if base is None else base
        if base.scale == 0.0 or base.g_scale == 0.0 or base.g_axial_sigma is not None:
            raise ValueError(
                "measured errors go on the prior error configuration, not on a sanity "
                "configuration (zero noise or huge axial)"
            )
        return replace(base, measured=self)

    def sim_config(self, base: SimConfig | None = None) -> SimConfig:
        """``base`` (default :class:`~sim.g0.config.SimConfig`) with :meth:`error_config`;
        robustness variants are applied on top as usual (``Variant.apply``)."""
        base = SimConfig() if base is None else base
        return replace(base, errors=self.error_config(base.errors))

    def to_document(self) -> dict[str, Any]:
        """The content as a ``measured_errors.json`` document (FK in frame E; no
        ``created_utc``); :func:`parse_measured` of it gives equal arrays."""
        xy: dict[str, Any] = {"labels": list(XY_LABELS)}
        if self.xy_bootstrap is not None:
            xy["bootstrap"] = self.xy_bootstrap.tolist()
        else:
            assert self.xy_covariance is not None
            xy["covariance"] = self.xy_covariance.tolist()
        g: dict[str, Any] = (
            {"points": self.g_depth_points.tolist()}
            if self.g_depth_points is not None
            else {"a_m": self.g_depth_a, "b_per_m": self.g_depth_b}
        )
        return {
            "schema": SCHEMA,
            "schema_version": SCHEMA_VERSION,
            "status": self.status,
            "xy": xy,
            "fk": {"frame": "E", "covariance": self.Sigma_EE.tolist()},
            "latency": {
                "offset_sigma_s": self.offset_sigma_s,
                "jitter_sigma_s": self.jitter_sigma_s,
            },
            "g_depth": g,
            "source": dict(self.source),
        }

    def summary(self) -> dict[str, Any]:
        """Key numbers for run metadata (``summary.json``): per-axis stds (mm, deg), the
        largest absolute X-Y correlation, latency (ms) and the G depth model (mm). ``path``
        is repository-relative, or the bare file name for a file outside the repository (no
        local directory names in results)."""
        sd = np.sqrt(np.diag(self.Sigma_XY))
        sd_e = np.sqrt(np.diag(self.Sigma_EE))
        with np.errstate(invalid="ignore", divide="ignore"):
            corr = self.Sigma_XY / np.outer(sd, sd)
        cross = np.abs(np.nan_to_num(corr[:6, 6:]))
        mean = None if self.xy_bootstrap is None else self.xy_bootstrap.mean(axis=0)
        return {
            "schema": SCHEMA,
            "schema_version": SCHEMA_VERSION,
            "status": self.status,
            "sha256": self.sha256,
            "path": _display_path(self.path),
            "xy": self.xy_kind,
            "n_replicates": self.n_replicates,
            "xy_mean_removed": None if mean is None else mean.tolist(),
            "X_std_mm": (1e3 * sd[:3]).tolist(),
            "X_std_deg": np.rad2deg(sd[3:6]).tolist(),
            "Y_std_mm": (1e3 * sd[6:9]).tolist(),
            "Y_std_deg": np.rad2deg(sd[9:12]).tolist(),
            "XY_max_abs_correlation": float(cross.max()),
            "fk_frame_in_file": self.fk_frame,
            "fk_E_std_mm": (1e3 * sd_e[:3]).tolist(),
            "fk_E_std_deg": np.rad2deg(sd_e[3:]).tolist(),
            "latency_offset_ms": 1e3 * self.offset_sigma_s,
            "latency_jitter_ms": 1e3 * self.jitter_sigma_s,
            "g_depth_a_mm": 1e3 * self.g_depth_a,
            "g_depth_b_mm_per_m2": 1e3 * self.g_depth_b,
            "g_depth_points": None if self.g_depth_points is None else self.g_depth_points.tolist(),
            "source": dict(self.source),
        }


# ------------------------------------------------------------------------------ reading


def _display_path(path: str | None) -> str | None:
    """``path`` relative to the repository root, else its file name (see ``summary``)."""
    if path is None:
        return None
    p = Path(path).resolve()
    try:
        return p.relative_to(REPO_ROOT).as_posix()
    except ValueError:
        return p.name


def _block(doc: Mapping[str, Any], key: str, allowed: Sequence[str]) -> Mapping[str, Any]:
    blk = doc[key]
    if not isinstance(blk, Mapping):
        raise MeasuredFileError(f"'{key}' must be an object")
    unknown = sorted(set(blk) - set(allowed))
    if unknown:
        raise MeasuredFileError(f"'{key}' has unknown keys {unknown}; allowed {list(allowed)}")
    return blk


def parse_measured(
    doc: Mapping[str, Any], *, sha256: str | None = None, path: str | None = None
) -> MeasuredErrors:
    """Validate a ``measured_errors.json`` document (see the module docstring).

    ``sha256`` is the file sha256 to record (:func:`load_measured` passes it); without it
    :attr:`MeasuredErrors.content_sha256` is used.
    """
    if not isinstance(doc, Mapping):
        raise MeasuredFileError("the document must be a JSON object")
    unknown = sorted(set(doc) - set(_TOP_REQUIRED) - set(_TOP_OPTIONAL))
    if unknown:
        raise MeasuredFileError(f"unknown top-level keys {unknown}")
    missing = [k for k in _TOP_REQUIRED if k not in doc]
    if missing:
        raise MeasuredFileError(f"missing keys {missing}")
    if doc["schema"] != SCHEMA:
        raise MeasuredFileError(f"not a {SCHEMA} file (schema {doc['schema']!r})")
    if isinstance(doc["schema_version"], bool) or doc["schema_version"] != SCHEMA_VERSION:
        raise MeasuredFileError(f"unsupported schema_version {doc['schema_version']!r}")

    xy = _block(doc, "xy", ("labels", "bootstrap", "covariance"))
    if "labels" in xy and (
        not isinstance(xy["labels"], list | tuple) or tuple(xy["labels"]) != XY_LABELS
    ):
        raise MeasuredFileError(f"xy.labels must be {list(XY_LABELS)}")
    if ("bootstrap" in xy) == ("covariance" in xy):
        raise MeasuredFileError("xy needs exactly one of 'bootstrap' and 'covariance'")

    fk = _block(doc, "fk", ("frame", "covariance", "T_E_W"))
    if "frame" not in fk or "covariance" not in fk:
        raise MeasuredFileError("fk needs 'frame' and 'covariance'")
    frame = fk["frame"]
    if frame not in FK_FRAMES:
        raise MeasuredFileError(f"fk.frame must be one of {FK_FRAMES}, got {frame!r}")
    if frame == "W":
        if "T_E_W" not in fk:
            raise MeasuredFileError("fk.frame 'W' needs fk.T_E_W (the hand-eye X used)")
        Sigma_EE = flange_covariance(fk["covariance"], fk["T_E_W"])
    else:
        if "T_E_W" in fk:
            raise MeasuredFileError("fk.T_E_W is only used with fk.frame 'W'")
        Sigma_EE = _covariance(fk["covariance"], (6, 6), "fk.covariance")

    lat = _block(doc, "latency", ("offset_sigma_s", "jitter_sigma_s"))
    if set(lat) != {"offset_sigma_s", "jitter_sigma_s"}:
        raise MeasuredFileError("latency needs 'offset_sigma_s' and 'jitter_sigma_s'")

    g = _block(doc, "g_depth", ("a_m", "b_per_m", "points"))
    points = None
    if set(g) == {"a_m", "b_per_m"}:
        a, b = _number(g["a_m"], "g_depth.a_m"), _number(g["b_per_m"], "g_depth.b_per_m")
    elif set(g) == {"points"}:
        points = g["points"]
        a, b = fit_g_depth(points)
    else:
        raise MeasuredFileError("g_depth needs either 'a_m' and 'b_per_m' or 'points'")

    source = doc.get("source", {})
    if not isinstance(source, Mapping):
        raise MeasuredFileError("source must be an object")
    return MeasuredErrors(
        status=doc["status"] if isinstance(doc["status"], str) else repr(doc["status"]),
        Sigma_EE=Sigma_EE,
        offset_sigma_s=_number(lat["offset_sigma_s"], "latency.offset_sigma_s"),
        jitter_sigma_s=_number(lat["jitter_sigma_s"], "latency.jitter_sigma_s"),
        g_depth_a=a,
        g_depth_b=b,
        xy_bootstrap=None if "bootstrap" not in xy else _array(xy["bootstrap"], "xy.bootstrap"),
        xy_covariance=None if "covariance" not in xy else _array(xy["covariance"], "xy.covariance"),
        g_depth_points=None if points is None else _array(points, "g_depth.points"),
        fk_frame=frame,
        source=source,
        sha256="" if sha256 is None else sha256,
        path=path,
    )


def _reject_constant(name: str) -> float:
    raise MeasuredFileError(f"{name} is not allowed (values must be finite)")


def _no_duplicates(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for k, v in pairs:
        if k in out:
            raise MeasuredFileError(f"duplicate key {k!r}")
        out[k] = v
    return out


def load_measured(path: str | Path) -> MeasuredErrors:
    """Read and validate ``measured_errors.json`` (ADR-070 D12); the sha256 of the file's
    bytes becomes :attr:`MeasuredErrors.sha256` and so enters the configuration hash."""
    p = Path(path)
    raw = p.read_bytes()
    try:
        doc = json.loads(
            raw.decode("utf-8"),
            parse_constant=_reject_constant,
            object_pairs_hook=_no_duplicates,
        )
    except MeasuredFileError as exc:  # NaN / Infinity or a duplicate key
        raise MeasuredFileError(f"{p}: {exc}") from exc
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise MeasuredFileError(f"{p}: not valid UTF-8 JSON ({exc})") from exc
    try:
        return parse_measured(doc, sha256=hashlib.sha256(raw).hexdigest(), path=str(p))
    except MeasuredFileError as exc:
        raise MeasuredFileError(f"{p}: {exc}") from exc


def measured_sim_config(path: str | Path, base: SimConfig | None = None) -> SimConfig:
    """:class:`~sim.g0.config.SimConfig` of the measured errors in ``path`` on ``base``
    (default: the prior configuration), i.e. ``load_measured(path).sim_config(base)``."""
    return load_measured(path).sim_config(base)


# ------------------------------------------------------------------------------ writing


def measured_dict(
    *,
    status: str,
    fk_covariance: ArrayLike,
    offset_sigma_s: float,
    jitter_sigma_s: float,
    xy_bootstrap: ArrayLike | None = None,
    xy_covariance: ArrayLike | None = None,
    fk_frame: str = "E",
    T_E_W: ArrayLike | None = None,
    g_depth_a: float | None = None,
    g_depth_b: float | None = None,
    g_depth_points: ArrayLike | None = None,
    source: Mapping[str, Any] | None = None,
    created_utc: str | None = None,
) -> dict[str, Any]:
    """Assemble a ``measured_errors.json`` document and validate it (:func:`parse_measured`).

    Give exactly one of ``xy_bootstrap`` and ``xy_covariance``, and either ``g_depth_a`` with
    ``g_depth_b`` or ``g_depth_points``; ``T_E_W`` only with ``fk_frame="W"``. ``source``
    holds free-text ids and input sha256 (no names).
    """
    xy: dict[str, Any] = {"labels": list(XY_LABELS)}
    if xy_bootstrap is not None:
        xy["bootstrap"] = np.asarray(xy_bootstrap, dtype=np.float64).tolist()
    if xy_covariance is not None:
        xy["covariance"] = np.asarray(xy_covariance, dtype=np.float64).tolist()
    fk: dict[str, Any] = {
        "frame": fk_frame,
        "covariance": np.asarray(fk_covariance, dtype=np.float64).tolist(),
    }
    if T_E_W is not None:
        fk["T_E_W"] = np.asarray(T_E_W, dtype=np.float64).tolist()
    g: dict[str, Any] = {}
    if g_depth_a is not None or g_depth_b is not None:
        g["a_m"], g["b_per_m"] = g_depth_a, g_depth_b
    if g_depth_points is not None:
        g["points"] = np.asarray(g_depth_points, dtype=np.float64).tolist()
    doc: dict[str, Any] = {
        "schema": SCHEMA,
        "schema_version": SCHEMA_VERSION,
        "status": status,
        "created_utc": created_utc or datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "conventions": dict(CONVENTIONS),
        "xy": xy,
        "fk": fk,
        "latency": {
            "offset_sigma_s": float(offset_sigma_s),
            "jitter_sigma_s": float(jitter_sigma_s),
        },
        "g_depth": g,
        "source": _plain(dict(source or {})),
    }
    parse_measured(doc)
    return doc


def _format_json(obj: object, indent: int = 2, level: int = 0) -> str:
    """JSON with nested containers indented and lists of scalars (matrix rows) on one line;
    floats in shortest round-trip form, so reading returns the same float64 values."""
    pad, inner = " " * (indent * level), " " * (indent * (level + 1))
    if isinstance(obj, Mapping):
        if not obj:
            return "{}"
        items = [
            f"{inner}{json.dumps(str(k))}: {_format_json(v, indent, level + 1)}"
            for k, v in obj.items()
        ]
        return "{\n" + ",\n".join(items) + "\n" + pad + "}"
    if isinstance(obj, list | tuple):
        if all(not isinstance(v, Mapping | list | tuple) for v in obj):
            return json.dumps(list(obj), allow_nan=False)
        items = [inner + _format_json(v, indent, level + 1) for v in obj]
        return "[\n" + ",\n".join(items) + "\n" + pad + "]"
    return json.dumps(obj, allow_nan=False)


def write_measured(path: str | Path, doc: Mapping[str, Any]) -> Path:
    """Validate ``doc`` (:func:`parse_measured`) and write it as UTF-8 JSON; returns the path.

    The written bytes define the file's sha256, hence the configuration hash of every run
    that loads it.
    """
    plain = _plain(doc)
    assert isinstance(plain, dict)
    parse_measured(plain)
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(_format_json(plain) + "\n", encoding="utf-8")
    return p
