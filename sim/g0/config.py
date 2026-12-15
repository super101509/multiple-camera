"""Configuration of the G0 simulator: grid cells, prior error model, variants and seeds.

Implements the configurable parts of README section 9 ("First two weeks: the G0 go/no-go
pilot"): the 45-cell grid ``C = {1.0, 1.25, 1.5, 1.75, 2.0}_rho x {20, 25, 30}_sigma [mm]
x {0.05, 0.10, 0.20}_v [m/s]`` with an RGB-D wrist, the robustness variants, the prior
(pre-measurement) error model and the random-number streams. Every implementation choice
that README section 9 does not fix is listed with its rationale in ``sim/g0/SPEC.md``.

Honesty labels: every number not measured on this robot is an estimate (est.) and vendor
facts are UNVERIFIED. The prior error model is replaced by the G0 day 5-8 measurements; no
value is hard-coded in the algorithms (``sim/g0/world.py``, ``sim/g0/episode.py``). The
measured errors enter as :attr:`ErrorConfig.measured`, read from ``measured_errors.json`` by
:mod:`sim.g0.measured` (README section 9, days 13-14; ADR-070 D12); the prior model stays the
default everywhere, and its configuration hash is unchanged by the optional field.

Pre-registration discipline (README section 9): the G0 decision grid is not pre-registered
until the annotated git tag ``prereg/g0`` exists. :func:`check_prereg` refuses to simulate
twin spacings ``rho < 3.0`` with realistic noise unless that tag exists and the caller
unlocks explicitly; zero-noise runs and the README's "huge axial noise" sanity test stay
allowed (README section 9, "Sanity tests").
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
import subprocess
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import TYPE_CHECKING, Literal

import numpy as np

from dpt.core.camera import PinholeCamera
from dpt.platform.reach import ApproachConfig, ViewSampling
from dpt.platform.so101 import LookAtOptions
from dpt.prior.errors import (
    ErrorModel,
    QuadraticDepthNoise,
    diag_pose_cov,
    error_model_from_covariances,
    prior_error_model,
)

if TYPE_CHECKING:  # pragma: no cover - typing only (sim.g0.measured imports this module)
    from sim.g0.measured import MeasuredErrors

REPO_ROOT = Path(__file__).resolve().parents[2]

#: README section 9: twin spacing levels of the grid (centre distance / mean diameter).
RHO_LEVELS: tuple[float, ...] = (1.0, 1.25, 1.5, 1.75, 2.0)
#: README section 9: G fruit-centre depth std levels, m (20, 25, 30 mm).
SIGMA_LEVELS: tuple[float, ...] = (0.020, 0.025, 0.030)
#: README section 9: approach speeds, m/s (assumptions until M0.6).
SPEED_LEVELS: tuple[float, ...] = (0.05, 0.10, 0.20)
#: README section 9, realistic region R: rho 1.0-2.0 and sigma_z^G 20-30 mm.
REALISTIC_RHO: tuple[float, float] = (1.0, 2.0)
REALISTIC_SIGMA: tuple[float, float] = (0.020, 0.030)
#: Pre-registration tag of README section 8 ("Pre-registration") and section 9 (day 0).
PREREG_TAG = "prereg/g0"
#: Smallest twin spacing that may be simulated with realistic noise before ``prereg/g0``
#: (ground rule of this workflow; the WP0.3 benchmarks use rho = 3.0).
SAFE_RHO_MIN = 3.0
#: An axial G std at least this large counts as the README's "huge axial noise" sanity case
#: (about 3x the largest variant level of 35 mm; a simulator choice, not a measurement).
HUGE_G_SIGMA_MIN = 0.10

PURPOSES: dict[str, int] = {"eval": 0, "tune": 1, "smoke": 2, "test": 3, "bench": 4}
#: ``dataclasses.field`` metadata key: the canonical JSON (and so
#: :meth:`SimConfig.generation_hash`) leaves the field out while its value is ``None``. An
#: optional field added this way keeps every existing configuration hash and random stream
#: (ADR-070 D12: the measured errors; README section 8, "Pre-registration").
OMIT_IF_NONE = "omit_from_hash_if_none"


class PreregistrationError(RuntimeError):
    """Raised when a run would simulate the realistic region before ``prereg/g0`` exists."""


# --------------------------------------------------------------------------------- cameras


@dataclass(frozen=True)
class CameraSpec:
    """Undistorted pinhole camera from image size and full fields of view (README section 5)."""

    width: int
    height: int
    hfov_deg: float
    vfov_deg: float

    def camera(self) -> PinholeCamera:
        """The :class:`~dpt.core.camera.PinholeCamera` (principal point at the image centre)."""
        return PinholeCamera.from_fov(self.width, self.height, self.hfov_deg, self.vfov_deg)


#: W: RealSense D405 colour, 848 x 480 at 30 Hz, FOV about 87 x 58 deg (UNVERIFIED vendor
#: value, README section 5); fx about 447 px.
W_D405 = CameraSpec(848, 480, 87.0, 58.0)
#: G: RealSense D435i colour, 1920 x 1080 at 30 Hz, FOV about 69 x 42 deg (UNVERIFIED).
G_D435I = CameraSpec(1920, 1080, 69.0, 42.0)


# ------------------------------------------------------------------------------ error model


@dataclass(frozen=True)
class ErrorConfig:
    """Prior error model of the G0 simulator (README sections 5, 6 M2 and 9); all est.

    Robot-side standard deviations (X, Y, FK, latency, depth scale) are multiplied by
    ``scale`` and G-side ones (ledger noise and ledger radius error) by ``g_scale``. The
    README section 9 robustness variants "errors x0.75 and x1.25" set ``scale`` only
    (:class:`Variant`): README's realistic-region table lists the G depth std as its own
    grid axis (with its own range variant, 15-35 mm) and the "FK, hand-eye and latency
    errors" as the measured, bootstrap-resampled row, and its inflation rule rescales the
    two with separate factors; scaling G as well would give a cell labelled 20 mm a 25 mm
    std. ``g_scale`` stays available (README section 9 inflation step for ``sigma_z(D)``);
    no variant sets it. Wrist measurement noise (detection pixels, wrist depth) is never
    scaled.

    ``distribution = "student_t"`` draws every robot and G error vector from a multivariate
    Student-t with ``t_dof`` degrees of freedom scaled to the same covariance (README
    section 9 variant "Gaussian vs Student-t (4 degrees of freedom) errors").

    **Measured errors** (README section 9, days 13-14: "final maps under measured errors";
    ADR-070 D12). With ``measured`` set (a :class:`sim.g0.measured.MeasuredErrors`, built by
    :func:`sim.g0.measured.load_measured`), the robot-side terms and the G depth model come
    from the measurement file instead of the scalar prior fields, which are then ignored:
    X-Y (bootstrap replicates or a 12 x 12 covariance, cross block included), the tier-0
    flange twist (full 6 x 6 covariance), the latency offset and jitter, and ``sigma_z(D)``.
    ``scale``, ``g_scale``, ``distribution``, ``sigma_s`` (depth scale, 0 as in the prior)
    and the G lateral, ledger radius and wrist terms keep their meaning; the methods'
    :meth:`error_model` uses the same measured covariances. ``measured = None`` (the
    default) is the prior model, and the field is then left out of the configuration hash
    (:data:`OMIT_IF_NONE`), so prior-model hashes and random streams are unchanged; when
    set, the file's sha256 enters the hash (:meth:`SimConfig.generation_hash`).
    """

    # Hand-eye X = T_E_W, right perturbation with twist in W. Est.: README section 5
    # acceptance "bootstrap 95 % half-width X <= 2 mm and 0.3 deg" divided by 1.96.
    x_sigma_t: float = 1.0e-3  # m per translation axis (est.)
    x_sigma_r_deg: float = 0.15  # deg per rotation axis (est.)
    # Robot-world Y = T_G_B, twist in B. Est.: "Y <= 3 mm and 0.2 deg" / 1.96.
    y_sigma_t: float = 1.5e-3  # m (est.)
    y_sigma_r_deg: float = 0.10  # deg (est.)
    # X-Y cross block of the joint bootstrap covariance (README M0.3): zero in the prior.
    # FK residual, tier 0 (README section 5 "FK chain error and the Lite 6 trigger"): one
    # draw per episode of a right perturbation of the flange pose, T_B_E(q) Exp(eps_E).
    # Est. from the third-party +-2.96 mm calculated backlash tip error, 7.5 mm deflection
    # under 300 g scaled to the about 90 g wrist payload, and 0.7 mm per encoder count.
    ee_sigma_t: float = 2.0e-3  # m per axis (est.)
    ee_sigma_r_deg: float = 0.3  # deg per axis (est.)
    # Latency: delta_W estimated without bias; per-episode offset error (README: offset
    # 95 % CI half-width <= 2 ms) and per-frame jitter (README threshold sigma_delta <= 2 ms).
    sigma_offset: float = 1.0e-3  # s (est.)
    sigma_jitter: float = 2.0e-3  # s (est.)
    delta_hat: float = 0.0  # s, the method's latency estimate; only delta - delta_hat matters
    # G depth-scale error s_G (true centre = (1 + s_G) mu_G): zero in the prior model
    # because README section 9 does not list it; the code path is kept.
    sigma_s: float = 0.0  # dimensionless (est.)
    # G fruit-centre depth noise sigma_z(D) = a + b D^2 (README section 9: 2.2 + 10.0 D^2 mm,
    # D in m, through 3.13 mm at 0.3 m and 24.72 mm at 1.5 m; an assumption lab_v0 replaces).
    g_depth_a: float = 2.2e-3  # m (README section 9 fit, est.)
    g_depth_b: float = 10.0e-3  # 1/m (README section 9 fit, est.)
    # G lateral noise: 2 px of mask-centroid noise (README section 9, est.), i.e.
    # sigma_lat = 2 px * D / f_G.
    g_lateral_px: float = 2.0  # px (est.)
    # Sanity-test override: a fixed axial G std (m) for every fruit instead of sigma_z(D).
    # None in every grid cell; README section 9 "huge axial noise" sanity test only.
    g_axial_sigma: float | None = None
    # Ledger radius error and the M2 radius std (README M2 depth row kappa_W^2 sigma_r^2).
    sigma_r: float = 1.5e-3  # m (est.)
    # Wrist detection noise, isotropic (README section 9: "2 px noise (est.)").
    det_sigma_px: float = 2.0  # px (est.)
    # Wrist (D405-like) surface-depth noise sigma_zW(Z) = 0.5 + 20 Z^2 mm, about 1 mm at
    # 0.15 m (est.); README section 9 "D405-like depth noise (est.)".
    w_depth_a: float = 0.5e-3  # m (est.)
    w_depth_b: float = 20.0e-3  # 1/m (est.)
    # Surface-to-centre factor of the wrist depth (README M2: z_hat_s = z_hat - kappa_W r).
    kappa_W: float = 1.0  # est.
    # Error multipliers and distribution (README section 9 robustness variants).
    scale: float = 1.0  # robot-side stds (X, Y, FK, latency, depth scale)
    g_scale: float = 1.0  # G-side stds (ledger noise, ledger radius)
    distribution: Literal["gaussian", "student_t"] = "gaussian"
    t_dof: float = 4.0  # README section 9: Student-t with 4 degrees of freedom
    # Measured errors of G0 days 5-8 (ADR-070 D12); None = the prior model above. Left out
    # of the configuration hash while None (keeps the documented prior hash).
    measured: MeasuredErrors | None = field(default=None, metadata={OMIT_IF_NONE: True})

    def __post_init__(self) -> None:
        stds = (
            self.x_sigma_t,
            self.x_sigma_r_deg,
            self.y_sigma_t,
            self.y_sigma_r_deg,
            self.ee_sigma_t,
            self.ee_sigma_r_deg,
            self.sigma_offset,
            self.sigma_jitter,
            self.sigma_s,
            self.g_lateral_px,
            self.sigma_r,
            self.det_sigma_px,
            self.scale,
            self.g_scale,
        )
        if min(stds) < 0.0:
            raise ValueError("standard deviations and scales must be non-negative")
        if self.distribution not in ("gaussian", "student_t"):
            raise ValueError(f"unknown distribution {self.distribution!r}")
        if self.distribution == "student_t" and self.t_dof <= 2.0:
            raise ValueError("a Student-t with matched covariance needs t_dof > 2")
        if self.g_axial_sigma is not None and self.g_axial_sigma < 0.0:
            raise ValueError("g_axial_sigma must be non-negative")
        if self.measured is not None and getattr(self.measured, "hash_record", None) is None:
            raise TypeError("measured must be a sim.g0.measured.MeasuredErrors")

    # -- derived quantities ------------------------------------------------------------

    def g_depth_noise(self) -> QuadraticDepthNoise:
        """Unscaled G depth model ``sigma_z(D) = a + b D^2`` (README section 9); the
        measured fit when :attr:`measured` is set (ADR-070 D12)."""
        if self.measured is not None:
            return self.measured.g_depth_noise()
        return QuadraticDepthNoise(self.g_depth_a, self.g_depth_b)

    def w_depth_noise(self) -> QuadraticDepthNoise:
        """Wrist depth noise ``sigma_zW(Z)`` (est.)."""
        return QuadraticDepthNoise(self.w_depth_a, self.w_depth_b)

    def g_axial_std(self, depth: np.ndarray) -> np.ndarray:
        """Axial G std (m) at fruit depths ``depth`` in G, including ``g_scale``."""
        depth = np.asarray(depth, dtype=np.float64)
        base = (
            self.g_depth_noise()(depth)
            if self.g_axial_sigma is None
            else np.full(depth.shape, self.g_axial_sigma)
        )
        return self.g_scale * base

    @property
    def g_lateral_std_px(self) -> float:
        """Lateral G std in px, including ``g_scale``."""
        return self.g_scale * self.g_lateral_px

    @property
    def radius_std(self) -> float:
        """Ledger radius std (m), including ``g_scale``."""
        return self.g_scale * self.sigma_r

    @property
    def offset_std(self) -> float:
        """Per-episode latency offset std (s), including ``scale`` (measured if set)."""
        sigma = self.sigma_offset if self.measured is None else self.measured.offset_sigma_s
        return self.scale * sigma

    @property
    def jitter_std(self) -> float:
        """Per-frame latency jitter std (s), including ``scale`` (measured if set)."""
        sigma = self.sigma_jitter if self.measured is None else self.measured.jitter_sigma_s
        return self.scale * sigma

    def Sigma_XY(self) -> np.ndarray:
        """12x12 covariance of ``[xi_X; xi_Y]``, times ``scale**2``: zero cross block in the
        prior; the measured (bootstrap) covariance, cross block included, if set."""
        if self.measured is not None:
            return self.scale**2 * self.measured.Sigma_XY
        out = np.zeros((12, 12))
        out[:6, :6] = diag_pose_cov(
            self.scale * self.x_sigma_t, self.scale * math.radians(self.x_sigma_r_deg)
        )
        out[6:, 6:] = diag_pose_cov(
            self.scale * self.y_sigma_t, self.scale * math.radians(self.y_sigma_r_deg)
        )
        return out

    def Sigma_EE(self) -> np.ndarray:
        """6x6 tier-0 flange-twist covariance (twist in E), times ``scale**2`` (measured if
        set)."""
        if self.measured is not None:
            return self.scale**2 * self.measured.Sigma_EE
        return diag_pose_cov(
            self.scale * self.ee_sigma_t, self.scale * math.radians(self.ee_sigma_r_deg)
        )

    def error_model(self) -> ErrorModel:
        """The M2 :class:`~dpt.prior.errors.ErrorModel` matching this configuration.

        This is the model the methods assume (B5p's ``Sigma_c``, ``R_det``, depth row). In
        every variant it is the generating model itself (the methods know the variant's
        covariance; Student-t draws keep the same covariance). With :attr:`measured` set it
        holds the same measured covariances the episodes are drawn with (ADR-070 D12):
        ``Sigma_XY`` with the X-Y cross block (for bootstrap replicates their covariance,
        which equals the covariance of the resampled rows), ``Sigma_EE``, and
        ``sigma_delta^2 = sigma_offset^2 + sigma_jitter^2``, all times ``scale**2``.
        """
        if self.measured is not None:
            m = self.measured
            return error_model_from_covariances(
                Sigma_XY=m.Sigma_XY,
                Sigma_EE=m.Sigma_EE,
                sigma_offset=m.offset_sigma_s,
                sigma_jitter=m.jitter_sigma_s,
                sigma_s=self.sigma_s,
                det_sigma_px=self.det_sigma_px,
                w_depth_a=self.w_depth_a,
                w_depth_b=self.w_depth_b,
                kappa_W=self.kappa_W,
                sigma_r=self.radius_std,
                scale=self.scale,
            )
        return prior_error_model(
            x_sigma_t=self.x_sigma_t,
            x_sigma_r_deg=self.x_sigma_r_deg,
            y_sigma_t=self.y_sigma_t,
            y_sigma_r_deg=self.y_sigma_r_deg,
            ee_sigma_t=self.ee_sigma_t,
            ee_sigma_r_deg=self.ee_sigma_r_deg,
            sigma_offset=self.sigma_offset,
            sigma_jitter=self.sigma_jitter,
            sigma_s=self.sigma_s,
            det_sigma_px=self.det_sigma_px,
            w_depth_a=self.w_depth_a,
            w_depth_b=self.w_depth_b,
            kappa_W=self.kappa_W,
            sigma_r=self.radius_std,
            scale=self.scale,
        )

    @property
    def robot_errors_zero(self) -> bool:
        """True when every robot-side error std is zero (X, Y, FK, latency, depth scale).

        A measured configuration (ADR-070 D12) counts as zero only if every covariance and
        std in the file is zero (or ``scale == 0``); the prior scalar fields, which it
        ignores, do not count. So the pre-registration guard keeps refusing R for it.
        """
        if self.scale == 0.0:
            return True
        if self.measured is not None:
            return self.measured.robot_errors_zero and self.sigma_s == 0.0
        return not any(
            (
                self.x_sigma_t,
                self.x_sigma_r_deg,
                self.y_sigma_t,
                self.y_sigma_r_deg,
                self.ee_sigma_t,
                self.ee_sigma_r_deg,
                self.sigma_offset,
                self.sigma_jitter,
                self.sigma_s,
            )
        )

    @property
    def g_errors_zero(self) -> bool:
        """True when the G ledger noise and the ledger radius error are zero."""
        if self.g_scale == 0.0:
            return True
        axial_zero = self.g_axial_sigma == 0.0
        return axial_zero and self.g_lateral_px == 0.0 and self.sigma_r == 0.0

    @property
    def is_huge_axial_sanity(self) -> bool:
        """README section 9 sanity case: robot errors zero, huge axial G noise only (never
        a measured configuration with a non-zero covariance, see :attr:`robot_errors_zero`)."""
        return (
            self.robot_errors_zero
            and self.g_axial_sigma is not None
            and self.g_scale * self.g_axial_sigma >= HUGE_G_SIGMA_MIN
        )

    @classmethod
    def zero(cls) -> ErrorConfig:
        """Every error and noise term zero (README section 9 sanity test "zero noise")."""
        return cls(scale=0.0, g_scale=0.0, det_sigma_px=0.0, w_depth_a=0.0, w_depth_b=0.0)


# ------------------------------------------------------------------------- world, episode


@dataclass(frozen=True)
class WorldConfig:
    """Scene geometry of README section 9 ("Simulator specification") and section 5."""

    # Fruit: ellipsoids with mean diameter d_bar ~ U(25, 35) mm (README section 9, est.);
    # all fruit of an episode share d_bar (look-alikes); per-fruit elongation c/a ~
    # U(1.0, 1.2) (est.); orientation uniform on SO(3) (est.; README does not fix it).
    d_bar_range: tuple[float, float] = (0.025, 0.035)  # m (est.)
    elongation_range: tuple[float, float] = (1.0, 1.2)  # c/a (est.)
    # Target (plant) centre in B: 0.25-0.30 m in front of the base (README section 5),
    # |y| <= 0.05 m and 0.08-0.16 m above base_link (est.; see SPEC.md, "World").
    target_x: tuple[float, float] = (0.25, 0.30)  # m
    target_y: tuple[float, float] = (-0.05, 0.05)  # m (est.)
    target_z: tuple[float, float] = (0.08, 0.16)  # m (est.)
    # Twin direction: "uniform" on the sphere (README section 9) or "behind_on_g_ray"
    # (along the G optical axis behind the target; only for the huge-axial sanity test).
    twin_direction: Literal["uniform", "behind_on_g_ray"] = "uniform"
    # Extra fruit: 0-3 (README section 9), count uniform (est.); centres volume-uniform in
    # the shell rho*d_bar .. (rho + extra_shell)*d_bar around the target (est.), at least
    # extra_min_rho*d_bar from every other fruit (README: rho >= 1) and not intersecting.
    n_extra: tuple[int, int] = (0, 3)  # inclusive range
    extra_shell: float = 2.0  # mean diameters beyond the twin distance (est.)
    extra_min_rho: float = 1.0  # README section 9
    # Table plane in B (bottom of the SO-101 base meshes, dpt.platform.so101): an extra
    # fruit must lie entirely above it (choice; README fixes only the count and rho >= 1).
    # The twin keeps README's uniform direction: below the table in 0 of 1,000 zero-noise
    # scenes at rho = 1.0, 2.0 and 2.5 and in 1.8 % at rho = 3.0 (SPEC.md W11). None
    # disables the check.
    table_z: float | None = -0.0024  # m
    # G visibility of the target >= 50 % (README section 9, realistic region table).
    min_target_vis_G: float = 0.5
    # G placement: pitched down 20-35 deg (README section 5); the 3D angle between the W
    # viewing ray at handoff and the G optical axis ~ U(40, 80) deg (README sections 5, 9).
    g_pitch_deg: tuple[float, float] = (20.0, 35.0)
    approach_angle_deg: tuple[float, float] = (40.0, 80.0)
    # Visibility sampling (Vogel points per silhouette; see SPEC.md for the accuracy).
    n_samples_W: int = 512
    n_samples_G: int = 256
    z_near: float = 0.01  # m, a fruit closer than this to a camera plane is not rendered
    # Rejection-sampling budgets.
    max_orientation_tries: int = 30
    max_twin_rounds: int = 200
    max_extra_tries: int = 50
    max_view_rounds: int = 30

    def __post_init__(self) -> None:
        if not 0 <= self.n_extra[0] <= self.n_extra[1] <= 3:
            raise ValueError("n_extra must lie in 0..3 (five fruit slots)")
        if self.twin_direction not in ("uniform", "behind_on_g_ray"):
            raise ValueError(f"unknown twin_direction {self.twin_direction!r}")
        lo, hi = self.approach_angle_deg
        if not 0.0 <= lo <= hi <= 180.0:
            raise ValueError("approach_angle_deg must satisfy 0 <= lo <= hi <= 180")

    @property
    def n_slots(self) -> int:
        """Fruit slots per episode: target, twin and up to ``n_extra[1]`` extra fruit."""
        return 2 + self.n_extra[1]


@dataclass(frozen=True)
class DetectionConfig:
    """Wrist (and G) detection model of README section 9 (est.)."""

    # Detection probability from the visible fraction nu (est.):
    # p_det = clip((nu - nu_lo) / (nu_hi - nu_lo), 0, 1), i.e. (nu - 0.1) / 0.4.
    nu_lo: float = 0.1
    nu_hi: float = 0.5
    # Wrist detection centre: "visible" = centroid of the visible part of the projected
    # silhouette (README section 9 "projected visible centres"); "amodal" = centroid of the
    # whole silhouette; "projected" = projection of the 3D centre (diagnostics only).
    centre: Literal["visible", "amodal", "projected"] = "visible"
    # Wrist clutter (false detections), Poisson per frame; README section 9 lists none, so
    # the default is 0 (est.); kept for the stage-1 clutter density.
    clutter_rate: float = 0.0
    clutter_max: int = 3
    clutter_box_px: float = 40.0
    # Ledger membership: fruit other than the target enter the ledger with probability
    # p_det(nu_G) (est.); the target is always in the ledger (it was selected in G).
    g_detect: bool = True
    # D405 valid depth range (about 0.07-0.5 m, UNVERIFIED vendor value).
    w_depth_range: tuple[float, float] = (0.07, 0.5)

    def __post_init__(self) -> None:
        if not 0.0 <= self.nu_lo < self.nu_hi <= 1.0:
            raise ValueError("need 0 <= nu_lo < nu_hi <= 1")
        if self.centre not in ("visible", "amodal", "projected"):
            raise ValueError(f"unknown centre {self.centre!r}")
        if self.clutter_rate < 0.0 or self.clutter_max < 0:
            raise ValueError("clutter settings must be non-negative")

    def p_det(self, nu: np.ndarray) -> np.ndarray:
        """Detection probability ``clip((nu - nu_lo) / (nu_hi - nu_lo), 0, 1)`` (est.)."""
        nu = np.asarray(nu, dtype=np.float64)
        return np.clip((nu - self.nu_lo) / (self.nu_hi - self.nu_lo), 0.0, 1.0)


def _default_view() -> ViewSampling:
    # dpt.platform.reach defaults: W centre 0.17-0.32 m from the aim, elevation 0-90 deg
    # area-uniform, relative azimuth +-90 deg, target >= 20 px inside the image (est.).
    return ViewSampling()


def _default_approach() -> ApproachConfig:
    # 0.15 m standoff (README section 9). Joint speeds are capped at the URDF velocity
    # limit of 10 rad/s (<limit velocity="10">, UNVERIFIED as a physical servo limit).
    return ApproachConfig(max_joint_speed=10.0)


@dataclass(frozen=True)
class EpisodeConfig:
    """Wrist motion, frame timing and event definitions (README sections 8 and 9)."""

    fps: float = 30.0  # W frame rate (README section 5: 848x480 at 30 Hz)
    view: ViewSampling = field(default_factory=_default_view)
    approach: ApproachConfig = field(default_factory=_default_approach)
    # IK options of the warm-started pre-pose re-solve at the G estimate.
    warm_ik: LookAtOptions = field(default_factory=lambda: LookAtOptions(max_iter=25))
    # The approach aims at the G estimate (README section 9); "true_target" is only for the
    # huge-axial sanity test, where the G estimate would leave the reachable set.
    aim: Literal["g_estimate", "true_target"] = "g_estimate"
    # Pre-poses on the approach-angle cone tried when the natural pre-pose fails at the G
    # estimate (rounds x candidates per episode, see SPEC.md "Episode").
    cone_rounds: int = 6
    cone_candidates: int = 8
    max_episode_rounds: int = 20
    # Collision proxy: the planned W optical-centre path must stay this far from every fruit
    # surface (largest semi-axis), about half the 42 mm D405 body plus a margin (est.; the
    # body size is an UNVERIFIED vendor value; arm links and gripper jaws are not modelled).
    min_clearance: float = 0.025  # m (est.)
    post_arrival_frames: int = 0  # frames after the act frame (approach-only mode: 0)
    # README section 8: t_0 = first frame with nu_W(target) >= 0.25 and A_W >= 1024 px.
    t0_nu: float = 0.25
    t0_area_px: float = 1024.0

    def __post_init__(self) -> None:
        if self.fps <= 0.0:
            raise ValueError("fps must be positive")
        if self.aim not in ("g_estimate", "true_target"):
            raise ValueError(f"unknown aim {self.aim!r}")


@dataclass(frozen=True)
class SeedConfig:
    """Random streams: one ``SeedSequence`` per (configuration, cell, purpose, chunk)."""

    base: int = 20261215  # arbitrary fixed entropy (the date the simulator was written)
    chunk_size: int = 1000  # episodes per chunk; part of the frozen spec (streams depend on it)


@dataclass(frozen=True)
class SimConfig:
    """Everything that defines the generated episodes (except the grid cell)."""

    world: WorldConfig = field(default_factory=WorldConfig)
    errors: ErrorConfig = field(default_factory=ErrorConfig)
    detection: DetectionConfig = field(default_factory=DetectionConfig)
    episode: EpisodeConfig = field(default_factory=EpisodeConfig)
    cam_W: CameraSpec = W_D405
    cam_G: CameraSpec = G_D435I
    seeds: SeedConfig = field(default_factory=SeedConfig)

    def generation_hash(self) -> str:
        """sha256 of the canonical configuration; part of every random stream's key.

        A measured configuration (ADR-070 D12) enters with the sha256 of its measurement
        file (:meth:`sim.g0.measured.MeasuredErrors.hash_record`) and its ``scale``, so every
        random stream changes with the file; the prior model hashes as before.
        """
        return hashlib.sha256(_canonical_json(self).encode("utf-8")).hexdigest()

    @classmethod
    def zero_noise(cls) -> SimConfig:
        """Every robot, G and wrist error zero (README section 9 sanity test)."""
        return cls(errors=ErrorConfig.zero())

    @classmethod
    def huge_axial(cls, sigma_axial: float = 0.2) -> SimConfig:
        """README section 9 sanity test "huge axial noise with twins separated in depth".

        Robot, lateral G, radius and wrist errors are zero; every G ledger entry has the
        axial std ``sigma_axial`` (m, >= 0.10); the twin sits behind the target on the G
        optical axis, there are no extra fruit, every fruit enters the ledger and the
        approach aims at the true target (an aim at the G estimate would leave the
        reachable set). With an isotropic assignment the expected wrong-twin rate is
        ``1 - Phi(rho d_bar / (sqrt(2) sigma_axial))``, about 46 % for rho d_bar = 30 mm
        and 0.2 m (approaching 50 % as the noise grows).
        """
        if sigma_axial < HUGE_G_SIGMA_MIN:
            raise ValueError(f"sigma_axial must be >= {HUGE_G_SIGMA_MIN} m")
        errors = replace(
            ErrorConfig.zero(), g_scale=1.0, g_axial_sigma=sigma_axial, g_lateral_px=0.0
        )
        errors = replace(errors, sigma_r=0.0)
        return cls(
            world=WorldConfig(twin_direction="behind_on_g_ray", n_extra=(0, 0)),
            errors=errors,
            detection=DetectionConfig(g_detect=False),
            episode=EpisodeConfig(aim="true_target"),
        )


def _canonical(obj: object) -> object:
    """JSON-able form of a configuration value (see :meth:`SimConfig.generation_hash`).

    An object with a ``hash_record()`` method is represented by its record (the measured
    errors: schema and file sha256, not their arrays); dataclass fields marked
    :data:`OMIT_IF_NONE` are left out while ``None``.
    """
    record = getattr(obj, "hash_record", None)
    if record is not None and callable(record) and not isinstance(obj, type):
        return _canonical(record())
    if dataclasses.is_dataclass(obj) and not isinstance(obj, type):
        out: dict[str, object] = {"__class__": type(obj).__name__}
        for f in dataclasses.fields(obj):
            value = getattr(obj, f.name)
            if value is None and f.metadata.get(OMIT_IF_NONE, False):
                continue
            out[f.name] = _canonical(value)
        return out
    if isinstance(obj, dict):
        return {str(k): _canonical(v) for k, v in obj.items()}
    if isinstance(obj, (tuple, list)):
        return [_canonical(v) for v in obj]
    if isinstance(obj, float):
        return repr(obj)
    if obj is None or isinstance(obj, (bool, int, str)):
        return obj
    if callable(obj):
        return f"{getattr(obj, '__module__', '?')}.{getattr(obj, '__qualname__', repr(obj))}"
    return repr(obj)


def _canonical_json(obj: object) -> str:
    return json.dumps(_canonical(obj), sort_keys=True, separators=(",", ":"))


# ------------------------------------------------------------------------------ grid cells


@dataclass(frozen=True)
class Cell:
    """One grid cell: twin spacing, G depth std at the target, approach speed, wrist sensor.

    ``sigma_z_G`` fixes the G distance through the depth model:
    ``D = sqrt((sigma - a) / b)`` (README section 9), so 20 / 25 / 30 mm give about
    1.334 / 1.510 / 1.667 m. The wrist sensor does not change the generated episodes
    (wrist depth is always simulated; an RGB-only method ignores it).
    """

    rho: float
    sigma_z_G: float  # m
    speed: float  # m/s
    wrist: Literal["rgbd", "rgb"] = "rgbd"

    def __post_init__(self) -> None:
        if self.rho < 1.0:
            raise ValueError("rigid fruit cannot have rho < 1 (README section 9)")
        if self.speed <= 0.0:
            raise ValueError("speed must be positive")
        if self.wrist not in ("rgbd", "rgb"):
            raise ValueError(f"unknown wrist sensor {self.wrist!r}")

    def g_distance(self, errors: ErrorConfig | None = None) -> float:
        """G distance D (m) at which the depth model gives ``sigma_z_G``."""
        model = (ErrorConfig() if errors is None else errors).g_depth_noise()
        if self.sigma_z_G <= model.a:
            raise ValueError(f"sigma_z_G must exceed the depth-model floor {model.a} m")
        return float(model.distance_for_sigma(self.sigma_z_G))

    @property
    def in_realistic_region(self) -> bool:
        """Inside README section 9's R: rho in 1.0-2.0 and sigma_z^G in 20-30 mm."""
        r_ok = REALISTIC_RHO[0] - 1e-9 <= self.rho <= REALISTIC_RHO[1] + 1e-9
        s_ok = REALISTIC_SIGMA[0] - 1e-12 <= self.sigma_z_G <= REALISTIC_SIGMA[1] + 1e-12
        return r_ok and s_ok

    def generation_key(self) -> tuple[int, int, int]:
        """Integer key of the generation-relevant parameters (rho, sigma, speed)."""
        return (
            int(round(self.rho * 1e4)),
            int(round(self.sigma_z_G * 1e7)),
            int(round(self.speed * 1e5)),
        )

    @property
    def label(self) -> str:
        return f"rho{self.rho:.2f}_sz{self.sigma_z_G * 1e3:.0f}mm_v{self.speed:.2f}_{self.wrist}"


def grid_cells(
    rho_levels: tuple[float, ...] = RHO_LEVELS,
    sigma_levels: tuple[float, ...] = SIGMA_LEVELS,
    speed_levels: tuple[float, ...] = SPEED_LEVELS,
    wrist: Literal["rgbd", "rgb"] = "rgbd",
) -> tuple[Cell, ...]:
    """Cartesian product of the levels, rho slowest, speed fastest (README section 9)."""
    return tuple(
        Cell(r, s, v, wrist) for r in rho_levels for s in sigma_levels for v in speed_levels
    )


#: The 45 cells of README section 9 (RGB-D wrist).
BASE_GRID: tuple[Cell, ...] = grid_cells()


# -------------------------------------------------------------------------------- variants


@dataclass(frozen=True)
class Variant:
    """A robustness variant of README section 9 and its grid.

    ``WTR_R`` of a variant is the unweighted mean over its cells (README section 9 formula
    with the variant's levels). Range variants use the base level spacing (rho step 0.25,
    sigma step 5 mm), so their cells are subsets or supersets of the base grid.
    """

    name: str
    rho_levels: tuple[float, ...] = RHO_LEVELS
    sigma_levels: tuple[float, ...] = SIGMA_LEVELS
    speed_levels: tuple[float, ...] = SPEED_LEVELS
    error_scale: float = 1.0
    approach_angle_deg: tuple[float, float] = (40.0, 80.0)
    distribution: Literal["gaussian", "student_t"] = "gaussian"
    wrist: Literal["rgbd", "rgb"] = "rgbd"
    n_eval: int = 20000  # handoffs per cell (README section 9)
    n_tune: int = 2000  # held-out tuning episodes per cell for B5 (est. budget)

    def cells(self) -> tuple[Cell, ...]:
        return grid_cells(self.rho_levels, self.sigma_levels, self.speed_levels, self.wrist)

    def apply(self, base: SimConfig | None = None) -> SimConfig:
        """The simulator configuration of this variant derived from ``base``.

        ``error_scale`` multiplies the robot-side stds only (``ErrorConfig.scale``); the G
        ledger noise keeps the cell's ``sigma_z^G`` (see :class:`ErrorConfig`).
        """
        base = SimConfig() if base is None else base
        errors = replace(
            base.errors,
            scale=base.errors.scale * self.error_scale,
            distribution=self.distribution,
        )
        world = replace(base.world, approach_angle_deg=self.approach_angle_deg)
        return replace(base, errors=errors, world=world)


VARIANTS: dict[str, Variant] = {
    v.name: v
    for v in (
        Variant("base"),
        Variant("errors_x0.75", error_scale=0.75),
        Variant("errors_x1.25", error_scale=1.25),
        Variant("rho_1.0-1.5", rho_levels=(1.0, 1.25, 1.5)),
        Variant("rho_1.0-2.5", rho_levels=(1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5)),
        Variant("sigma_15-35mm", sigma_levels=(0.015, 0.020, 0.025, 0.030, 0.035)),
        Variant("angle_0-90deg", approach_angle_deg=(0.0, 90.0)),
        Variant("student_t4", distribution="student_t"),
        Variant("rgb_only", wrist="rgb"),
    )
}


def unique_generation_units(
    variants: tuple[Variant, ...] | None = None, base: SimConfig | None = None
) -> dict[tuple[str, tuple[int, int, int]], tuple[SimConfig, Cell]]:
    """Distinct (configuration, cell) pairs that need episodes, keyed by hash and cell key.

    Variants that share a configuration and cell share episodes (for example the RGB-only
    variant and the base grid, or the rho 1.0-1.5 subset).
    """
    variants = tuple(VARIANTS.values()) if variants is None else variants
    out: dict[tuple[str, tuple[int, int, int]], tuple[SimConfig, Cell]] = {}
    for var in variants:
        cfg = var.apply(base)
        h = cfg.generation_hash()
        for cell in var.cells():
            out.setdefault((h, cell.generation_key()), (cfg, cell))
    return out


# ----------------------------------------------------------------------------------- seeds


def chunk_seed(cfg: SimConfig, cell: Cell, purpose: str, chunk: int) -> np.random.SeedSequence:
    """The ``SeedSequence`` of one chunk: depends on the configuration hash, the cell's
    generation key, the purpose (``eval``, ``tune``, ``smoke``, ``test``, ``bench``) and
    the chunk index, so streams never overlap between cells, purposes or variants."""
    if purpose not in PURPOSES:
        raise ValueError(f"purpose must be one of {sorted(PURPOSES)}")
    if chunk < 0:
        raise ValueError("chunk must be non-negative")
    h = int(cfg.generation_hash()[:16], 16)
    return np.random.SeedSequence(
        entropy=cfg.seeds.base,
        spawn_key=(h, *cell.generation_key(), PURPOSES[purpose], int(chunk)),
    )


def chunk_sizes(n_total: int, chunk_size: int) -> list[int]:
    """Episode counts of the chunks that make up ``n_total`` episodes."""
    if n_total < 0 or chunk_size <= 0:
        raise ValueError("need n_total >= 0 and chunk_size > 0")
    full, rest = divmod(n_total, chunk_size)
    return [chunk_size] * full + ([rest] if rest else [])


# -------------------------------------------------------------------- pre-registration guard


def prereg_tag_exists(repo: Path = REPO_ROOT) -> bool:
    """True if ``prereg/g0`` exists as an *annotated* tag (read-only ``git cat-file -t``).

    README section 8: "Tags are dated, annotated git tags"; a lightweight tag of that name
    (``git cat-file -t`` prints ``commit``) does not unlock the realistic region.
    """
    try:
        res = subprocess.run(
            ["git", "-C", str(repo), "cat-file", "-t", f"refs/tags/{PREREG_TAG}"],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return res.returncode == 0 and res.stdout.strip() == "tag"


def check_prereg(cell: Cell, cfg: SimConfig, *, unlock: bool = False) -> None:
    """Refuse realistic-region runs before ``prereg/g0`` (README section 9 discipline).

    Allowed without the tag: ``rho >= 3.0``; every robot and G error zero; and the README's
    "huge axial noise" sanity case (robot errors zero, axial G std >= 0.10 m). Anything
    else with ``rho < 3.0`` needs ``unlock=True`` *and* an existing ``prereg/g0`` tag. A
    measured-error configuration (ADR-070 D12) is realistic noise like the prior model: its
    robot errors are never zero (:attr:`ErrorConfig.robot_errors_zero`), so it is refused
    the same way.
    """
    if cell.rho >= SAFE_RHO_MIN:
        return
    err = cfg.errors
    if err.robot_errors_zero and (err.g_errors_zero or err.is_huge_axial_sanity):
        return
    if unlock and prereg_tag_exists():
        return
    raise PreregistrationError(
        f"cell {cell.label}: rho < {SAFE_RHO_MIN} with realistic noise may only be simulated "
        f"after the '{PREREG_TAG}' tag exists and with unlock=True (README section 9). "
        "Allowed now: rho >= 3.0, zero noise, or the huge-axial sanity test."
    )
