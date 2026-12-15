"""Record one sidecar episode (M0.7 lite, WP0.6; README section 5, "Recording format").

Examples::

    python -m dpt.cli.record --fake                        # 2 s from fake devices, no hardware
    python -m dpt.cli.record --fake --fake-faults drops,usb2,clock_step   # see the checks fire
    python -m dpt.cli.record --list-devices                # connected RealSense cameras
    python -m dpt.cli.record --seconds 20 --wrist-serial <serial> --global-serial <serial>

Real recordings use the RealSense backend for W (D405) and RealSense (D435i) or Orbbec
(Gemini 336, minimal and UNVERIFIED) for G. There is no real joint reader yet: the LeRobot
SO-101 reader is out of scope of WP0.6, so real recordings are camera-only (``--joints none``)
until it exists. ``--fake`` records from :class:`~dpt.platform.capture.fake.FakeDevice` and
:class:`~dpt.platform.recorder.joints.FakeJointReader` paced in real time; its episodes are
marked ``synthetic`` and go to ``dpt-data/fake/sidecar`` by default. All fake timing values are
est., not measurements.

Load: colour PNGs are lossless but costly. On the development container, PNG level 1 took about
180 ms per 1920x1080 colour frame, 36 ms per 848x480 colour frame and 25 ms per 848x480 depth
frame (synthetic images with sensor-like noise; est. for real images), so the default streams
need about 8 encoder cores and 9 GB/min (est.). Use ``--no-color``, a smaller ``--global-color``
or more ``--workers``; the manifest's ``writer.encoder_waits`` and the counter-gap check show
when encoding fell behind.

Exit codes: 0 the episode is intact and every gating check passed; 1 a gating check failed (the
episode is kept and its frames are flagged); 3 the integrity verification failed; 4 the
recording could not run (missing SDK, device error, unsupported option).
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

from dpt.platform.capture.clock import Clock, FakeClock, SystemClock
from dpt.platform.capture.fake import FakeDevice, FakeFaults
from dpt.platform.capture.frame import CAMERAS, Device, StreamSpec, parse_stream_spec
from dpt.platform.recorder.episode import EpisodeIds, EpisodeWriter, next_episode_index
from dpt.platform.recorder.joints import FakeJointReader, JointReader
from dpt.platform.recorder.recorder import record_episode

__all__ = ["FAKE_FAULTS", "build_parser", "main"]

EXIT_OK, EXIT_CHECKS, EXIT_INTEGRITY, EXIT_ERROR = 0, 1, 3, 4

#: Fault names accepted by ``--fake-faults`` (what each injects, in ``_fake_sources``).
FAKE_FAULTS = (
    "drops",
    "missing_metadata",
    "wrong_domain",
    "backstep",
    "clock_step",
    "usb2",
    "slow_joints",
)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="python -m dpt.cli.record",
        description="Record one sidecar episode (README section 5, Recording format).",
    )
    p.add_argument("--fake", action="store_true", help="fake cameras and joints, no hardware")
    p.add_argument("--list-devices", action="store_true", help="list RealSense devices, exit")
    p.add_argument("--root", type=Path, default=None, help="sidecar root folder")
    p.add_argument("--episode-index", type=int, default=None, help="default: next free index")
    p.add_argument("--seconds", type=float, default=None, help="duration (fake default 2 s)")
    p.add_argument("--cameras", default="global,wrist", help="comma list of global, wrist")
    p.add_argument("--rig-id", default=None)
    p.add_argument("--calib-id", default=None, help="calibration ID (calib.json)")
    p.add_argument("--fk-model-id", default=None)
    p.add_argument("--envelope-id", default=None)
    p.add_argument("--notes", default="", help="free text for the manifest (no personal data)")
    p.add_argument("--global-backend", choices=("realsense", "orbbec"), default="realsense")
    p.add_argument("--global-serial", default=None)
    p.add_argument("--wrist-serial", default=None)
    p.add_argument(
        "--global-color", default=None, help="WxH@FPS (default 1920x1080@30; --fake: 320x240@30)"
    )
    p.add_argument(
        "--global-depth", default=None, help="WxH@FPS (default 848x480@30; --fake: 320x240@30)"
    )
    p.add_argument(
        "--wrist-color", default=None, help="WxH@FPS (default 848x480@30; --fake: 320x240@30)"
    )
    p.add_argument(
        "--wrist-depth", default=None, help="WxH@FPS (default 848x480@30; --fake: 320x240@30)"
    )
    p.add_argument(
        "--joints",
        choices=("auto", "fake", "none", "lerobot"),
        default="auto",
        help="joint reader; auto: fake with --fake, else none (LeRobot reader not implemented)",
    )
    p.add_argument("--no-color", action="store_true", help="do not store colour PNGs")
    p.add_argument(
        "--warmup", type=float, default=None, help="s discarded at start (real: 2, est.)"
    )
    p.add_argument("--workers", type=int, default=4, help="PNG encoder threads")
    p.add_argument("--png-compression", type=int, default=1, choices=range(10))
    p.add_argument(
        "--fake-faults", default="", help=f"comma list for --fake: {', '.join(FAKE_FAULTS)}"
    )
    p.add_argument("--deep-verify", action="store_true", help="also decode every PNG after")
    p.add_argument("--quiet", action="store_true", help="print failures only")
    return p


def _spec(kind: str, text: str | None, default: str) -> StreamSpec:
    return parse_stream_spec(kind, text or default)


def _fake_sources(
    cameras: Sequence[str], a: argparse.Namespace, faults: set[str]
) -> tuple[dict[str, Device], JointReader | None, FakeClock]:
    steps = [(1_000_000_000, 5_000_000)] if "clock_step" in faults else []  # +5 ms after 1 s
    clock = FakeClock(steps, live=True)
    devices: dict[str, Device] = {}
    # exposure (us, est.), depth scale (librealsense defaults of the D435i and D405), seed
    defaults = {"global": (8000, 1e-3, 11), "wrist": (4000, 1e-4, 12)}
    for cam in cameras:
        exposure, scale, seed = defaults[cam]
        ff = FakeFaults(
            drop_frames=frozenset(range(7, 10_000, 50)) if "drops" in faults else frozenset(),
            missing_metadata=frozenset({10, 11, 12})
            if "missing_metadata" in faults
            else frozenset(),
            wrong_domain=frozenset({5, 6}) if "wrong_domain" in faults else frozenset(),
            timestamp_backsteps={20: 40_000_000} if "backstep" in faults else {},
            usb_descriptor="2.1" if ("usb2" in faults and cam == "wrist") else "3.2",
        )
        devices[cam] = FakeDevice(
            cam,
            streams=(
                _spec("color", getattr(a, f"{cam}_color"), "320x240@30"),
                _spec("depth", getattr(a, f"{cam}_depth"), "320x240@30"),
            ),
            clock=clock,
            exposure_us=exposure,
            depth_scale_m=scale,
            faults=ff,
            seed=seed,
            name=f"FakeDevice ({cam})",
            serial=f"FAKE-{cam.upper()}",
        )
    joints: JointReader | None = None
    if a.joints in ("auto", "fake"):
        slow = {i: 8_000_000 for i in range(3, 100_000, 33)} if "slow_joints" in faults else {}
        joints = FakeJointReader(clock=clock, slow_reads=slow)
    return devices, joints, clock


def _real_sources(cameras: Sequence[str], a: argparse.Namespace) -> dict[str, Device]:
    from dpt.platform.capture.orbbec import OrbbecDevice, require_orbbec
    from dpt.platform.capture.realsense import RealSenseDevice, require_realsense

    devices: dict[str, Device] = {}
    if "wrist" in cameras:
        require_realsense()
        devices["wrist"] = RealSenseDevice(
            "wrist",
            serial=a.wrist_serial,
            streams=(
                _spec("color", a.wrist_color, "848x480@30"),
                _spec("depth", a.wrist_depth, "848x480@30"),
            ),
        )
    if "global" in cameras:
        color = _spec("color", a.global_color, "1920x1080@30")
        depth = _spec("depth", a.global_depth, "848x480@30")
        if a.global_backend == "realsense":
            require_realsense()
            devices["global"] = RealSenseDevice(
                "global", serial=a.global_serial, streams=(color, depth)
            )
        else:
            require_orbbec()
            devices["global"] = OrbbecDevice(
                "global", serial=a.global_serial, streams=(color, depth)
            )
    return devices


def main(argv: Sequence[str] | None = None) -> int:
    a = build_parser().parse_args(argv)
    if a.list_devices:
        from dpt.platform.capture.realsense import list_realsense_devices

        devs = list_realsense_devices()
        for d in devs:
            print(d)
        if not devs:
            print("no RealSense device found (or pyrealsense2 not installed)")
        return EXIT_OK
    cameras = [c.strip() for c in a.cameras.split(",") if c.strip()]
    if not cameras or any(c not in CAMERAS for c in cameras):
        print(f"--cameras must be a comma list of {CAMERAS}", file=sys.stderr)
        return EXIT_ERROR
    faults = {f.strip() for f in a.fake_faults.split(",") if f.strip()}
    if faults - set(FAKE_FAULTS) or (faults and not a.fake):
        print(f"--fake-faults needs --fake and names from {FAKE_FAULTS}", file=sys.stderr)
        return EXIT_ERROR
    if a.joints == "lerobot":
        print(
            "the LeRobot SO-101 joint reader is not implemented yet (out of scope of WP0.6); "
            "use --joints none for a camera-only recording",
            file=sys.stderr,
        )
        return EXIT_ERROR
    if a.joints == "fake" and not a.fake:
        print("--joints fake needs --fake", file=sys.stderr)
        return EXIT_ERROR

    clock: Clock
    joints: JointReader | None = None
    try:
        if a.fake:
            devices, joints, clock = _fake_sources(cameras, a, faults)
        else:
            devices, clock = _real_sources(cameras, a), SystemClock()
            if a.joints == "auto":
                print("note: camera-only recording (no joint reader implemented yet)")
    except (RuntimeError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return EXIT_ERROR

    root = a.root or Path("dpt-data/fake/sidecar" if a.fake else "dpt-data/sidecar")
    index = a.episode_index if a.episode_index is not None else next_episode_index(root)
    seconds = a.seconds if a.seconds is not None else (2.0 if a.fake else None)
    warmup = a.warmup if a.warmup is not None else (0.0 if a.fake else 2.0)  # real: est.
    writer = EpisodeWriter(
        root,
        index,
        cameras=cameras,
        ids=EpisodeIds(a.rig_id, a.calib_id, a.fk_model_id, a.envelope_id),
        store_color=not a.no_color,
        png_compression=a.png_compression,
        workers=a.workers,
        clock=clock,
        synthetic=a.fake,
        notes=(a.notes + (f" fake faults: {sorted(faults)}" if faults else "")).strip(),
    )

    def on_start(w: EpisodeWriter) -> None:
        if a.fake and isinstance(clock, FakeClock) and seconds:
            t = clock.now().mono_ns
            w.add_event(
                "fake_target_event",
                clock.sample_at(t + int(0.25 * seconds * 1e9)),
                clock.sample_at(t + int(0.75 * seconds * 1e9)),
                label="synthetic",
                note="fake event from python -m dpt.cli.record --fake",
            )

    print(f"recording {writer.name} under {root} ({'fake' if a.fake else 'hardware'}) ...")
    try:
        result, stats = record_episode(
            writer,
            devices,
            joints,
            clock=clock,
            duration_s=seconds,
            warmup_s=warmup,
            on_start=on_start,
            verify_decode=a.deep_verify,
        )
    except Exception as e:
        print(f"error: recording failed: {type(e).__name__}: {e}", file=sys.stderr)
        return EXIT_ERROR

    print(f"episode: {result.path}")
    print(f"frames: {stats.frames}  joints: {stats.joints}", end="")
    print(f"  warm-up discarded: {stats.discarded_warmup}")
    lines = result.checks.report.summary_lines()
    if a.quiet:
        lines = [x for x in lines if x.startswith("FAIL")]
    for line in lines:
        print(line)
    waits = result.manifest.get("writer", {}).get("encoder_waits", 0)
    if waits:
        print(f"warning: {waits} frames waited for the PNG encoder (see --no-color, --workers)")
    for line in result.integrity.summary_lines():
        print(line)
    for e in stats.errors:
        print(f"error during recording: {e}", file=sys.stderr)
    if not result.integrity.ok:
        return EXIT_INTEGRITY
    if stats.errors:
        return EXIT_ERROR
    return EXIT_OK if result.checks.report.passed else EXIT_CHECKS


if __name__ == "__main__":
    sys.exit(main())
