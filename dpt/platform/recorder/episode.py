"""Sidecar episode writer (README section 5, "Recording format"; M0.7 lite, WP0.6; ADR-030/031).

One folder per episode under the sidecar root (``dpt-data/sidecar/episode-000000/``)::

    manifest.json           rig, calibration, FK-model and envelope IDs, code commit, devices,
                            check results and the sha256 of every other file
    joints.parquet          full-rate joints with request and response times (t_ns = midpoint)
    frames_global.parquet   one row per G frame: device and host timestamps, metadata, flags
    frames_wrist.parquet    the same for W
    depth_global/ depth_wrist/   16-bit PNG, raw device units (with depth_scale_m per row)
    color_global/ color_wrist/   8-bit RGB PNG (see below)
    events.parquet          target events and other time windows

Colour PNGs are among the sidecars of README section 5 ("Recording format": colour frames as
lossless PNG); whether G colour is kept at full resolution is decided on G0 day 5 from the
measured encode rate. ``store_color=False`` (``--no-color`` in :mod:`dpt.cli.record`) turns
them off. The LeRobot copy (MP4) and ``sequences.csv`` are out of scope here (WP1).

The writer works in ``episode-NNNNNN.partial/`` and renames it after the manifest is written,
so an interrupted recording is never mistaken for a complete one. :meth:`EpisodeWriter.close`
runs the capture checks, writes per-frame ``flags`` and ``timing_ok``, writes the manifest and
then runs the integrity checker on the final folder.
"""

from __future__ import annotations

import dataclasses
import json
import os
import shutil
import threading
from collections.abc import Mapping, Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from dpt.platform.capture.checks import (
    CLOCK_STEP_THRESHOLD_NS,
    COUNTER_GAP_MAX_FRACTION,
    FLAG_NAMES,
    JOINT_RTT_P99_MAX_NS,
    TIMING_CRITICAL_MASK,
    CheckResult,
    EpisodeChecks,
    FrameColumns,
    JointTimes,
    run_episode_checks,
)
from dpt.platform.capture.clock import Clock, ClockSample, SystemClock
from dpt.platform.capture.frame import (
    CAMERAS,
    METADATA_KEYS,
    DeviceInfo,
    Frame,
    MetadataSupport,
    MetadataTally,
)
from dpt.platform.recorder.integrity import IntegrityReport, verify_episode
from dpt.platform.recorder.joints import JointSample
from dpt.platform.recorder.manifest import (
    MANIFEST_SCHEMA,
    MANIFEST_SCHEMA_VERSION,
    code_version,
    episode_dir_name,
    hash_files,
    host_info,
    software_versions,
    write_manifest,
)
from dpt.platform.recorder.pngio import encode_png, write_png_bytes
from dpt.platform.recorder.reader import EVENTS_FILE, JOINTS_FILE, frames_file
from dpt.platform.recorder.schema import EVENTS_SCHEMA, FRAMES_SCHEMA, joints_schema
from dpt.platform.so101 import ARM_JOINTS

__all__ = [
    "EpisodeIds",
    "EpisodeResult",
    "RecorderError",
    "EpisodeWriter",
    "next_episode_index",
    "image_dir",
]


class RecorderError(RuntimeError):
    """Writing an episode failed; the ``.partial`` folder is left for inspection."""


@dataclass(frozen=True)
class EpisodeIds:
    """IDs the manifest records (README section 5); None until the artefact exists."""

    rig_id: str | None = None
    calibration_id: str | None = None
    fk_model_id: str | None = None
    envelope_id: str | None = None

    def to_dict(self) -> dict[str, str | None]:
        return dataclasses.asdict(self)


@dataclass
class EpisodeResult:
    """What :meth:`EpisodeWriter.close` returns."""

    path: Path
    manifest: dict[str, Any]
    checks: EpisodeChecks
    integrity: IntegrityReport

    @property
    def ok(self) -> bool:
        """Files intact and every gating capture check passed."""
        return self.integrity.ok and self.checks.report.passed


def image_dir(stream: str, camera: str) -> str:
    """Image folder of a stream: ``depth_wrist``, ``color_global``, ..."""
    return f"{stream}_{camera}"


def next_episode_index(root: str | Path) -> int:
    """1 + the largest episode index under ``root`` (complete or ``.partial``), else 0."""
    root = Path(root)
    best = -1
    if root.is_dir():
        for p in root.iterdir():
            name = p.name.removesuffix(".partial")
            if name.startswith("episode-") and name[8:].isdigit():
                best = max(best, int(name[8:]))
    return best + 1


def _nullable(values: Sequence[int | None]) -> pa.Array:
    return pa.array(values, type=pa.int64())


class EpisodeWriter:
    """Writes one sidecar episode (see the module docstring).

    Args:
        root: sidecar root (README: ``dpt-data/sidecar``); created if needed.
        episode_index: index of the folder ``episode-NNNNNN`` (must not exist yet).
        cameras: camera roles recorded in this episode; each gets a frames table.
        ids: rig, calibration, FK-model and envelope IDs.
        store_color: write colour (and infrared) PNGs; depth PNGs are always written.
        png_compression: zlib level of the PNGs (1: fast).
        workers, max_pending: PNG encoder threads and the bound on queued images (a full
            queue blocks :meth:`add_frame`, which shows up as device-side frame drops).
        clock: clock for the episode's open and close stamps.
        code: code version dict (default: :func:`~dpt.platform.recorder.manifest.code_version`).
        synthetic: True when the data come from fake devices (recorded in the manifest).
        notes: free text for the manifest (no personal data).
        check_params: overrides of the check thresholds (all README defaults otherwise).
    """

    def __init__(
        self,
        root: str | Path,
        episode_index: int,
        *,
        cameras: Sequence[str] = CAMERAS,
        ids: EpisodeIds | None = None,
        store_color: bool = True,
        png_compression: int = 1,
        workers: int = 4,
        max_pending: int = 64,
        clock: Clock | None = None,
        code: Mapping[str, Any] | None = None,
        synthetic: bool = False,
        notes: str = "",
        check_params: Mapping[str, Any] | None = None,
    ) -> None:
        unknown = [c for c in cameras if c not in CAMERAS]
        if unknown or not cameras:
            raise ValueError(f"cameras must be a non-empty subset of {CAMERAS}, got {cameras}")
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.index = int(episode_index)
        self.name = episode_dir_name(self.index)
        self.final_path = self.root / self.name
        self.path = self.root / f"{self.name}.partial"
        if self.final_path.exists() or self.path.exists():
            raise FileExistsError(f"episode {self.name} already exists under {self.root}")
        self.path.mkdir()
        self.cameras = tuple(cameras)
        self.ids = ids if ids is not None else EpisodeIds()
        self.store_color = bool(store_color)
        self.png_compression = int(png_compression)
        self.clock = clock if clock is not None else SystemClock()
        self.code = dict(code) if code is not None else code_version()
        self.synthetic = bool(synthetic)
        self.notes = notes
        self.check_params: dict[str, Any] = {
            "clock_step_threshold_ns": CLOCK_STEP_THRESHOLD_NS,
            "counter_gap_max_fraction": COUNTER_GAP_MAX_FRACTION,
            "joint_rtt_p99_max_ns": JOINT_RTT_P99_MAX_NS,
            "clock_settle_ns": None,
        }
        self.check_params.update(check_params or {})
        self._frames: dict[str, list[Frame]] = {c: [] for c in self.cameras}
        self._files: dict[str, list[str | None]] = {c: [] for c in self.cameras}
        self._stream_seq: dict[str, list[int]] = {c: [] for c in self.cameras}
        self._next_seq: dict[tuple[str, str], int] = {}
        self._joints: list[JointSample] = []
        self._joint_names: tuple[str, ...] = ARM_JOINTS
        self._joint_reader: dict[str, Any] | None = None
        self._events: list[tuple[int, str, ClockSample, ClockSample, str, str]] = []
        self._devices: dict[str, DeviceInfo] = {}
        self._errors: list[str] = []
        self._png_hashes: dict[str, tuple[str, int]] = {}
        self._made_dirs: set[str] = set()
        self._pool = ThreadPoolExecutor(max_workers=max(1, int(workers)))
        self._pending = threading.BoundedSemaphore(max(1, int(max_pending)))
        self._encoder_waits = 0
        self.workers = max(1, int(workers))
        self.max_pending = max(1, int(max_pending))
        self._futures: list[Future[None]] = []
        self._lock = threading.Lock()
        self._closed = False
        self.t_open = self.clock.now()

    # -- inputs ----------------------------------------------------------------------------
    def set_device(self, info: DeviceInfo) -> None:
        """Record a camera's :class:`DeviceInfo` (call after the device started; calling it
        again replaces it). The manifest's metadata support is tallied from the recorded
        frames over the device's ``required_metadata``."""
        if info.camera not in self.cameras:
            raise ValueError(f"camera {info.camera!r} is not part of this episode")
        self._devices[info.camera] = info

    def set_joint_reader(
        self, description: Mapping[str, Any], joint_names: Sequence[str] = ARM_JOINTS
    ) -> None:
        """Declare the joint reader (its ``describe()`` output); without one the episode is
        camera-only and the joint checks do not apply."""
        self._joint_reader = dict(description)
        self._joint_names = tuple(joint_names)

    def add_error(self, message: str) -> None:
        """Note a recording error (device timeout, ...) in the manifest."""
        with self._lock:
            self._errors.append(str(message))

    def add_frame(self, frame: Frame) -> None:
        """Queue a frame: its row now, its PNG on the encoder threads."""
        self._check_open()
        cam = frame.camera
        if cam not in self.cameras:
            raise ValueError(f"camera {cam!r} is not part of this episode")
        store = frame.data is not None and (frame.stream == "depth" or self.store_color)
        with self._lock:
            key = (cam, frame.stream)
            seq = self._next_seq.get(key, 0)
            self._next_seq[key] = seq + 1
            rel = f"{image_dir(frame.stream, cam)}/{seq:06d}.png" if store else None
            self._frames[cam].append(dataclasses.replace(frame, data=None))
            self._files[cam].append(rel)
            self._stream_seq[cam].append(seq)
            if rel is not None and rel.split("/")[0] not in self._made_dirs:
                (self.path / rel.split("/")[0]).mkdir(exist_ok=True)
                self._made_dirs.add(rel.split("/")[0])
        if rel is not None:
            assert frame.data is not None
            if not self._pending.acquire(blocking=False):  # encoder backlog full: wait
                with self._lock:
                    self._encoder_waits += 1
                self._pending.acquire()
            fut = self._pool.submit(self._write_image, rel, frame.data, frame.stream)
            fut.add_done_callback(lambda _f: self._pending.release())
            with self._lock:
                self._futures.append(fut)

    def add_joint(self, sample: JointSample) -> None:
        self._check_open()
        if sample.q.shape != (len(self._joint_names),):
            raise ValueError(f"q must have shape ({len(self._joint_names)},), got {sample.q.shape}")
        with self._lock:
            self._joints.append(sample)

    def add_event(
        self,
        kind: str,
        t_start: ClockSample,
        t_end: ClockSample | None = None,
        *,
        label: str = "",
        note: str = "",
    ) -> int:
        """Add a time window to ``events.parquet`` (a target event, an approach, ...)."""
        self._check_open()
        end = t_start if t_end is None else t_end
        if end.mono_ns < t_start.mono_ns:
            raise ValueError("event ends before it starts")
        with self._lock:
            eid = len(self._events)
            self._events.append((eid, kind, t_start, end, label, note))
        return eid

    # -- output ----------------------------------------------------------------------------
    def close(self, *, verify_decode: bool = False) -> EpisodeResult:
        """Finish the episode: tables, checks, manifest, rename, integrity check."""
        self._check_open()
        self._closed = True
        self._pool.shutdown(wait=True)
        errors = [f.exception() for f in self._futures if f.exception() is not None]
        if errors:
            raise RecorderError(f"{len(errors)} image writes failed; first: {errors[0]!r}")
        t_close = self.clock.now()

        missing_dev = [c for c in self.cameras if c not in self._devices]
        if missing_dev:
            raise RecorderError(f"no DeviceInfo for camera(s) {missing_dev}: call set_device()")
        cols = {c: FrameColumns.from_frames(self._frames[c]) for c in self.cameras}
        jt = self._joint_times()
        checks = run_episode_checks(cols, self._devices, jt, **self.check_params)
        if self._joint_reader is not None and not self._joints:
            checks.report.results.append(
                CheckResult("joints_present", False, "joints", 0, "> 0", "reader gave no sample")
            )
        for c in self.cameras:
            self._write_frames(c, checks)
        self._write_joints(checks)
        self._write_events()

        rel_files = [f"{frames_file(c)}" for c in self.cameras] + [JOINTS_FILE, EVENTS_FILE]
        files = hash_files(self.path, rel_files)
        for rel, (sha, size) in sorted(self._png_hashes.items()):
            files[rel] = {"sha256": sha, "bytes": size}
        manifest = self._manifest(checks, files, t_close)
        write_manifest(self.path, manifest)
        os.rename(self.path, self.final_path)
        integrity = verify_episode(self.final_path, decode_images=verify_decode)
        return EpisodeResult(self.final_path, manifest, checks, integrity)

    def abort(self) -> None:
        """Stop without finishing. A ``.partial`` folder that holds files stays for
        inspection; an empty one (nothing was recorded, e.g. a device failed to start) is
        removed so it does not use up an episode index."""
        if not self._closed:
            self._closed = True
            self._pool.shutdown(wait=True)
            if self.path.is_dir() and not any(p.is_file() for p in self.path.rglob("*")):
                shutil.rmtree(self.path)

    def __enter__(self) -> EpisodeWriter:
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        if exc_type is not None:
            self.abort()
        elif not self._closed:
            self.close()

    # -- internals -------------------------------------------------------------------------
    def _check_open(self) -> None:
        if self._closed:
            raise RecorderError("episode writer is closed")

    def _write_image(self, rel: str, data: np.ndarray, kind: str) -> None:
        png, sha = encode_png(data, kind, self.png_compression)
        write_png_bytes(self.path / rel, png)
        with self._lock:
            self._png_hashes[rel] = (sha, len(png))

    def _joint_times(self) -> JointTimes | None:
        if self._joint_reader is None:
            return None
        j = self._joints
        return JointTimes(
            np.array([s.t_request_ns for s in j], dtype=np.int64),
            np.array([s.t_response_ns for s in j], dtype=np.int64),
            np.array([s.t_request_mono_ns for s in j], dtype=np.int64),
            np.array([s.t_response_mono_ns for s in j], dtype=np.int64),
        )

    def _write_frames(self, camera: str, checks: EpisodeChecks) -> None:
        fr = self._frames[camera]
        flags = checks.frame_flags[camera]
        ok = (flags & TIMING_CRITICAL_MASK) == 0
        cols: dict[str, Any] = {
            "seq": pa.array(np.arange(len(fr), dtype=np.int64)),
            "stream": pa.array([f.stream for f in fr], type=pa.string()),
            "stream_seq": pa.array(self._stream_seq[camera], type=pa.int64()),
            "t_ns": pa.array([f.t_ns for f in fr], type=pa.int64()),
            "t_mono_ns": pa.array([f.t_mono_ns for f in fr], type=pa.int64()),
            "t_source": pa.array([f.t_source for f in fr], type=pa.string()),
            "t_device_mid_ns": _nullable([f.t_device_mid_ns for f in fr]),
            "mid_exposure_method": pa.array([f.mid_exposure_method for f in fr], pa.string()),
            "t_sdk_ns": _nullable([f.t_sdk_ns for f in fr]),
            "timestamp_domain": pa.array([f.timestamp_domain for f in fr], type=pa.string()),
            "frame_counter": _nullable([f.frame_counter for f in fr]),
            "frame_timestamp_us": _nullable([f.frame_timestamp_us for f in fr]),
            "sensor_timestamp_us": _nullable([f.sensor_timestamp_us for f in fr]),
            "actual_exposure_us": _nullable([f.actual_exposure_us for f in fr]),
            "t_arrival_ns": pa.array([f.t_arrival_ns for f in fr], type=pa.int64()),
            "t_arrival_mono_ns": pa.array([f.t_arrival_mono_ns for f in fr], type=pa.int64()),
            "depth_scale_m": pa.array([f.depth_scale_m for f in fr], type=pa.float64()),
            "width": pa.array([f.width for f in fr], type=pa.int32()),
            "height": pa.array([f.height for f in fr], type=pa.int32()),
            "file": pa.array(self._files[camera], type=pa.string()),
            "metadata_missing": pa.array(
                [list(f.metadata_missing) for f in fr], type=pa.list_(pa.string())
            ),
            "extra_metadata": pa.array(
                [json.dumps(dict(f.extra_metadata), sort_keys=True) for f in fr], pa.string()
            ),
            "flags": pa.array(flags.astype(np.int32), type=pa.int32()),
            "timing_ok": pa.array(ok, type=pa.bool_()),
        }
        table = pa.Table.from_pydict(cols, schema=FRAMES_SCHEMA)
        pq.write_table(table, self.path / frames_file(camera), compression="zstd")

    def _write_joints(self, checks: EpisodeChecks) -> None:
        j = self._joints
        schema = joints_schema(self._joint_names)
        flags = (
            checks.joint_flags
            if checks.joint_flags is not None
            else np.zeros(len(j), dtype=np.int32)
        )
        q = np.array([s.q for s in j], dtype=np.float64).reshape(len(j), len(self._joint_names))
        cols: dict[str, Any] = {
            "seq": np.arange(len(j), dtype=np.int64),
            "t_ns": np.array([s.t_ns for s in j], dtype=np.int64),
            "t_mono_ns": np.array([s.t_mono_ns for s in j], dtype=np.int64),
            "t_request_ns": np.array([s.t_request_ns for s in j], dtype=np.int64),
            "t_response_ns": np.array([s.t_response_ns for s in j], dtype=np.int64),
            "t_request_mono_ns": np.array([s.t_request_mono_ns for s in j], dtype=np.int64),
            "t_response_mono_ns": np.array([s.t_response_mono_ns for s in j], dtype=np.int64),
            "round_trip_ns": np.array([s.round_trip_ns for s in j], dtype=np.int64),
        }
        for k, n in enumerate(self._joint_names):
            cols[f"q_{n}"] = q[:, k]
        cols["gripper"] = pa.array([s.gripper for s in j], type=pa.float64())
        cols["flags"] = flags.astype(np.int32)
        cols["timing_ok"] = (flags & TIMING_CRITICAL_MASK) == 0
        table = pa.Table.from_pydict(cols, schema=schema)
        pq.write_table(table, self.path / JOINTS_FILE, compression="zstd")

    def _write_events(self) -> None:
        ev = self._events
        cols = {
            "event_id": [e[0] for e in ev],
            "kind": [e[1] for e in ev],
            "t_start_ns": [e[2].realtime_ns for e in ev],
            "t_end_ns": [e[3].realtime_ns for e in ev],
            "t_start_mono_ns": [e[2].mono_ns for e in ev],
            "t_end_mono_ns": [e[3].mono_ns for e in ev],
            "label": [e[4] for e in ev],
            "note": [e[5] for e in ev],
        }
        table = pa.Table.from_pydict(cols, schema=EVENTS_SCHEMA)
        pq.write_table(table, self.path / EVENTS_FILE, compression="zstd")

    def _metadata_support(self, camera: str) -> MetadataSupport:
        """Share of recorded frames carrying each required metadata key (README section 5)."""
        keys = self._devices[camera].required_metadata or METADATA_KEYS
        tally = MetadataTally(keys)
        for f in self._frames[camera]:
            tally.update(f)
        return tally.report()

    def _manifest(
        self, checks: EpisodeChecks, files: dict[str, dict[str, Any]], t_close: ClockSample
    ) -> dict[str, Any]:
        counts: dict[str, dict[str, int]] = {}
        for c, fr in self._frames.items():
            kinds, n = np.unique([f.stream for f in fr], return_counts=True)
            counts[c] = {str(k): int(v) for k, v in zip(kinds, n, strict=True)}
        return {
            "schema": MANIFEST_SCHEMA,
            "schema_version": MANIFEST_SCHEMA_VERSION,
            "episode_index": self.index,
            "episode": self.name,
            "created_utc": datetime.now(UTC).isoformat(timespec="seconds"),
            "synthetic": self.synthetic,
            "notes": self.notes,
            "t_open_ns": self.t_open.realtime_ns,
            "t_open_mono_ns": self.t_open.mono_ns,
            "t_close_ns": t_close.realtime_ns,
            "t_close_mono_ns": t_close.mono_ns,
            **self.ids.to_dict(),
            "code": self.code,
            "software": software_versions(),
            "host": host_info(),
            "cameras": list(self.cameras),
            "devices": {c: self._devices[c].to_dict() for c in self.cameras},
            "metadata_support": {c: self._metadata_support(c).to_dict() for c in self.cameras},
            "joints": {
                "reader": self._joint_reader,
                "joint_names": list(self._joint_names),
                "units": "rad (URDF)",
                "n_samples": len(self._joints),
            },
            "counts": {"frames": counts, "events": len(self._events)},
            "store_color": self.store_color,
            "writer": {
                "png_compression": self.png_compression,
                "workers": self.workers,
                "max_pending": self.max_pending,
                "encoder_waits": self._encoder_waits,
                "encoder_waits_note": "frames that waited for a free PNG encoder slot; > 0 "
                "means encoding fell behind the cameras (see counter_gaps for drops)",
            },
            "lerobot_copy": None,
            "lerobot_copy_note": "built offline in WP1 (ADR-030); not produced by this recorder",
            "conventions": {
                "time": "int64 ns; t_ns on host CLOCK_REALTIME, t_mono_ns on CLOCK_MONOTONIC; "
                "frames at mid-exposure (README section 4)",
                "depth": "16-bit PNG raw device units; metres = raw * depth_scale_m; 0 = no "
                "depth (ADR-031)",
                "color": "8-bit RGB PNG",
                "joints": "URDF radians; t_ns = midpoint of request and response",
            },
            "check_params": self.check_params,
            "checks": checks.report.to_dict(),
            "clock_steps": [s.to_dict() for s in checks.clock_steps],
            "flag_names": {str(k): v for k, v in FLAG_NAMES.items()},
            "timing_critical_mask": TIMING_CRITICAL_MASK,
            "errors": list(self._errors),
            "files": files,
        }
