"""Post-episode integrity checker (README section 5, "Recording format").

"Integrity checks after every episode": sha256 for every file (verified against
``manifest.json``: no file missing, none modified, none unlisted), plus the capture checks of
:mod:`dpt.platform.capture.checks` re-run from the stored tables, with a consistency test of
the per-frame flags written at recording time. ``decode_images=True`` also decodes every PNG
and checks its type and size against the frame table. Usable on any copy of an episode (the
nightly backup is "verified against the episode sha256 manifests", README section 5).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from dpt.platform.capture.checks import CheckReport, run_episode_checks
from dpt.platform.capture.frame import DeviceInfo
from dpt.platform.recorder.manifest import (
    ManifestError,
    file_sha256,
    list_episode_files,
    load_manifest,
)
from dpt.platform.recorder.reader import Episode

__all__ = ["IntegrityReport", "verify_hashes", "verify_episode"]


@dataclass
class IntegrityReport:
    """Result of :func:`verify_episode`.

    ``ok`` means the files match the manifest and the stored flags match a re-run of the
    checks; whether the timing checks themselves passed is ``checks.passed`` (a recording can
    be intact yet fail them, in which case its frames are flagged, not discarded).
    """

    path: str
    manifest_ok: bool = True
    missing: list[str] = field(default_factory=list)
    extra: list[str] = field(default_factory=list)
    mismatched: list[str] = field(default_factory=list)
    problems: list[str] = field(default_factory=list)
    flags_consistent: bool | None = None
    checks: CheckReport | None = None

    @property
    def hashes_ok(self) -> bool:
        return self.manifest_ok and not (self.missing or self.extra or self.mismatched)

    @property
    def ok(self) -> bool:
        return self.hashes_ok and self.flags_consistent is not False and not self.problems

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "hashes_ok": self.hashes_ok,
            "manifest_ok": self.manifest_ok,
            "missing": self.missing,
            "extra": self.extra,
            "mismatched": self.mismatched,
            "problems": self.problems,
            "flags_consistent": self.flags_consistent,
            "checks_passed": None if self.checks is None else self.checks.passed,
        }

    def summary_lines(self) -> list[str]:
        out = [f"integrity {'OK' if self.ok else 'FAILED'}: {self.path}"]
        for label, items in (
            ("missing", self.missing),
            ("extra (not in manifest)", self.extra),
            ("sha256 mismatch", self.mismatched),
            ("problem", self.problems),
        ):
            out += [f"  {label}: {x}" for x in items]
        if self.flags_consistent is False:
            out.append("  stored per-frame flags differ from a re-run of the checks")
        return out


def verify_hashes(path: Path, manifest: dict[str, Any]) -> tuple[list[str], list[str], list[str]]:
    """``(missing, extra, mismatched)`` of the folder against the manifest's sha256 table."""
    listed: dict[str, Any] = manifest["files"]
    on_disk = set(list_episode_files(path))
    missing = sorted(set(listed) - on_disk)
    extra = sorted(on_disk - set(listed))
    mismatched = []
    for rel in sorted(set(listed) & on_disk):
        entry = listed[rel]
        size_ok = (path / rel).stat().st_size == entry.get("bytes")
        if not size_ok or file_sha256(path / rel) != entry.get("sha256"):
            mismatched.append(rel)
    return missing, extra, mismatched


def verify_episode(
    path: str | Path, *, recheck: bool = True, decode_images: bool = False
) -> IntegrityReport:
    """Verify an episode folder (see the module docstring)."""
    path = Path(path)
    rep = IntegrityReport(path=str(path))
    try:
        manifest = load_manifest(path)
    except ManifestError as e:
        rep.manifest_ok = False
        rep.problems.append(str(e))
        return rep
    rep.missing, rep.extra, rep.mismatched = verify_hashes(path, manifest)
    if not recheck or rep.missing:
        return rep
    try:
        ep = Episode(path)
        cameras = ep.cameras
        devices = {c: DeviceInfo.from_dict(manifest["devices"][c]) for c in cameras}
        frames = {c: ep.frame_columns(c) for c in cameras}
        joints = ep.joint_times()
        res = run_episode_checks(frames, devices, joints, **manifest.get("check_params", {}))
    except Exception as e:  # any read failure is an integrity problem
        rep.problems.append(f"cannot re-run the checks: {type(e).__name__}: {e}")
        return rep
    rep.checks = res.report
    consistent = True
    listed = manifest["files"]
    for c in cameras:
        t = ep.frames(c)
        stored = t.column("flags").to_numpy().astype(np.int32)
        if not np.array_equal(stored, res.frame_flags[c]):
            consistent = False
            rep.problems.append(f"frames_{c}: stored flags differ from re-run checks")
        ok_col = t.column("timing_ok").to_numpy(zero_copy_only=False)
        if not np.array_equal(ok_col, res.timing_ok(c)):
            consistent = False
            rep.problems.append(f"frames_{c}: stored timing_ok differs from re-run checks")
        files = t.column("file").to_pylist()
        unlisted = sorted({f for f in files if f is not None and f not in listed})
        rep.problems += [f"frames_{c} references {f}, absent from the manifest" for f in unlisted]
        if decode_images:
            rep.problems += _decode_all(ep, c)
    if joints is not None and res.joint_flags is not None:
        stored = ep.joints().column("flags").to_numpy().astype(np.int32)
        if not np.array_equal(stored, res.joint_flags):
            consistent = False
            rep.problems.append("joints: stored flags differ from re-run checks")
    rep.flags_consistent = consistent
    return rep


def _decode_all(ep: Episode, camera: str) -> list[str]:
    problems = []
    t = ep.frames(camera)
    streams = t.column("stream").to_pylist()
    files = t.column("file").to_pylist()
    widths = t.column("width").to_pylist()
    heights = t.column("height").to_pylist()
    for row, (s, f, w, h) in enumerate(zip(streams, files, widths, heights, strict=True)):
        if f is None:
            continue
        try:
            img = ep.image(camera, row)
        except (OSError, ValueError) as e:
            problems.append(f"{f}: {e}")
            continue
        if img.shape[:2] != (h, w):
            problems.append(f"{f}: image {img.shape[1]}x{img.shape[0]} but table says {w}x{h}")
        if s == "depth" and img.dtype != np.uint16:
            problems.append(f"{f}: depth PNG is {img.dtype}, expected uint16")
    return problems
