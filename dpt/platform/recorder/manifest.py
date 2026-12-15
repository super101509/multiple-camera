"""``manifest.json`` of a sidecar episode: IDs, code commit, devices, checks and sha256 sums.

README section 5, "Recording format": one folder per episode with "``manifest.json`` with rig,
calibration, FK-model and envelope IDs, code commit and sha256 sums"; "sha256 for every file";
the nightly backup copy is "verified against the episode sha256 manifests". IDs not yet
available (before the G0 day 5-7 calibration, for example) are stored as null. The code commit
is read with read-only git (``rev-parse``; ``status`` with ``--no-optional-locks``); host
information is limited to OS and kernel (no host or user names: the repository is public).
"""

from __future__ import annotations

import hashlib
import json
import platform
import subprocess
from collections.abc import Iterable, Mapping
from importlib import metadata as importlib_metadata
from pathlib import Path
from typing import Any

import dpt
from dpt.platform.so101 import file_sha256

__all__ = [
    "MANIFEST_NAME",
    "MANIFEST_SCHEMA",
    "MANIFEST_SCHEMA_VERSION",
    "REPO_ROOT",
    "ManifestError",
    "episode_dir_name",
    "code_version",
    "software_versions",
    "host_info",
    "list_episode_files",
    "hash_files",
    "write_manifest",
    "load_manifest",
    "sha256_bytes",
    "file_sha256",
]

MANIFEST_NAME = "manifest.json"
MANIFEST_SCHEMA = "dpt.sidecar.episode"
MANIFEST_SCHEMA_VERSION = 1
REPO_ROOT = Path(__file__).resolve().parents[3]


class ManifestError(ValueError):
    """``manifest.json`` is missing, unreadable or of an unknown schema."""


def episode_dir_name(index: int) -> str:
    """Folder name of an episode, ``episode-000000`` (README section 7 release layout)."""
    if index < 0:
        raise ValueError("episode index must be >= 0")
    return f"episode-{index:06d}"


def _git(args: list[str], cwd: Path) -> str | None:
    try:
        out = subprocess.run(
            ["git", *args], cwd=cwd, capture_output=True, text=True, timeout=10, check=False
        )
    except (OSError, subprocess.SubprocessError):
        return None
    return out.stdout if out.returncode == 0 else None


def code_version(repo_root: Path = REPO_ROOT) -> dict[str, Any]:
    """Commit of the code that recorded the episode and whether tracked files were modified."""
    commit = _git(["rev-parse", "HEAD"], repo_root)
    status = _git(
        ["--no-optional-locks", "status", "--porcelain", "--untracked-files=no"], repo_root
    )
    return {
        "commit": commit.strip() if commit else None,
        "dirty": None if status is None else bool(status.strip()),
        "package_version": dpt.__version__,
    }


def software_versions() -> dict[str, str | None]:
    """Versions of the libraries that shape the files (no SDK is imported for this)."""
    out: dict[str, str | None] = {"python": platform.python_version()}
    for dist in ("numpy", "pyarrow", "opencv-contrib-python-headless", "pyrealsense2"):
        try:
            out[dist] = importlib_metadata.version(dist)
        except importlib_metadata.PackageNotFoundError:
            out[dist] = None
    orbbec = None
    for dist in ("pyorbbecsdk2", "pyorbbecsdk"):
        try:
            orbbec = importlib_metadata.version(dist)
            break
        except importlib_metadata.PackageNotFoundError:
            continue
    out["pyorbbecsdk2"] = orbbec
    return out


def host_info() -> dict[str, str]:
    """OS and kernel (README section 5: metadata support depends on the kernel)."""
    return {
        "system": platform.system(),
        "kernel": platform.release(),
        "machine": platform.machine(),
    }


def list_episode_files(path: Path) -> list[str]:
    """Every file of an episode folder except the manifest, as sorted POSIX relative paths."""
    out = []
    for p in path.rglob("*"):
        if p.is_file():
            rel = p.relative_to(path).as_posix()
            if rel != MANIFEST_NAME:
                out.append(rel)
    return sorted(out)


def sha256_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def hash_files(path: Path, rel_paths: Iterable[str]) -> dict[str, dict[str, Any]]:
    """``{rel: {"sha256": hex, "bytes": size}}`` read from disk."""
    return {
        rel: {"sha256": file_sha256(path / rel), "bytes": (path / rel).stat().st_size}
        for rel in rel_paths
    }


def write_manifest(path: Path, manifest: Mapping[str, Any]) -> None:
    """Write ``manifest.json`` (sorted keys, two-space indent, trailing newline)."""
    text = json.dumps(manifest, indent=2, sort_keys=True, allow_nan=False) + "\n"
    with open(path / MANIFEST_NAME, "x", encoding="utf-8") as f:
        f.write(text)


def load_manifest(path: Path) -> dict[str, Any]:
    """Read and minimally validate ``manifest.json`` of an episode folder."""
    p = Path(path) / MANIFEST_NAME
    try:
        m = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as e:
        raise ManifestError(f"{p}: {e}") from e
    if not isinstance(m, dict) or m.get("schema") != MANIFEST_SCHEMA:
        raise ManifestError(f"{p}: not a {MANIFEST_SCHEMA} manifest")
    if int(m.get("schema_version", -1)) != MANIFEST_SCHEMA_VERSION:
        raise ManifestError(f"{p}: unsupported schema_version {m.get('schema_version')}")
    if not isinstance(m.get("files"), dict):
        raise ManifestError(f"{p}: no 'files' table")
    return m
