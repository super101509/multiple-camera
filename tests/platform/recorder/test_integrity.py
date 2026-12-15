"""The integrity checker re-verifies every episode against its manifest (README section 5)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pytest

from dpt.platform.recorder.integrity import verify_episode
from dpt.platform.recorder.manifest import file_sha256
from dpt.platform.recorder.pngio import encode_png
from tests.platform.recorder.helpers import write_episode


@pytest.fixture
def episode(tmp_path: Path) -> Path:
    res = write_episode(tmp_path, n_frames=8, n_joints=30).result
    assert res.integrity.ok
    return res.path


def _rehash(path: Path, rel: str) -> None:
    """Update the manifest entry of ``rel`` (what a careless edit-and-rehash would do)."""
    m = json.loads((path / "manifest.json").read_text())
    m["files"][rel] = {"sha256": file_sha256(path / rel), "bytes": (path / rel).stat().st_size}
    (path / "manifest.json").write_text(json.dumps(m, indent=2, sort_keys=True))


def test_clean_episode_verifies_including_decoding(episode: Path) -> None:
    rep = verify_episode(episode, decode_images=True)
    assert rep.ok and rep.hashes_ok and rep.flags_consistent, rep.summary_lines()


def test_a_single_changed_byte_in_a_png_is_caught(episode: Path) -> None:
    p = episode / "depth_wrist" / "000003.png"
    b = bytearray(p.read_bytes())
    b[len(b) // 2] ^= 0x01
    p.write_bytes(bytes(b))
    rep = verify_episode(episode)
    assert not rep.ok and rep.mismatched == ["depth_wrist/000003.png"]
    assert not rep.missing and not rep.extra


def test_a_modified_table_is_caught(episode: Path) -> None:
    p = episode / "joints.parquet"
    t = pq.read_table(p)
    t = t.set_column(1, "t_ns", pa.array([v + 1 for v in t.column("t_ns").to_pylist()]))
    pq.write_table(t, p)
    rep = verify_episode(episode)
    assert not rep.ok and rep.mismatched == ["joints.parquet"]


def test_missing_and_extra_files_are_caught(episode: Path) -> None:
    (episode / "color_global" / "000000.png").unlink()
    (episode / "notes.txt").write_text("not part of the episode")
    rep = verify_episode(episode)
    assert not rep.ok
    assert rep.missing == ["color_global/000000.png"] and rep.extra == ["notes.txt"]


def test_unreadable_manifest_is_caught(episode: Path) -> None:
    (episode / "manifest.json").write_text("{ not json")
    rep = verify_episode(episode)
    assert not rep.ok and not rep.manifest_ok


def test_rehashed_flag_tampering_is_caught_by_rerunning_the_checks(episode: Path) -> None:
    rel = "frames_wrist.parquet"
    t = pq.read_table(episode / rel)
    i = t.schema.get_field_index("flags")
    t = t.set_column(i, t.schema.field(i), pa.array([4] * t.num_rows, type=t.schema.field(i).type))
    pq.write_table(t, episode / rel)
    _rehash(episode, rel)
    rep = verify_episode(episode)
    assert rep.hashes_ok and rep.flags_consistent is False and not rep.ok
    assert any("stored flags differ" in p for p in rep.problems)


def test_decoding_catches_a_rehashed_8_bit_depth_png(episode: Path) -> None:
    rel = "depth_global/000001.png"
    p = episode / rel
    png, _ = encode_png(np.zeros((24, 32), np.uint8), "infrared")  # an 8-bit image
    p.unlink()
    p.write_bytes(png)
    _rehash(episode, rel)
    assert verify_episode(episode).ok  # hashes match and the tables are untouched
    rep = verify_episode(episode, decode_images=True)
    assert not rep.ok and any(rel in x for x in rep.problems)
