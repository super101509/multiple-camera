"""Write and read a sidecar episode (README section 5, Recording format; M0.7 lite)."""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
import pytest

from dpt.platform.capture.checks import FLAG_CLOCK_STEP, FLAG_NO_METADATA, TIMING_CRITICAL_MASK
from dpt.platform.capture.clock import FakeClock
from dpt.platform.capture.fake import FakeDevice, FakeFaults
from dpt.platform.recorder.episode import EpisodeWriter, RecorderError, next_episode_index
from dpt.platform.recorder.joints import FakeJointReader
from dpt.platform.recorder.manifest import MANIFEST_SCHEMA, file_sha256, list_episode_files
from dpt.platform.recorder.reader import read_episode
from tests.platform.capture.helpers import collect
from tests.platform.recorder.helpers import CODE, DEPTH_SCALE, IDS, write_episode


def test_episode_round_trip(tmp_path: Path) -> None:
    w = write_episode(tmp_path, n_frames=12, n_joints=40)
    res = w.result
    assert res.ok, res.checks.report.summary_lines() + res.integrity.summary_lines()
    assert res.path == tmp_path / "episode-000000" and res.path.is_dir()
    names = sorted(p.name for p in res.path.iterdir())
    assert names == [
        "color_global",
        "color_wrist",
        "depth_global",
        "depth_wrist",
        "events.parquet",
        "frames_global.parquet",
        "frames_wrist.parquet",
        "joints.parquet",
        "manifest.json",
    ]
    ep = read_episode(res.path)
    assert ep.cameras == ["global", "wrist"]
    for cam, frames in w.frames.items():
        t = ep.frames(cam)
        assert t.num_rows == len(frames) == 24
        assert t.column("t_ns").to_pylist() == [f.t_ns for f in frames]
        assert t.column("t_mono_ns").to_pylist() == [f.t_mono_ns for f in frames]
        assert t.column("frame_counter").to_pylist() == [f.frame_counter for f in frames]
        assert t.column("t_source").to_pylist() == ["device_mid_exposure"] * 24
        assert all(t.column("timing_ok").to_pylist())
        for row, f in enumerate(frames):
            assert f.data is not None
            if f.stream == "depth":
                raw = ep.depth_raw(cam, row)
                assert raw.dtype == np.uint16 and np.array_equal(raw, f.data)
                assert t.column("depth_scale_m")[row].as_py() == DEPTH_SCALE[cam]
                m = ep.depth_m(cam, row)
                ok = f.data > 0
                np.testing.assert_allclose(m[ok], f.data[ok] * DEPTH_SCALE[cam], rtol=1e-6)
            else:
                assert np.array_equal(ep.color(cam, row), f.data)
                assert t.column("depth_scale_m")[row].as_py() is None
        assert ep.device(cam).depth_scale_m == DEPTH_SCALE[cam]
        assert ep.metadata_support(cam).complete()
    t_ns, q = ep.q()
    assert q.shape == (40, 5)
    np.testing.assert_array_equal(q, np.stack([s.q for s in w.joints]))
    assert t_ns.tolist() == [s.t_ns for s in w.joints]
    jt = ep.joints()
    mid = (np.array(jt.column("t_request_ns")) + np.array(jt.column("t_response_ns"))) // 2
    assert np.array_equal(t_ns, mid)  # README section 5: sample time = midpoint
    assert jt.column("round_trip_ns").to_pylist() == [s.round_trip_ns for s in w.joints]
    ev = ep.events()
    assert ev.column("kind").to_pylist() == ["target_event"]
    assert ev.column("label").to_pylist() == ["fruit-1"]


def test_manifest_records_ids_code_devices_checks_and_hashes(tmp_path: Path) -> None:
    res = write_episode(tmp_path).result
    m = json.loads((res.path / "manifest.json").read_text())
    assert m["schema"] == MANIFEST_SCHEMA and m["synthetic"] is True
    assert (m["rig_id"], m["calibration_id"], m["fk_model_id"], m["envelope_id"]) == (
        IDS.rig_id,
        IDS.calibration_id,
        IDS.fk_model_id,
        IDS.envelope_id,
    )
    assert m["code"] == CODE
    assert m["devices"]["wrist"]["depth_scale_m"] == 1e-4
    assert m["devices"]["global"]["usb_descriptor"] == "3.2"
    assert m["checks"]["passed"] is True
    files = list_episode_files(res.path)
    assert "manifest.json" not in files and set(m["files"]) == set(files)
    for rel in ("frames_wrist.parquet", "depth_wrist/000000.png", "joints.parquet"):
        assert m["files"][rel]["sha256"] == file_sha256(res.path / rel)
    assert m["counts"]["frames"]["wrist"] == {"color": 12, "depth": 12}
    assert m["lerobot_copy"] is None  # WP1 builds the LeRobot copy (ADR-030)


def test_camera_only_episode_without_colour(tmp_path: Path) -> None:
    res = write_episode(tmp_path, with_joints=False, store_color=False).result
    assert res.ok
    assert not (res.path / "color_wrist").exists()
    ep = read_episode(res.path)
    t = ep.frames("wrist")
    files = t.column("file").to_pylist()
    streams = t.column("stream").to_pylist()
    assert all((f is None) == (s == "color") for f, s in zip(files, streams, strict=True))
    assert ep.joint_times() is None and ep.joints().num_rows == 0
    (rtt,) = res.checks.report.get("joint_round_trip_p99")
    assert rtt.passed is None


def test_faulty_episode_is_kept_with_flags(tmp_path: Path) -> None:
    w = write_episode(
        tmp_path,
        n_frames=60,
        n_joints=200,  # 2 s at 100 Hz: spans the step at 1.2 s
        faults={"wrist": FakeFaults(missing_metadata=frozenset({4}))},
        steps=((1_200_000_000, 3_000_000),),
    )
    res = w.result
    assert not res.checks.report.passed and res.integrity.ok and not res.ok
    failed = {r.name for r in res.checks.report.failed()}
    assert {"metadata", "clock_steps"} <= failed
    ep = read_episode(res.path)
    t = ep.frames("wrist")
    flags = np.array(t.column("flags").to_pylist())
    assert ((flags & FLAG_NO_METADATA) != 0).sum() == 2
    assert ((flags & FLAG_CLOCK_STEP) != 0).any()
    ok = np.array(t.column("timing_ok").to_pylist())
    assert np.array_equal(ok, (flags & TIMING_CRITICAL_MASK) == 0)
    assert ep.timing_critical("wrist").num_rows == int(ok.sum()) < t.num_rows
    assert ep.timing_critical("wrist", "depth").num_rows < 60
    joint_flags = np.array(ep.joints().column("flags").to_pylist())
    assert ((joint_flags & FLAG_CLOCK_STEP) != 0).any()
    assert not ep.metadata_support("wrist").complete()


def test_partial_folder_until_close_and_next_index(tmp_path: Path) -> None:
    assert next_episode_index(tmp_path) == 0
    clock = FakeClock()
    w = EpisodeWriter(tmp_path, 3, cameras=("wrist",), clock=clock, code=CODE)
    assert w.path.name == "episode-000003.partial" and w.path.is_dir()
    assert next_episode_index(tmp_path) == 4  # a partial episode keeps its index
    dev = FakeDevice("wrist", clock=clock.fork(), n_frames=2)
    dev.start()
    for f in dev.frames():
        w.add_frame(f)
    with pytest.raises(RecorderError, match="set_device"):
        w.close()
    assert (tmp_path / "episode-000003.partial").is_dir()  # left for inspection
    with pytest.raises(FileExistsError):
        EpisodeWriter(tmp_path, 3, cameras=("wrist",), code=CODE)


def test_abort_removes_an_empty_partial_folder(tmp_path: Path) -> None:
    w = EpisodeWriter(tmp_path, 0, code=CODE)
    w.abort()
    assert not w.path.exists() and next_episode_index(tmp_path) == 0
    with pytest.raises(RecorderError):
        w.add_event("x", FakeClock().now())


def test_writer_rejects_inconsistent_inputs(tmp_path: Path) -> None:
    clock = FakeClock()
    with pytest.raises(ValueError):
        EpisodeWriter(tmp_path, 0, cameras=("head",), code=CODE)
    w = EpisodeWriter(tmp_path, 1, cameras=("wrist",), clock=clock, code=CODE)
    dev = FakeDevice("global", clock=clock.fork(), n_frames=1)
    dev.start()
    with pytest.raises(ValueError):
        w.add_frame(next(dev.frames()))
    with pytest.raises(ValueError):
        w.set_device(dev.info())
    sample = FakeJointReader(clock=clock.fork()).read()
    with pytest.raises(ValueError):
        w.add_joint(type(sample)(sample.q[:3], None, 0, 1, 0, 1))
    with pytest.raises(ValueError):
        w.add_event("x", clock.sample_at(10), clock.sample_at(5))
    w.abort()


def test_joint_reader_without_samples_fails_the_episode(tmp_path: Path) -> None:
    clock = FakeClock()
    w = EpisodeWriter(tmp_path, 0, cameras=("wrist",), clock=clock, code=CODE)
    dev = FakeDevice("wrist", clock=clock.fork(), n_frames=3)
    dev.start()
    w.set_device(dev.info())
    for f in dev.frames():
        w.add_frame(f)
    w.set_joint_reader({"reader": "test"})
    res = w.close()
    (jp,) = res.checks.report.get("joints_present")
    assert jp.passed is False and not res.ok


def test_encoder_backlog_is_counted_in_the_manifest(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import dpt.platform.recorder.episode as episode_module

    real_encode = episode_module.encode_png

    def slow_encode(*args: object, **kwargs: object) -> tuple[bytes, str]:
        time.sleep(0.02)
        return real_encode(*args, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(episode_module, "encode_png", slow_encode)
    clock = FakeClock()
    w = EpisodeWriter(
        tmp_path, 0, cameras=("wrist",), clock=clock, code=CODE, workers=1, max_pending=1
    )
    dev = FakeDevice("wrist", clock=clock.fork(), n_frames=3)
    frames = collect(dev)
    w.set_device(dev.info())
    for f in frames:
        w.add_frame(f)
    res = w.close()
    assert res.manifest["writer"]["encoder_waits"] >= 1
    assert res.integrity.ok and len(list((res.path / "depth_wrist").iterdir())) == 3
