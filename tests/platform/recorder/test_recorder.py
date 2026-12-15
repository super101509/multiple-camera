"""Threaded recording from fake sources and the ``python -m dpt.cli.record`` entry point."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import pytest

from dpt.cli import record as cli
from dpt.platform.capture.clock import FakeClock
from dpt.platform.capture.fake import FakeDevice, FakeFaults
from dpt.platform.capture.frame import Frame
from dpt.platform.recorder.episode import EpisodeWriter
from dpt.platform.recorder.joints import FakeJointReader
from dpt.platform.recorder.reader import read_episode
from dpt.platform.recorder.recorder import record_episode
from tests.platform.recorder.helpers import CODE, STREAMS


def _sources(clock: FakeClock, n_frames: int = 20, faults: FakeFaults | None = None) -> dict:
    return {
        cam: FakeDevice(
            cam, streams=STREAMS, clock=clock.fork(), n_frames=n_frames, faults=faults, seed=i
        )
        for i, cam in enumerate(("global", "wrist"))
    }


def test_record_episode_from_fake_sources(tmp_path: Path) -> None:
    clock = FakeClock()
    writer = EpisodeWriter(tmp_path, 0, clock=clock.fork(), code=CODE, synthetic=True)
    joints = FakeJointReader(clock=clock.fork(), n_samples=60)
    events: list[int] = []

    def on_start(w: EpisodeWriter) -> None:
        events.append(w.add_event("start", clock.now()))

    res, stats = record_episode(
        writer, _sources(clock), joints, clock=clock.fork(), on_start=on_start
    )
    assert res.ok, res.checks.report.summary_lines()
    assert stats.frames == {"global": 40, "wrist": 40} and stats.joints == 60
    assert stats.errors == [] and stats.discarded_warmup == 0 and events == [0]
    ep = read_episode(res.path)
    assert ep.frames("wrist").num_rows == 40 and ep.joints().num_rows == 60
    assert ep.manifest["metadata_support"]["wrist"]["frames"] == {"color": 20, "depth": 20}


def test_warmup_discards_early_samples(tmp_path: Path) -> None:
    clock = FakeClock()
    writer = EpisodeWriter(tmp_path, 0, clock=clock.fork(), code=CODE)
    res, stats = record_episode(
        writer, _sources(clock, n_frames=30), None, clock=clock.fork(), warmup_s=0.5
    )
    kept = read_episode(res.path).frames("global")
    t0 = FakeClock.SIM_MONO0_NS
    assert min(kept.column("t_arrival_mono_ns").to_pylist()) >= t0 + 500_000_000
    assert stats.discarded_warmup == 2 * 60 - sum(stats.frames.values())
    assert 0 < stats.discarded_warmup < 2 * 60


class _Broken(FakeDevice):
    """Fails after a few frames (a camera that stops delivering)."""

    def frames(self) -> Iterator[Frame]:
        for i, f in enumerate(super().frames()):
            if i == 6:
                raise TimeoutError("no frame for 5 s (test)")
            yield f


def test_a_failing_source_ends_the_recording_and_is_logged(tmp_path: Path) -> None:
    clock = FakeClock()
    devices = {"wrist": _Broken("wrist", streams=STREAMS, clock=clock.fork(), n_frames=50)}
    writer = EpisodeWriter(tmp_path, 0, cameras=("wrist",), clock=clock.fork(), code=CODE)
    res, stats = record_episode(writer, devices, None, clock=clock.fork())
    assert stats.errors and "TimeoutError" in stats.errors[0]
    assert res.manifest["errors"] == stats.errors
    assert res.integrity.ok and stats.frames["wrist"] == 6


class _NoStart(FakeDevice):
    def start(self) -> None:
        raise RuntimeError("no RealSense device connected (test)")


def test_a_source_that_cannot_start_aborts_cleanly(tmp_path: Path) -> None:
    clock = FakeClock()
    devices = {
        "global": FakeDevice("global", clock=clock.fork(), n_frames=5),
        "wrist": _NoStart("wrist", clock=clock.fork(), n_frames=5),
    }
    writer = EpisodeWriter(tmp_path, 0, clock=clock.fork(), code=CODE)
    with pytest.raises(RuntimeError, match="no RealSense"):
        record_episode(writer, devices, None, clock=clock.fork())
    assert list(tmp_path.iterdir()) == []  # nothing recorded, nothing left behind
    assert devices["global"]._stop.is_set()  # the device that did start was stopped


def test_cli_fake_episode(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    root = tmp_path / "sidecar"
    code = cli.main(["--fake", "--root", str(root), "--seconds", "0.4", "--cameras", "wrist"])
    out = capsys.readouterr().out
    assert code == cli.EXIT_OK, out
    assert "integrity OK" in out
    ep = read_episode(root / "episode-000000")
    assert ep.manifest["synthetic"] is True and ep.cameras == ["wrist"]
    assert ep.frames("wrist").num_rows > 0 and ep.joints().num_rows > 0
    assert ep.events().column("kind").to_pylist() == ["fake_target_event"]


def test_cli_fake_faults_fail_the_checks(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = tmp_path / "sidecar"
    args = ["--fake", "--root", str(root), "--seconds", "0.4", "--no-color", "--quiet"]
    code = cli.main([*args, "--fake-faults", "usb2,missing_metadata"])
    out = capsys.readouterr().out
    assert code == cli.EXIT_CHECKS
    assert "FAIL usb3[wrist]" in out and "FAIL metadata[wrist/color]" in out
    assert "PASS" not in out  # --quiet prints failures only
    assert (root / "episode-000000").is_dir()


@pytest.mark.parametrize(
    "argv",
    [
        ["--fake", "--joints", "lerobot"],
        ["--fake-faults", "drops"],
        ["--fake", "--fake-faults", "meteor"],
        ["--fake", "--cameras", "head"],
        ["--joints", "fake"],
    ],
)
def test_cli_rejects_unsupported_options(tmp_path: Path, argv: list[str]) -> None:
    assert cli.main([*argv, "--root", str(tmp_path)]) == cli.EXIT_ERROR
    assert list(tmp_path.iterdir()) == []


class _FailingWriter(EpisodeWriter):
    """Fails on the fifth frame (for example a full disk)."""

    n_added = 0

    def add_frame(self, frame: Frame) -> None:
        if self.n_added == 4:
            raise OSError("no space left on device (test)")
        self.n_added += 1
        super().add_frame(frame)


def test_a_write_error_stops_the_sources_and_aborts_the_writer(tmp_path: Path) -> None:
    clock = FakeClock()
    devices = _sources(clock, n_frames=50)
    writer = _FailingWriter(tmp_path, 0, clock=clock.fork(), code=CODE)
    with pytest.raises(OSError, match="no space left"):
        record_episode(writer, devices, None, clock=clock.fork())
    assert writer._closed and all(d._stop.is_set() for d in devices.values())
    (left,) = list(tmp_path.iterdir())
    assert left.name.endswith(".partial")  # kept for inspection, never renamed to final
