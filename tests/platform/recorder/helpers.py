"""Write small synthetic episodes for the recorder tests (fake devices, simulated clock)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from dpt.platform.capture.clock import FakeClock
from dpt.platform.capture.fake import FakeDevice, FakeFaults
from dpt.platform.capture.frame import Frame, StreamSpec
from dpt.platform.recorder.episode import EpisodeIds, EpisodeResult, EpisodeWriter
from dpt.platform.recorder.joints import FakeJointReader, JointSample
from tests.platform.capture.helpers import collect, read_all

IDS = EpisodeIds("rig-test", "calib-test", "fk-test", "envelope-test")
CODE = {"commit": "0" * 40, "dirty": False, "package_version": "test"}
STREAMS = (StreamSpec("color", 32, 24, 30), StreamSpec("depth", 32, 24, 30))
DEPTH_SCALE = {"global": 1e-3, "wrist": 1e-4}  # est. defaults of the D435i / D405


@dataclass
class Written:
    result: EpisodeResult
    frames: dict[str, list[Frame]] = field(default_factory=dict)
    joints: list[JointSample] = field(default_factory=list)

    @property
    def path(self) -> Path:
        return self.result.path


def write_episode(
    root: Path,
    *,
    index: int = 0,
    n_frames: int = 12,
    n_joints: int = 40,
    faults: dict[str, FakeFaults] | None = None,
    steps: tuple[tuple[int, int], ...] = (),
    with_joints: bool = True,
    store_color: bool = True,
) -> Written:
    """Record ``n_frames`` ticks of both cameras and ``n_joints`` joint samples, then close."""
    clock = FakeClock(steps)
    w = EpisodeWriter(
        root, index, ids=IDS, clock=clock.fork(), code=CODE, synthetic=True, store_color=store_color
    )
    out = Written(result=None)  # type: ignore[arg-type]
    for cam in ("global", "wrist"):
        dev = FakeDevice(
            cam,
            streams=STREAMS,
            clock=clock.fork(),
            n_frames=n_frames,
            depth_scale_m=DEPTH_SCALE[cam],
            faults=(faults or {}).get(cam),
            seed=len(cam),
        )
        frames = collect(dev)
        w.set_device(dev.info())
        for f in frames:
            w.add_frame(f)
        out.frames[cam] = frames
    if with_joints:
        reader = FakeJointReader(clock=clock.fork())
        w.set_joint_reader(reader.describe(), reader.joint_names)
        out.joints = read_all(reader, n_joints)
        for s in out.joints:
            w.add_joint(s)
    t = clock.sample_at(FakeClock.SIM_MONO0_NS + 100_000_000)
    w.add_event("target_event", t, clock.sample_at(t.mono_ns + 200_000_000), label="fruit-1")
    out.result = w.close()
    return out
