"""Live recording: devices and a joint reader on threads feeding an :class:`EpisodeWriter`.

README section 4 plans one process per device feeding shared-memory rings; this lite recorder
(M0.7 lite, WP0.6) uses one thread per source and a bounded queue instead, which is enough for
sidecar-only G0 recordings. Producers block when the queue is full, so overload shows up as
device-side frame drops (counter gaps) rather than silent loss. A source that fails while
recording (for example a camera timeout) stops the recording; the episode is still closed,
with the error in the manifest, and the checks show what is missing. A source that fails to
start aborts the episode (nothing was recorded, so the empty ``.partial`` folder is removed)
and the error is raised.
"""

from __future__ import annotations

import queue
import threading
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from typing import Any

from dpt.platform.capture.clock import Clock, SystemClock
from dpt.platform.capture.frame import Device, EndOfStream, Frame
from dpt.platform.recorder.episode import EpisodeResult, EpisodeWriter
from dpt.platform.recorder.joints import JointReader, JointSample

__all__ = ["RecordingStats", "record_episode"]


@dataclass
class RecordingStats:
    """Counts of what the recorder kept and discarded during warm-up."""

    frames: dict[str, int] = field(default_factory=dict)
    joints: int = 0
    discarded_warmup: int = 0
    errors: list[str] = field(default_factory=list)


def record_episode(
    writer: EpisodeWriter,
    devices: Mapping[str, Device],
    joints: JointReader | None = None,
    *,
    clock: Clock | None = None,
    duration_s: float | None = None,
    warmup_s: float = 0.0,
    stop_event: threading.Event | None = None,
    queue_size: int = 1024,
    on_start: Callable[[EpisodeWriter], None] | None = None,
    verify_decode: bool = False,
    join_timeout_s: float = 3.0,
) -> tuple[EpisodeResult, RecordingStats]:
    """Record until ``duration_s`` elapsed, ``stop_event`` is set, or every source ended.

    Devices and the joint reader are started here and stopped before the writer closes.
    Samples stamped within ``warmup_s`` of the start (for example while librealsense global
    time is not ready yet; how long that takes is measured on G0 day 5) are discarded.
    ``on_start(writer)`` runs once the sources are up (use it to add events). At the end the
    source threads get ``join_timeout_s`` to finish their current read before the sources are
    stopped. If writing raises, the sources are stopped, the writer is aborted (its
    ``.partial`` folder stays for inspection) and the exception propagates.
    """
    clock = clock if clock is not None else SystemClock()
    stop = stop_event if stop_event is not None else threading.Event()
    q: queue.Queue[Any] = queue.Queue(maxsize=queue_size)
    stats = RecordingStats(frames={c: 0 for c in devices})
    errors: list[str] = []
    lock = threading.Lock()

    def note(msg: str) -> None:
        with lock:
            errors.append(msg)

    def put(item: Any) -> bool:
        while not stop.is_set():
            try:
                q.put(item, timeout=0.1)
                return True
            except queue.Full:
                continue
        return False

    def run_device(cam: str, dev: Device) -> None:
        try:
            for frame in dev.frames():
                if stop.is_set() or not put(frame):
                    break
        except Exception as e:  # recorded in the manifest; ends the recording
            note(f"{cam}: {type(e).__name__}: {e}")
            stop.set()

    def run_joints(reader: JointReader) -> None:
        try:
            while not stop.is_set():
                if not put(reader.read()):
                    break
        except EndOfStream:
            pass
        except Exception as e:
            note(f"joints: {type(e).__name__}: {e}")
            stop.set()

    warm_end = -(2**63)  # set when recording starts; nothing is discarded without warm-up

    def consume(item: Any) -> None:
        if isinstance(item, Frame):
            if item.t_arrival_mono_ns < warm_end:
                stats.discarded_warmup += 1
                return
            writer.add_frame(item)
            stats.frames[item.camera] = stats.frames.get(item.camera, 0) + 1
        elif isinstance(item, JointSample):
            if item.t_request_mono_ns < warm_end:
                stats.discarded_warmup += 1
                return
            writer.add_joint(item)
            stats.joints += 1

    def stop_sources(started: list[Device], joints_up: bool) -> None:
        stop.set()
        for dev in started:
            try:
                dev.stop()
            except Exception as e:
                note(f"stopping {dev.camera}: {type(e).__name__}: {e}")
        if joints_up and joints is not None:
            try:
                joints.disconnect()
            except Exception as e:
                note(f"stopping joints: {type(e).__name__}: {e}")

    started: list[Device] = []
    joints_up = False
    try:
        for dev in devices.values():
            dev.start()
            started.append(dev)
            writer.set_device(dev.info())
        if joints is not None:
            joints.connect()
            joints_up = True
            writer.set_joint_reader(joints.describe(), joints.joint_names)
    except BaseException:
        stop_sources(started, joints_up)
        writer.abort()
        raise

    t0 = clock.now()
    warm_end = t0.mono_ns + int(warmup_s * 1e9) if warmup_s > 0 else -(2**63)
    threads = [
        threading.Thread(target=run_device, args=(cam, dev), daemon=True, name=f"cam_{cam}")
        for cam, dev in devices.items()
    ]
    if joints is not None:
        threads.append(
            threading.Thread(target=run_joints, args=(joints,), daemon=True, name="joints")
        )
    for t in threads:
        t.start()
    writer_failed = False
    try:
        if on_start is not None:
            on_start(writer)
        while True:
            try:
                consume(q.get(timeout=0.05))
            except queue.Empty:
                pass
            if stop.is_set():
                break
            if duration_s is not None and clock.now().mono_ns - t0.mono_ns >= duration_s * 1e9:
                break
            if not any(t.is_alive() for t in threads) and q.empty():
                break
    except KeyboardInterrupt:
        note("interrupted by the user (KeyboardInterrupt)")
    except BaseException:
        writer_failed = True  # e.g. a write error: abort below, after the sources stopped
        raise
    finally:
        # Let the producers finish their current item before the sources are stopped, so a
        # read is not torn down mid-call; a stalled source is stopped after the first timeout.
        stop.set()
        for t in threads:
            t.join(timeout=join_timeout_s)
        stop_sources(started, joints_up)
        for t in threads:
            t.join(timeout=join_timeout_s)
        stuck = [t.name for t in threads if t.is_alive()]
        if stuck:
            note(f"source threads still running at close: {stuck}")
        if writer_failed:
            writer.abort()  # the .partial folder stays for inspection (README section 5)
    try:
        while True:  # what the producers queued before they stopped
            try:
                consume(q.get_nowait())
            except queue.Empty:
                break
    except BaseException:
        writer.abort()
        raise
    for dev in devices.values():
        writer.set_device(dev.info())  # final state (e.g. options read back during the run)
    for e in errors:
        writer.add_error(e)
    stats.errors = list(errors)
    return writer.close(verify_decode=verify_decode), stats
