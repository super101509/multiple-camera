"""Sidecar-only recorder (M0.7 lite, WP0.6; README section 5 "Recording format", ADR-030/031).

* :mod:`~dpt.platform.recorder.episode`: :class:`EpisodeWriter`, one folder per episode with
  ``manifest.json``, ``joints.parquet``, ``frames_global.parquet``, ``frames_wrist.parquet``,
  ``depth_*/`` 16-bit PNGs (raw device units plus ``depth_scale_m``), ``color_*/`` PNGs and
  ``events.parquet``;
* :mod:`~dpt.platform.recorder.integrity`: the post-episode integrity checker (sha256 of every
  file against the manifest, re-run of the capture checks);
* :mod:`~dpt.platform.recorder.reader`: reading an episode back;
* :mod:`~dpt.platform.recorder.joints`: :class:`JointSample`, the :class:`JointReader`
  protocol and :class:`FakeJointReader` (the LeRobot SO-101 reader is out of scope here);
* :mod:`~dpt.platform.recorder.recorder`: :func:`record_episode`, threads feeding the writer.

The LeRobotDataset copy is built offline in WP1 and is not produced here. Nothing has been
recorded from hardware yet.
"""

from dpt.platform.recorder.episode import (
    EpisodeIds,
    EpisodeResult,
    EpisodeWriter,
    RecorderError,
    next_episode_index,
)
from dpt.platform.recorder.integrity import IntegrityReport, verify_episode
from dpt.platform.recorder.joints import FakeJointReader, JointReader, JointSample, timed_read
from dpt.platform.recorder.manifest import load_manifest
from dpt.platform.recorder.pngio import depth_to_m, read_color_png, read_depth_png
from dpt.platform.recorder.reader import Episode, read_episode
from dpt.platform.recorder.recorder import RecordingStats, record_episode

__all__ = [
    "Episode",
    "EpisodeIds",
    "EpisodeResult",
    "EpisodeWriter",
    "FakeJointReader",
    "IntegrityReport",
    "JointReader",
    "JointSample",
    "RecorderError",
    "RecordingStats",
    "depth_to_m",
    "load_manifest",
    "next_episode_index",
    "read_color_png",
    "read_depth_png",
    "read_episode",
    "record_episode",
    "timed_read",
    "verify_episode",
]
