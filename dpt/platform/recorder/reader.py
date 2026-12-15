"""Read a sidecar episode back (README section 5, "Recording format").

>>> ep = read_episode("dpt-data/sidecar/episode-000000")       # doctest: +SKIP
>>> ep.frames("wrist")                       # pyarrow.Table, one row per frame
>>> ep.depth_m("wrist", row)                 # float32 metres, NaN where raw == 0 (ADR-031)
>>> ep.timing_critical("wrist", "color")     # rows fit for timing-critical use only
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.compute as pc
import pyarrow.parquet as pq

from dpt.platform.capture.checks import FrameColumns, JointTimes
from dpt.platform.capture.frame import DeviceInfo, MetadataSupport
from dpt.platform.recorder.manifest import load_manifest
from dpt.platform.recorder.pngio import depth_to_m, read_color_png, read_depth_png

__all__ = ["Episode", "read_episode", "int_column", "frames_file", "JOINTS_FILE", "EVENTS_FILE"]

JOINTS_FILE = "joints.parquet"
EVENTS_FILE = "events.parquet"


def frames_file(camera: str) -> str:
    """``frames_global.parquet`` / ``frames_wrist.parquet``."""
    return f"frames_{camera}.parquet"


def int_column(table: pa.Table, name: str, fill: int = -1) -> tuple[np.ndarray, np.ndarray]:
    """An integer column as exact int64 values (nulls -> ``fill``) and a validity mask."""
    col = table.column(name)
    valid = pc.is_valid(col).to_numpy(zero_copy_only=False)
    values = pc.fill_null(col, fill).to_numpy(zero_copy_only=False).astype(np.int64)
    return values, np.asarray(valid, dtype=bool)


class Episode:
    """A recorded episode folder (manifest, Parquet tables, PNG images)."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.manifest: dict[str, Any] = load_manifest(self.path)
        self._tables: dict[str, pa.Table] = {}

    @property
    def cameras(self) -> list[str]:
        return list(self.manifest.get("cameras", []))

    def table(self, rel: str) -> pa.Table:
        if rel not in self._tables:
            self._tables[rel] = pq.read_table(self.path / rel)
        return self._tables[rel]

    def frames(self, camera: str) -> pa.Table:
        return self.table(frames_file(camera))

    def joints(self) -> pa.Table:
        return self.table(JOINTS_FILE)

    def events(self) -> pa.Table:
        return self.table(EVENTS_FILE)

    def device(self, camera: str) -> DeviceInfo:
        return DeviceInfo.from_dict(self.manifest["devices"][camera])

    def metadata_support(self, camera: str) -> MetadataSupport | None:
        d = self.manifest.get("metadata_support", {}).get(camera)
        return None if d is None else MetadataSupport.from_dict(d)

    def frame_columns(self, camera: str) -> FrameColumns:
        """Timing columns of one camera (input of the capture checks)."""
        t = self.frames(camera)
        counter, valid = int_column(t, "frame_counter")
        return FrameColumns.from_mapping(
            {
                "stream": t.column("stream").to_pylist(),
                "t_ns": t.column("t_ns").to_numpy(),
                "t_mono_ns": t.column("t_mono_ns").to_numpy(),
                "t_source": t.column("t_source").to_pylist(),
                "timestamp_domain": t.column("timestamp_domain").to_pylist(),
                "frame_counter": counter,
                "frame_counter_valid": valid,
                "t_arrival_ns": t.column("t_arrival_ns").to_numpy(),
                "t_arrival_mono_ns": t.column("t_arrival_mono_ns").to_numpy(),
                "depth_scale_m": t.column("depth_scale_m").to_numpy(zero_copy_only=False),
                "metadata_missing": t.column("metadata_missing").to_pylist(),
            }
        )

    def joint_times(self) -> JointTimes | None:
        """Request/response stamps, or None for a recording without a joint reader."""
        if self.manifest.get("joints", {}).get("reader") is None:
            return None
        t = self.joints()
        cols = ("t_request_ns", "t_response_ns", "t_request_mono_ns", "t_response_mono_ns")
        return JointTimes(*(t.column(c).to_numpy().astype(np.int64) for c in cols))

    def q(self) -> tuple[np.ndarray, np.ndarray]:
        """``(t_ns, q)``: joint sample times (request/response midpoints) and ``(N, 5)`` rad."""
        t = self.joints()
        names = self.manifest["joints"]["joint_names"]
        q = np.stack([t.column(f"q_{n}").to_numpy() for n in names], axis=-1)
        return t.column("t_ns").to_numpy().astype(np.int64), q.reshape(-1, len(names))

    def _row(self, camera: str, row: int) -> dict[str, Any]:
        t = self.frames(camera)
        return {name: t.column(name)[row].as_py() for name in ("stream", "file", "depth_scale_m")}

    def image(self, camera: str, row: int) -> np.ndarray:
        """The stored image of frame ``row``: raw ``uint16`` depth or RGB ``uint8``."""
        r = self._row(camera, row)
        if r["file"] is None:
            raise FileNotFoundError(f"{camera} row {row} has no stored image")
        p = self.path / r["file"]
        return read_depth_png(p) if r["stream"] == "depth" else read_color_png(p)

    def depth_raw(self, camera: str, row: int) -> np.ndarray:
        r = self._row(camera, row)
        if r["stream"] != "depth":
            raise ValueError(f"{camera} row {row} is a {r['stream']} frame")
        return self.image(camera, row)

    def depth_m(self, camera: str, row: int) -> np.ndarray:
        """Depth in metres with the frame's ``depth_scale_m`` (raw 0 -> NaN; ADR-031)."""
        r = self._row(camera, row)
        return depth_to_m(self.depth_raw(camera, row), float(r["depth_scale_m"]))

    def color(self, camera: str, row: int) -> np.ndarray:
        r = self._row(camera, row)
        if r["stream"] != "color":
            raise ValueError(f"{camera} row {row} is a {r['stream']} frame")
        return self.image(camera, row)

    def timing_critical(self, camera: str, stream: str | None = None) -> pa.Table:
        """Rows fit for timing-critical use (``timing_ok``), optionally of one stream."""
        t = self.frames(camera)
        mask = t.column("timing_ok")
        if stream is not None:
            mask = pc.and_(mask, pc.equal(t.column("stream"), stream))
        return t.filter(mask)


def read_episode(path: str | Path) -> Episode:
    """Open a recorded episode folder."""
    return Episode(path)
