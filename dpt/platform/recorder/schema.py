"""Parquet schemas of the sidecar tables (README section 5, "Recording format"; ADR-030).

Units follow README section 4: times are int64 ns, ``*_ns`` on host ``CLOCK_REALTIME`` and
``*_mono_ns`` on ``CLOCK_MONOTONIC``; ``*_us`` columns are raw device-clock microseconds as the
SDK reports them; joint angles are URDF radians; depth is stored as raw device units with
``depth_scale_m`` (metres per unit, ADR-031). Each file carries its table name, schema version
and a units note in the Parquet key-value metadata.
"""

from __future__ import annotations

import json
from collections.abc import Sequence

import pyarrow as pa

__all__ = [
    "SCHEMA_VERSION",
    "FRAMES_SCHEMA",
    "EVENTS_SCHEMA",
    "joints_schema",
    "FRAME_UNITS",
    "JOINT_UNITS",
    "EVENT_UNITS",
    "table_metadata",
]

SCHEMA_VERSION = 1

FRAME_UNITS = {
    "t_ns": "ns, host CLOCK_REALTIME; mid-exposure, device-derived unless t_source is host_arrival",
    "t_mono_ns": "ns, CLOCK_MONOTONIC instant of t_ns (offset read at arrival)",
    "t_device_mid_ns": "ns, CLOCK_REALTIME; SDK global timestamp converted to mid-exposure",
    "t_sdk_ns": "ns; SDK timestamp as delivered (RealSense ms or Orbbec us, scaled to ns)",
    "frame_timestamp_us": "us, device clock (librealsense FRAME_TIMESTAMP: readout start)",
    "sensor_timestamp_us": "us, device clock (librealsense SENSOR_TIMESTAMP: mid-exposure)",
    "actual_exposure_us": "us as reported by the SDK (unit UNVERIFIED for some sensors)",
    "t_arrival_ns": "ns, host CLOCK_REALTIME when the capture code received the frame",
    "t_arrival_mono_ns": "ns, CLOCK_MONOTONIC when the capture code received the frame",
    "depth_scale_m": "metres per raw depth unit, read from the device (ADR-031)",
    "file": "PNG path relative to the episode folder; depth: 16-bit raw device units",
    "flags": "bit mask, see dpt.platform.capture.checks.FLAG_NAMES",
    "timing_ok": "no flag in TIMING_CRITICAL_MASK: fit for timing-critical use",
}

JOINT_UNITS = {
    "t_ns": "ns, CLOCK_REALTIME; midpoint of request and response (README section 5)",
    "t_mono_ns": "ns, CLOCK_MONOTONIC midpoint",
    "round_trip_ns": "ns, response - request on CLOCK_MONOTONIC",
    "q_*": "rad, URDF joint angles (hardware/so101/so101_new_calib.urdf)",
    "gripper": "reader's native unit, see the manifest's joints.gripper_unit",
    "flags": "bit mask, see dpt.platform.capture.checks.FLAG_NAMES",
}

EVENT_UNITS = {
    "t_start_ns": "ns, CLOCK_REALTIME",
    "t_end_ns": "ns, CLOCK_REALTIME",
    "t_start_mono_ns": "ns, CLOCK_MONOTONIC",
    "t_end_mono_ns": "ns, CLOCK_MONOTONIC",
}


def table_metadata(table: str, units: dict[str, str]) -> dict[bytes, bytes]:
    """Parquet key-value metadata of a sidecar table."""
    return {
        b"dpt.table": table.encode(),
        b"dpt.schema_version": str(SCHEMA_VERSION).encode(),
        b"dpt.units": json.dumps(units, sort_keys=True).encode(),
    }


FRAMES_SCHEMA = pa.schema(
    [
        pa.field("seq", pa.int64(), nullable=False),
        pa.field("stream", pa.string(), nullable=False),
        pa.field("stream_seq", pa.int64(), nullable=False),
        pa.field("t_ns", pa.int64(), nullable=False),
        pa.field("t_mono_ns", pa.int64(), nullable=False),
        pa.field("t_source", pa.string(), nullable=False),
        pa.field("t_device_mid_ns", pa.int64()),
        pa.field("mid_exposure_method", pa.string(), nullable=False),
        pa.field("t_sdk_ns", pa.int64()),
        pa.field("timestamp_domain", pa.string(), nullable=False),
        pa.field("frame_counter", pa.int64()),
        pa.field("frame_timestamp_us", pa.int64()),
        pa.field("sensor_timestamp_us", pa.int64()),
        pa.field("actual_exposure_us", pa.int64()),
        pa.field("t_arrival_ns", pa.int64(), nullable=False),
        pa.field("t_arrival_mono_ns", pa.int64(), nullable=False),
        pa.field("depth_scale_m", pa.float64()),
        pa.field("width", pa.int32(), nullable=False),
        pa.field("height", pa.int32(), nullable=False),
        pa.field("file", pa.string()),
        pa.field("metadata_missing", pa.list_(pa.string()), nullable=False),
        pa.field("extra_metadata", pa.string(), nullable=False),
        pa.field("flags", pa.int32(), nullable=False),
        pa.field("timing_ok", pa.bool_(), nullable=False),
    ],
    metadata=table_metadata("frames", FRAME_UNITS),
)

EVENTS_SCHEMA = pa.schema(
    [
        pa.field("event_id", pa.int64(), nullable=False),
        pa.field("kind", pa.string(), nullable=False),
        pa.field("t_start_ns", pa.int64(), nullable=False),
        pa.field("t_end_ns", pa.int64(), nullable=False),
        pa.field("t_start_mono_ns", pa.int64(), nullable=False),
        pa.field("t_end_mono_ns", pa.int64(), nullable=False),
        pa.field("label", pa.string(), nullable=False),
        pa.field("note", pa.string(), nullable=False),
    ],
    metadata=table_metadata("events", EVENT_UNITS),
)


def joints_schema(joint_names: Sequence[str]) -> pa.Schema:
    """Schema of ``joints.parquet`` with one ``q_<name>`` column per joint (URDF rad)."""
    fields = [
        pa.field("seq", pa.int64(), nullable=False),
        pa.field("t_ns", pa.int64(), nullable=False),
        pa.field("t_mono_ns", pa.int64(), nullable=False),
        pa.field("t_request_ns", pa.int64(), nullable=False),
        pa.field("t_response_ns", pa.int64(), nullable=False),
        pa.field("t_request_mono_ns", pa.int64(), nullable=False),
        pa.field("t_response_mono_ns", pa.int64(), nullable=False),
        pa.field("round_trip_ns", pa.int64(), nullable=False),
    ]
    fields += [pa.field(f"q_{n}", pa.float64(), nullable=False) for n in joint_names]
    fields += [
        pa.field("gripper", pa.float64()),
        pa.field("flags", pa.int32(), nullable=False),
        pa.field("timing_ok", pa.bool_(), nullable=False),
    ]
    return pa.schema(fields, metadata=table_metadata("joints", JOINT_UNITS))
