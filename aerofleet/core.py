"""Core specification (section 0 of the project brief). Frozen: change only with all four owners.

Units: cm, degrees, cm/s, battery %, timestamps as float epoch seconds (UTC).
"""
from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Optional

import numpy as np


class LinkStatus(str, Enum):
    DISCONNECTED = "disconnected"
    CONNECTING = "connecting"
    CONNECTED = "connected"
    STALE = "stale"
    LOST = "lost"


class FlightPhase(str, Enum):
    GROUNDED = "grounded"
    TAKING_OFF = "taking_off"
    HOVERING = "hovering"
    MOVING = "moving"
    LANDING = "landing"
    EMERGENCY = "emergency"
    UNKNOWN = "unknown"


class CmdError(str, Enum):
    NONE = "none"
    TIMEOUT = "timeout"
    DRONE_ERROR = "drone_error"
    NOT_CONNECTED = "not_connected"
    INVALID_COMMAND = "invalid_command"
    REJECTED_BY_SAFETY = "rejected_by_safety"
    NOT_OWNER = "not_owner"


@dataclass(frozen=True)
class DroneConfig:
    drone_id: str
    ip: str
    cmd_port: int = 8889
    local_state_port: int = 8890
    local_video_port: int = 11111
    groups: tuple[str, ...] = ()
    station_mode: bool = True


@dataclass(frozen=True)
class CommandResult:
    ok: bool
    cmd: str
    response: str  # "" on timeout
    error: CmdError = CmdError.NONE
    latency_ms: float = 0.0
    attempts: int = 1
    timestamp: float = 0.0


@dataclass(frozen=True)
class TelemetryState:
    drone_id: str
    timestamp: float
    link: LinkStatus
    stale: bool  # age > 1.0 s
    phase: FlightPhase
    battery_pct: int
    height_cm: int
    tof_cm: int
    baro_m: float
    pitch_deg: int
    roll_deg: int
    yaw_deg: int
    vgx: int
    vgy: int
    vgz: int
    agx: float
    agy: float
    agz: float
    temp_low_c: int
    temp_high_c: int
    motor_time_s: int
    mission_pad_id: int = -1
    pad_x_cm: int = 0
    pad_y_cm: int = 0
    pad_z_cm: int = 0
    raw: str = ""


@dataclass(frozen=True)
class VideoFrame:
    drone_id: str
    frame_id: int
    timestamp: float
    image: np.ndarray  # HxWx3 uint8 BGR


class EventType(str, Enum):
    DRONE_ADDED = "drone_added"
    DRONE_REMOVED = "drone_removed"
    LINK_LOST = "link_lost"
    LINK_RESTORED = "link_restored"
    BATTERY_LOW = "battery_low"
    BATTERY_CRITICAL = "battery_critical"
    TEMP_HIGH = "temp_high"
    GEOFENCE_BREACH = "geofence_breach"
    SAFETY_ACTION = "safety_action"
    EMERGENCY_LAND = "emergency_land"
    COMMAND_FAILED = "command_failed"
    LEASE_ACQUIRED = "lease_acquired"
    LEASE_RELEASED = "lease_released"


class Severity(str, Enum):
    INFO = "info"
    WARNING = "warning"
    CRITICAL = "critical"


@dataclass(frozen=True)
class Event:
    event_id: str
    type: EventType
    severity: Severity
    timestamp: float
    drone_id: Optional[str]
    message: str
    data: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class SafetyConfig:
    battery_warn_pct: int = 25
    battery_critical_pct: int = 15
    temp_max_c: int = 85
    link_stale_s: float = 1.0
    link_lost_s: float = 3.0
    link_lost_action: str = "land"  # land | hover | none
    max_height_cm: int = 300
    max_pad_radius_cm: Optional[int] = 400
    command_rate_limit_hz: float = 10.0  # per drone


@dataclass(frozen=True)
class DroneSnapshot:
    config: DroneConfig
    telemetry: TelemetryState
    controlled_by: Optional[str]
    safety_flags: tuple[str, ...]  # e.g. ("battery_low",)


def to_jsonable(obj: Any) -> Any:
    """JSON rule: dataclasses serialize with field names as keys and enums as string values."""
    if isinstance(obj, Enum):
        return obj.value
    if dataclasses.is_dataclass(obj) and not isinstance(obj, type):
        return {f.name: to_jsonable(getattr(obj, f.name)) for f in dataclasses.fields(obj)
                if not isinstance(getattr(obj, f.name), np.ndarray)}
    if isinstance(obj, dict):
        return {str(k): to_jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [to_jsonable(v) for v in obj]
    if hasattr(obj, "model_dump"):
        return obj.model_dump(mode="json")
    return obj
