"""Task A shared driver pieces: options, the DroneInterface protocol, command validation, state parsing."""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Callable, Optional, Protocol

from ..core import CommandResult, DroneConfig, FlightPhase, LinkStatus, TelemetryState, VideoFrame


@dataclass(frozen=True)
class DriverOptions:
    cmd_timeout_s: float = 7.0
    max_retries: int = 2
    keepalive_interval_s: float = 5.0  # sends "battery?" when idle (drone auto-lands ~15 s)
    stale_after_s: float = 1.0
    lost_after_s: float = 3.0
    video_decode: bool = True
    video_max_fps: int = 30


class DroneInterface(Protocol):
    config: DroneConfig

    def connect(self, timeout_s: float = 10.0) -> CommandResult: ...  # "command", then start state + video
    def disconnect(self) -> None: ...
    def send(self, cmd: str, timeout_s: float = 7.0, retries: int = 2) -> CommandResult: ...
    def send_nowait(self, cmd: str) -> None: ...  # bypasses queue, no ack wait
    def get_state(self) -> TelemetryState: ...  # never blocks, never None
    def get_latest_frame(self) -> Optional[VideoFrame]: ...
    def on_disconnect(self, cb: Callable[[str], None]) -> None: ...  # cb(drone_id)
    def start_video(self) -> CommandResult: ...  # "streamon"
    def stop_video(self) -> CommandResult: ...  # "streamoff"


# ---- Tello SDK 2.0/3.0 command grammar -------------------------------------------------------
_SIMPLE = {
    "command", "takeoff", "land", "emergency", "stop", "streamon", "streamoff", "motoron", "motoroff",
    "keepalive", "reboot", "mon", "moff",
    "battery?", "height?", "temp?", "time?", "speed?", "tof?", "baro?", "wifi?", "sn?", "sdk?", "attitude?", "acceleration?",
}
MOVES = ("up", "down", "left", "right", "forward", "back")


def _int(s: str) -> Optional[int]:
    return int(s) if re.fullmatch(r"-?\d+", s) else None


def validate_command(cmd: str) -> bool:
    """True when `cmd` is syntactically valid and in range. Checked before any network I/O."""
    parts = cmd.strip().split()
    if not parts:
        return False
    c, a = parts[0].lower(), parts[1:]
    n = [_int(x) for x in a]
    rng = lambda v, lo, hi: v is not None and lo <= v <= hi  # noqa: E731
    if c in _SIMPLE:
        return not a
    if c in MOVES:
        return len(a) == 1 and rng(n[0], 20, 500)
    if c in ("cw", "ccw"):
        return len(a) == 1 and rng(n[0], 1, 360)
    if c == "flip":
        return len(a) == 1 and a[0] in ("l", "r", "f", "b")
    if c == "speed":
        return len(a) == 1 and rng(n[0], 10, 100)
    if c == "go":
        if len(a) == 4:
            xyz = n[:3]
            return all(rng(v, -500, 500) for v in xyz) and rng(n[3], 10, 100) and not all(abs(v) <= 20 for v in xyz)
        if len(a) == 5:  # go x y z speed mid
            return all(rng(v, -500, 500) for v in n[:3]) and rng(n[3], 10, 100) and re.fullmatch(r"m[1-8]", a[4]) is not None
        return False
    if c == "rc":
        return len(a) == 4 and all(rng(v, -100, 100) for v in n)
    if c == "ap":
        return len(a) == 2
    if c == "port":
        return len(a) == 2 and all(rng(v, 1025, 65535) for v in n)
    return False


# ---- state parsing ---------------------------------------------------------------------------
_INT_FIELDS = {
    "mid": "mission_pad_id", "x": "pad_x_cm", "y": "pad_y_cm", "z": "pad_z_cm",
    "pitch": "pitch_deg", "roll": "roll_deg", "yaw": "yaw_deg",
    "templ": "temp_low_c", "temph": "temp_high_c", "tof": "tof_cm", "h": "height_cm", "bat": "battery_pct", "time": "motor_time_s",
}
_SPEED_FIELDS = {"vgx": "vgx", "vgy": "vgy", "vgz": "vgz"}  # Tello reports dm/s; Core wants cm/s
_FLOAT_FIELDS = {"baro": "baro_m", "agx": "agx", "agy": "agy", "agz": "agz"}

_DEFAULTS = dict(battery_pct=0, height_cm=0, tof_cm=0, baro_m=0.0, pitch_deg=0, roll_deg=0, yaw_deg=0,
                 vgx=0, vgy=0, vgz=0, agx=0.0, agy=0.0, agz=0.0, temp_low_c=0, temp_high_c=0, motor_time_s=0,
                 mission_pad_id=-1, pad_x_cm=0, pad_y_cm=0, pad_z_cm=0)


def parse_state(raw: str, drone_id: str, now: float) -> TelemetryState:
    """Parse a Tello state string. Unknown fields are ignored, missing fields get defaults, raw is kept.

    Link and phase are not in the state string: the result says CONNECTED / UNKNOWN and the driver
    replaces them. Speeds are converted from the Tello's dm/s to cm/s.
    """
    vals = dict(_DEFAULTS)
    for part in raw.strip().strip(";").split(";"):
        if ":" not in part:
            continue
        k, v = part.split(":", 1)
        k, v = k.strip(), v.strip()
        try:
            if k in _INT_FIELDS:
                vals[_INT_FIELDS[k]] = int(float(v))
            elif k in _SPEED_FIELDS:
                vals[_SPEED_FIELDS[k]] = int(float(v)) * 10
            elif k in _FLOAT_FIELDS:
                vals[_FLOAT_FIELDS[k]] = float(v)
        except ValueError:
            continue
    return TelemetryState(drone_id=drone_id, timestamp=now, link=LinkStatus.CONNECTED, stale=False,
                          phase=FlightPhase.UNKNOWN, raw=raw, **vals)


def state_dict_to_raw(state: dict) -> str:
    """djitellopy keeps the parsed state dict; rebuild the wire format so `raw` stays faithful."""
    return "".join(f"{k}:{v};" for k, v in state.items())


def empty_state(drone_id: str, now: float, link: LinkStatus) -> TelemetryState:
    return TelemetryState(drone_id=drone_id, timestamp=now, link=link, stale=True, phase=FlightPhase.UNKNOWN, **_DEFAULTS)


# Phase transitions implied by a command (start phase, phase after "ok").
def phase_for(cmd: str) -> Optional[tuple[FlightPhase, FlightPhase]]:
    c = cmd.split()[0].lower() if cmd.strip() else ""
    if c == "takeoff":
        return FlightPhase.TAKING_OFF, FlightPhase.HOVERING
    if c == "land":
        return FlightPhase.LANDING, FlightPhase.GROUNDED
    if c in MOVES or c in ("cw", "ccw", "flip", "go"):
        return FlightPhase.MOVING, FlightPhase.HOVERING
    if c == "stop":
        return FlightPhase.HOVERING, FlightPhase.HOVERING
    return None
