"""Task C mission schema and run types.

Mission frame: x = right, y = forward, z = up (cm), origin at the pad-area centre; drones start facing +y.
`Go.offset` is in the mission frame (the executor turns it into the Tello body frame).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Annotated, Any, Literal, Optional, Union

from pydantic import BaseModel, Field, ValidationError


class Vec3(BaseModel):
    x: int = 0
    y: int = 0
    z: int = 0


class Target(BaseModel):
    kind: Literal["slot", "group", "all"]
    value: Optional[str] = None


class Takeoff(BaseModel):
    type: Literal["takeoff"] = "takeoff"


class Land(BaseModel):
    type: Literal["land"] = "land"


class Move(BaseModel):
    type: Literal["move"] = "move"
    direction: Literal["forward", "back", "left", "right", "up", "down"]
    distance_cm: int = Field(ge=20, le=500)


class Go(BaseModel):
    type: Literal["go"] = "go"
    offset: Vec3
    speed_cms: int = Field(default=50, ge=10, le=100)
    pad_id: Optional[int] = Field(default=None, ge=1, le=8)


class Rotate(BaseModel):
    type: Literal["rotate"] = "rotate"
    direction: Literal["cw", "ccw"]
    degrees: int = Field(ge=1, le=360)


class Flip(BaseModel):
    type: Literal["flip"] = "flip"
    direction: Literal["left", "right", "forward", "back"]


class Hover(BaseModel):
    type: Literal["hover"] = "hover"
    duration_s: float = Field(gt=0, le=600)


class SetSpeed(BaseModel):
    type: Literal["set_speed"] = "set_speed"
    speed_cms: int = Field(ge=10, le=100)


class Barrier(BaseModel):
    type: Literal["barrier"] = "barrier"
    barrier_id: str
    participants: list[Target]
    timeout_s: float = 60.0


class Formation(BaseModel):
    type: Literal["formation"] = "formation"
    kind: Literal["line", "circle", "grid", "custom"]
    spacing_cm: int = 100
    radius_cm: Optional[int] = None
    center_offset: Vec3 = Vec3()
    altitude_stagger_cm: int = 0
    custom_offsets: dict[str, Vec3] = {}
    speed_cms: int = Field(default=40, ge=10, le=100)


Action = Annotated[Union[Takeoff, Land, Move, Go, Rotate, Flip, Hover, SetSpeed, Barrier, Formation], Field(discriminator="type")]


class Step(BaseModel):
    step_id: str
    target: Target
    action: Action
    timeout_s: float = 30.0
    on_fail: Literal["abort", "skip", "land_all"] = "abort"


class MissionSpec(BaseModel):
    schema_version: Literal["1.0"] = "1.0"
    mission_id: str
    name: str
    description: str = ""
    slots: list[str]
    groups: dict[str, list[str]] = {}
    steps: list[Step]
    # bindings (slot -> drone_id) are supplied at run time, not stored in the mission


class IssueSeverity(str, Enum):
    ERROR = "error"
    WARNING = "warning"


@dataclass(frozen=True)
class ValidationIssue:
    severity: IssueSeverity
    code: str
    message: str
    step_id: Optional[str] = None
    slot: Optional[str] = None


@dataclass(frozen=True)
class ValidationReport:
    ok: bool
    issues: list[ValidationIssue]
    est_duration_s: float
    est_battery_use_pct: dict[str, float]
    est_paths: dict[str, list[Vec3]]  # keyed by slot


class RunState(str, Enum):
    PENDING = "pending"
    RUNNING = "running"
    PAUSED = "paused"
    ABORTING = "aborting"
    COMPLETED = "completed"
    FAILED = "failed"
    ABORTED = "aborted"


class SlotState(str, Enum):
    IDLE = "idle"
    EXECUTING = "executing"
    WAITING_BARRIER = "waiting_barrier"
    DONE = "done"
    FAILED = "failed"
    SKIPPED = "skipped"


@dataclass(frozen=True)
class SlotProgress:
    slot: str
    drone_id: str
    state: SlotState
    current_step_id: Optional[str]
    steps_done: int
    steps_total: int


@dataclass(frozen=True)
class RunStatus:
    run_id: str
    mission_id: str
    state: RunState
    started_at: float
    updated_at: float
    slots: dict[str, SlotProgress]
    error: Optional[str] = None


@dataclass(frozen=True)
class MissionEvent:
    run_id: str
    timestamp: float
    type: str  # step_started|step_done|step_failed|barrier_reached|barrier_released|paused|resumed|aborted|completed
    step_id: Optional[str] = None
    slot: Optional[str] = None
    data: dict[str, Any] = field(default_factory=dict)


class MissionParseError(ValueError):
    def __init__(self, message: str, field: Optional[str] = None, line: Optional[int] = None):
        super().__init__(message)
        self.field, self.line = field, line


def _line_of(text: str, key: str) -> Optional[int]:
    needle = f'"{key}"' if text.lstrip().startswith("{") else f"{key}:"
    idx = text.find(needle)
    return text.count("\n", 0, idx) + 1 if idx >= 0 else None


def parse_mission(text: str, fmt: str = "json") -> MissionSpec:
    try:
        if fmt in ("yaml", "yml"):
            import yaml
            data = yaml.safe_load(text)
        else:
            data = json.loads(text)
    except json.JSONDecodeError as e:
        raise MissionParseError(f"Invalid JSON: {e.msg}", None, e.lineno) from e
    except Exception as e:  # yaml errors
        mark = getattr(e, "problem_mark", None)
        raise MissionParseError(f"Invalid YAML: {e}", None, mark.line + 1 if mark else None) from e
    try:
        return MissionSpec.model_validate(data)
    except ValidationError as e:
        err = e.errors()[0]
        loc = ".".join(str(p) for p in err["loc"])
        last_key = next((str(p) for p in reversed(err["loc"]) if isinstance(p, str)), "")
        raise MissionParseError(f"{loc}: {err['msg']}", loc, _line_of(text, last_key)) from e


def load_mission(path: str | Path) -> MissionSpec:
    p = Path(path)
    return parse_mission(p.read_text(), p.suffix.lstrip(".").lower())


def export_json_schema() -> dict:
    return MissionSpec.model_json_schema()
