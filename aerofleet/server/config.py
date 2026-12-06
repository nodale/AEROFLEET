"""Server configuration (fleet.yaml)."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import yaml

from ..core import DroneConfig, SafetyConfig


@dataclass
class DroneEntry:
    config: DroneConfig
    home: tuple[float, float]
    pad_id: int
    sim: dict[str, Any] = field(default_factory=dict)


@dataclass
class ServerConfig:
    mode: str  # "mock" or "tello"
    drones: list[DroneEntry]
    safety: SafetyConfig
    geo: dict[str, float]
    tiles: dict[str, Any]
    missions_dir: Path
    host: str = "127.0.0.1"
    port: int = 8000


def load_config(path: Optional[str | Path] = None) -> ServerConfig:
    p = Path(path) if path else Path(__file__).resolve().parents[2] / "fleet.yaml"
    raw = yaml.safe_load(p.read_text()) if p.exists() else {}
    drones = []
    for i, d in enumerate(raw.get("drones") or []):
        cfg = DroneConfig(drone_id=d["drone_id"], ip=d["ip"], cmd_port=d.get("cmd_port", 8889),
                          local_state_port=d.get("local_state_port", 8890), local_video_port=d.get("local_video_port", 11111 + i * 2),
                          groups=tuple(d.get("groups") or ()), station_mode=d.get("station_mode", True))
        drones.append(DroneEntry(cfg, tuple(d.get("home") or (0, 0)), d.get("pad_id", i + 1), d.get("sim") or {}))
    safety = SafetyConfig(**(raw.get("safety") or {}))
    geo = {"lat": 52.4731, "lon": 13.4019, "heading_deg": 0.0, **(raw.get("geo") or {})}
    tiles = {"url": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
             "attribution": '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors',
             "max_zoom": 19, **(raw.get("tiles") or {})}
    mdir = Path(raw.get("missions_dir") or (p.parent / "data" / "missions"))
    server = raw.get("server") or {}
    return ServerConfig(raw.get("mode", "mock"), drones, safety, geo, tiles, mdir,
                        server.get("host", "127.0.0.1"), int(server.get("port", 8000)))
