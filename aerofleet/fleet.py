"""Task B: Fleet manager and safety supervisor implementing FleetAPI."""
from __future__ import annotations

import logging
import math
import queue
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from typing import Callable, Optional, Protocol

from .core import (CmdError, CommandResult, DroneConfig, DroneSnapshot, Event, EventType, FlightPhase, LinkStatus,
                   SafetyConfig, Severity, TelemetryState, VideoFrame)
from .driver.base import DroneInterface, validate_command

log = logging.getLogger(__name__)


class Subscription(Protocol):
    def cancel(self) -> None: ...


class _Sub:
    def __init__(self, fleet: "Fleet", types, cb):
        self.fleet, self.types, self.cb = fleet, types, cb

    def cancel(self) -> None:
        with self.fleet._sub_lock:
            if self in self.fleet._subs:
                self.fleet._subs.remove(self)


@dataclass
class _Entry:
    cfg: DroneConfig
    drv: DroneInterface
    home: tuple[float, float] = (0.0, 0.0)
    owner: Optional[str] = None
    armed: dict = field(default_factory=dict)
    flags: tuple[str, ...] = ()
    last_cmd: float = 0.0
    state: Optional[TelemetryState] = None
    pos: list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])  # x, y, z, yaw (mission frame, cm/deg)
    pos_src: str = "home"
    yaw0: Optional[float] = None


class Fleet:
    """Turns N drones into one managed system and keeps them safe, no matter what is commanding them."""

    def __init__(self, drone_factory: Callable[[DroneConfig], DroneInterface], safety: SafetyConfig = SafetyConfig(),
                 pads: Optional[dict[int, tuple[float, float]]] = None, safety_hz: float = 10.0):
        self._factory = drone_factory
        self._safety = safety
        self._pads = pads or {}
        self._drones: dict[str, _Entry] = {}
        self._lock = threading.RLock()  # short critical sections only; never held across I/O
        self._events: list[Event] = []
        self._subs: list[_Sub] = []
        self._sub_lock = threading.Lock()
        self._evq: "queue.Queue[Event]" = queue.Queue()
        self._pool = ThreadPoolExecutor(max_workers=32, thread_name_prefix="fleet")
        self._stop = threading.Event()
        self._period = 1.0 / safety_hz
        threading.Thread(target=self._dispatch, name="fleet:events", daemon=True).start()
        threading.Thread(target=self._safety_loop, name="fleet:safety", daemon=True).start()

    # ---- drones ---------------------------------------------------------------------------
    def add_drone(self, cfg: DroneConfig, home: tuple[float, float] = (0.0, 0.0)) -> DroneSnapshot:
        drv = self._factory(cfg)
        e = _Entry(cfg, drv, home=home, pos=[home[0], home[1], 0.0, 0.0])
        with self._lock:
            if cfg.drone_id in self._drones:
                raise ValueError(f"{cfg.drone_id} is already in the fleet")
            self._drones[cfg.drone_id] = e
        drv.on_disconnect(lambda _id: None)  # link loss is handled by the safety loop
        res = drv.connect()
        self._emit(EventType.DRONE_ADDED, Severity.INFO, cfg.drone_id,
                   f"{cfg.drone_id} added at {cfg.ip}" + ("" if res.ok else f" but did not answer ({res.error.value})"))
        return self.get_drone(cfg.drone_id)

    def remove_drone(self, drone_id: str) -> None:
        with self._lock:
            e = self._drones.pop(drone_id)
        e.drv.disconnect()
        self._emit(EventType.DRONE_REMOVED, Severity.INFO, drone_id, f"{drone_id} removed")

    def _entry(self, drone_id: str) -> _Entry:
        with self._lock:
            return self._drones[drone_id]  # KeyError if unknown

    def _snap(self, e: _Entry) -> DroneSnapshot:
        st = e.state or e.drv.get_state()
        return DroneSnapshot(e.cfg, st, e.owner, e.flags)

    def list_drones(self) -> list[DroneSnapshot]:
        with self._lock:
            entries = list(self._drones.values())
        return [self._snap(e) for e in sorted(entries, key=lambda e: e.cfg.drone_id)]

    def get_drone(self, drone_id: str) -> DroneSnapshot:
        return self._snap(self._entry(drone_id))

    def drones_in_group(self, group: str) -> list[str]:
        with self._lock:
            return [i for i, e in self._drones.items() if group in e.cfg.groups]

    def get_frame(self, drone_id: str) -> Optional[VideoFrame]:
        return self._entry(drone_id).drv.get_latest_frame()

    def driver(self, drone_id: str) -> DroneInterface:
        return self._entry(drone_id).drv

    # ---- commands -------------------------------------------------------------------------
    def send(self, drone_id: str, cmd: str, owner: str, timeout_s: float = 7.0) -> CommandResult:
        e = self._entry(drone_id)
        now = time.time()
        if not validate_command(cmd):  # invalid commands never reach the drone or the rate limiter
            return e.drv.send(cmd, timeout_s=timeout_s, retries=0)
        with self._lock:
            if e.owner is not None and e.owner != owner:
                res = CommandResult(False, cmd, f"leased by {e.owner}", CmdError.NOT_OWNER, 0.0, 0, now)
            elif cmd not in ("land", "emergency") and now - e.last_cmd < 1.0 / self._safety.command_rate_limit_hz:
                res = CommandResult(False, cmd, f"rate limit {self._safety.command_rate_limit_hz} Hz", CmdError.REJECTED_BY_SAFETY, 0.0, 0, now)
            else:
                e.last_cmd = now
                res = None
        if res is None:
            res = e.drv.send(cmd, timeout_s=timeout_s, retries=2)
        if not res.ok:
            self._emit(EventType.COMMAND_FAILED, Severity.WARNING, drone_id,
                       f"{drone_id} “{cmd}” failed: {res.error.value}" + (f" ({res.response})" if res.response else ""),
                       {"cmd": cmd, "error": res.error.value, "owner": owner})
        return res

    def broadcast(self, cmd: str, owner: str, group: Optional[str] = None,
                  drone_ids: Optional[list[str]] = None) -> dict[str, CommandResult]:
        with self._lock:
            ids = drone_ids if drone_ids is not None else (
                self.drones_in_group(group) if group else list(self._drones))
        futs = {i: self._pool.submit(self.send, i, cmd, owner) for i in ids}
        return {i: f.result() for i, f in futs.items()}

    def acquire(self, drone_ids: list[str], owner: str) -> bool:
        with self._lock:
            for i in drone_ids:
                e = self._drones.get(i)
                if e is None or (e.owner is not None and e.owner != owner):
                    return False
            for i in drone_ids:
                self._drones[i].owner = owner
        self._emit(EventType.LEASE_ACQUIRED, Severity.INFO, None, f"{owner} leased {', '.join(drone_ids)}",
                   {"owner": owner, "drone_ids": list(drone_ids)})
        return True

    def release(self, owner: str) -> None:
        with self._lock:
            ids = [i for i, e in self._drones.items() if e.owner == owner]
            for i in ids:
                self._drones[i].owner = None
        if ids:
            self._emit(EventType.LEASE_RELEASED, Severity.INFO, None, f"{owner} released {', '.join(ids)}",
                       {"owner": owner, "drone_ids": ids})

    def emergency_land(self) -> dict[str, CommandResult]:
        """send_nowait("emergency") to every drone in parallel; returns in < 1 s even if a driver hangs."""
        with self._lock:
            entries = list(self._drones.values())
        t0, results = time.time(), {}
        done: dict[str, threading.Event] = {}
        for e in entries:
            ev = threading.Event()
            done[e.cfg.drone_id] = ev
            def fire(e=e, ev=ev):
                try:
                    e.drv.send_nowait("emergency")
                finally:
                    ev.set()
            threading.Thread(target=fire, daemon=True).start()
        for e in entries:
            i = e.cfg.drone_id
            left = max(0.0, 0.8 - (time.time() - t0))
            ok = done[i].wait(left)
            connected = (e.state.link if e.state else LinkStatus.CONNECTED) != LinkStatus.DISCONNECTED
            if ok and connected:
                results[i] = CommandResult(True, "emergency", "sent", CmdError.NONE, (time.time() - t0) * 1000, 1, t0)
                self._emit(EventType.EMERGENCY_LAND, Severity.CRITICAL, i, f"{i} motors stopped by Emergency land all")
            else:
                results[i] = CommandResult(False, "emergency", "", CmdError.TIMEOUT if connected else CmdError.NOT_CONNECTED,
                                           (time.time() - t0) * 1000, 1, t0)
        return results

    # ---- safety ---------------------------------------------------------------------------
    def get_safety_config(self) -> SafetyConfig:
        return self._safety

    def set_safety_config(self, cfg: SafetyConfig) -> None:
        self._safety = cfg

    def _safety_loop(self):
        while not self._stop.is_set():
            t0 = time.time()
            with self._lock:
                entries = list(self._drones.values())
            for e in entries:
                try:
                    self._check(e, t0)
                except Exception:  # pragma: no cover - never let the loop die
                    log.exception("safety check failed for %s", e.cfg.drone_id)
            time.sleep(max(0.0, self._period - (time.time() - t0)))

    def _check(self, e: _Entry, now: float):
        st = e.drv.get_state()
        prev = e.state
        e.state = st
        self._track_position(e, st, prev)
        if st.link in (LinkStatus.DISCONNECTED, LinkStatus.CONNECTING):
            e.flags = ()
            return
        c = self._safety
        radius = math.hypot(e.pos[0], e.pos[1])
        cond = {
            "battery_low": st.battery_pct <= c.battery_warn_pct,
            "battery_critical": st.battery_pct <= c.battery_critical_pct,
            "temp_high": st.temp_high_c >= c.temp_max_c,
            "link_lost": st.link == LinkStatus.LOST,
            "geofence": st.height_cm > c.max_height_cm or (c.max_pad_radius_cm is not None and radius > c.max_pad_radius_cm),
        }
        e.flags = tuple(k for k, v in cond.items() if v)
        air = st.height_cm > 1 or st.phase in (FlightPhase.HOVERING, FlightPhase.MOVING, FlightPhase.TAKING_OFF)
        for k, on in cond.items():
            armed = e.armed.get(k)
            if armed is None:
                e.armed[k] = not on  # conditions present at start-up do not fire
                continue
            if on and armed:
                e.armed[k] = False
                self._fire(k, e, st, air, radius)
            elif not on and not armed:
                e.armed[k] = True  # re-arm after the condition clears
                if k == "link_lost":
                    self._emit(EventType.LINK_RESTORED, Severity.INFO, e.cfg.drone_id, f"{e.cfg.drone_id} link restored")

    def _fire(self, k: str, e: _Entry, st: TelemetryState, air: bool, radius: float):
        c, i = self._safety, e.cfg.drone_id
        if k == "battery_low":
            self._emit(EventType.BATTERY_LOW, Severity.WARNING, i, f"{i} battery at {st.battery_pct}% (warning at {c.battery_warn_pct}%)",
                       {"battery_pct": st.battery_pct})
        elif k == "battery_critical":
            self._emit(EventType.BATTERY_CRITICAL, Severity.CRITICAL, i, f"{i} battery critical at {st.battery_pct}%", {"battery_pct": st.battery_pct})
            self._act(e, "land", "battery critical", air)
        elif k == "temp_high":
            self._emit(EventType.TEMP_HIGH, Severity.CRITICAL, i, f"{i} at {st.temp_high_c} °C (limit {c.temp_max_c} °C)", {"temp_high_c": st.temp_high_c})
            self._act(e, "land", "temperature", air)
        elif k == "link_lost":
            self._emit(EventType.LINK_LOST, Severity.CRITICAL, i, f"{i} link lost: no state for {c.link_lost_s} s")
            self._act(e, c.link_lost_action, "link lost", air)
        elif k == "geofence":
            self._emit(EventType.GEOFENCE_BREACH, Severity.CRITICAL, i,
                       f"{i} left the geofence ({st.height_cm} cm high, {round(radius)} cm out)", {"height_cm": st.height_cm, "radius_cm": round(radius)})
            self._act(e, "land", "geofence", air)

    def _act(self, e: _Entry, action: str, why: str, air: bool):
        if not air or action == "none":
            return
        e.drv.send_nowait("land" if action == "land" else "stop")
        self._emit(EventType.SAFETY_ACTION, Severity.CRITICAL, e.cfg.drone_id,
                   f"Safety {'landed' if action == 'land' else 'held'} {e.cfg.drone_id}: {why}", {"action": action, "reason": why})

    # ---- positions (extension: not part of the frozen Core) ---------------------------------
    def _track_position(self, e: _Entry, st: TelemetryState, prev: Optional[TelemetryState]):
        getp = getattr(e.drv, "get_position", None)
        if callable(getp):
            p = getp()
            e.pos, e.pos_src = [p["x_cm"], p["y_cm"], p["z_cm"], p["yaw_deg"]], p.get("source", "driver")
            return
        if st.link == LinkStatus.DISCONNECTED:
            return
        if e.yaw0 is None:
            e.yaw0 = float(st.yaw_deg)  # Tello yaw is relative to power-on; assume it faces mission +y at start
        yaw = (st.yaw_deg - e.yaw0) % 360
        if st.mission_pad_id > 0 and st.mission_pad_id in self._pads:
            px, py = self._pads[st.mission_pad_id]
            e.pos, e.pos_src = [px + st.pad_x_cm, py + st.pad_y_cm, float(st.height_cm), yaw], "mission_pad"
            return
        dt = (st.timestamp - prev.timestamp) if prev else 0.0
        if 0 < dt < 1.0:  # dead-reckon from body-frame ground speed (vgx forward, vgy right)
            r = math.radians(yaw)
            e.pos[0] += (st.vgx * math.sin(r) + st.vgy * math.cos(r)) * dt
            e.pos[1] += (st.vgx * math.cos(r) - st.vgy * math.sin(r)) * dt
        e.pos[2], e.pos[3], e.pos_src = float(st.height_cm), yaw, "dead_reckoning"
        if st.height_cm <= 1 and st.phase == FlightPhase.GROUNDED and prev is None:
            e.pos[0], e.pos[1] = e.home

    def positions(self) -> dict[str, dict]:
        with self._lock:
            entries = list(self._drones.values())
        return {e.cfg.drone_id: {"x_cm": round(e.pos[0], 1), "y_cm": round(e.pos[1], 1), "z_cm": round(e.pos[2], 1),
                                 "yaw_deg": round(e.pos[3], 1), "source": e.pos_src, "home": list(e.home)} for e in entries}

    # ---- events ---------------------------------------------------------------------------
    def _emit(self, type_: EventType, sev: Severity, drone_id: Optional[str], msg: str, data: Optional[dict] = None):
        ev = Event(f"ev-{uuid.uuid4().hex[:10]}", type_, sev, time.time(), drone_id, msg, data or {})
        with self._lock:
            self._events.append(ev)
            if len(self._events) > 2000:
                del self._events[:500]
        self._evq.put(ev)

    def _dispatch(self):  # separate thread: a slow subscriber cannot block safety
        while not self._stop.is_set():
            ev = self._evq.get()
            with self._sub_lock:
                subs = list(self._subs)
            for s in subs:
                if s.types is None or ev.type in s.types:
                    try:
                        s.cb(ev)
                    except Exception:
                        log.exception("event subscriber failed")

    def subscribe(self, types: Optional[set[EventType]], cb: Callable[[Event], None]) -> Subscription:
        s = _Sub(self, types, cb)
        with self._sub_lock:
            self._subs.append(s)
        return s

    def recent_events(self, limit: int = 200) -> list[Event]:
        with self._lock:
            return list(reversed(self._events[-limit:]))

    def close(self):
        self._stop.set()
        with self._lock:
            entries = list(self._drones.values())
        for e in entries:
            e.drv.disconnect()
            if hasattr(e.drv, "close"):
                e.drv.close()
