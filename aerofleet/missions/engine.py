"""Task C: MissionEngine runs missions over FleetAPI. One worker thread per slot; owner is "mission:<run_id>"."""
from __future__ import annotations

import logging
import math
import threading
import time
import uuid
from dataclasses import replace
from typing import Callable, Optional

from ..core import EventType
from .model import MissionEvent, MissionSpec, RunState, RunStatus, SlotProgress, SlotState
from .validate import expand_formation, resolve_target, validate

log = logging.getLogger(__name__)
TERMINAL = {RunState.COMPLETED, RunState.FAILED, RunState.ABORTED}
_FLIP = {"left": "l", "right": "r", "forward": "f", "back": "b"}


class MissionStartError(ValueError):
    def __init__(self, code: str, message: str, details: Optional[dict] = None):
        super().__init__(message)
        self.code, self.message, self.details = code, message, details or {}


class _Run:
    def __init__(self, run_id: str, spec: dict, bindings: dict[str, str]):
        self.run_id, self.spec, self.bind = run_id, spec, bindings
        self.owner = f"mission:{run_id}"
        self.state = RunState.RUNNING
        self.started_at = self.updated_at = time.time()
        self.error: Optional[str] = None
        self.slots: dict[str, SlotProgress] = {}
        self.sync: dict[str, set[str]] = {}
        self.released: set[str] = set()
        self.failed: dict[str, str] = {}
        self.lock = threading.RLock()


class MissionEngine:
    def __init__(self, fleet, poll_s: float = 0.1):
        self.fleet = fleet
        self.poll_s = poll_s
        self._runs: dict[str, _Run] = {}
        self._ev_cbs: list[Callable[[MissionEvent], None]] = []
        self._st_cbs: list[Callable[[RunStatus], None]] = []
        self._sub = fleet.subscribe({EventType.SAFETY_ACTION, EventType.LINK_LOST, EventType.EMERGENCY_LAND}, self._on_fleet_event)

    # ---- subscriptions --------------------------------------------------------------------
    def subscribe(self, cb: Callable[[MissionEvent], None]):
        self._ev_cbs.append(cb)

    def subscribe_status(self, cb: Callable[[RunStatus], None]):
        self._st_cbs.append(cb)

    def _mev(self, run: _Run, type_: str, step_id=None, slot=None, data=None):
        ev = MissionEvent(run.run_id, time.time(), type_, step_id, slot, data or {})
        for cb in list(self._ev_cbs):
            try:
                cb(ev)
            except Exception:
                log.exception("mission event subscriber failed")
        self._status(run)

    def _status(self, run: _Run):
        run.updated_at = time.time()
        st = self._pub(run)
        for cb in list(self._st_cbs):
            try:
                cb(st)
            except Exception:
                log.exception("run status subscriber failed")

    def _pub(self, run: _Run) -> RunStatus:
        with run.lock:
            return RunStatus(run.run_id, run.spec["mission_id"], run.state, run.started_at, run.updated_at, dict(run.slots), run.error)

    def _set_slot(self, run: _Run, slot: str, **kw):
        with run.lock:
            run.slots[slot] = replace(run.slots[slot], **kw)
        self._status(run)

    # ---- control --------------------------------------------------------------------------
    def active_run(self) -> Optional[_Run]:
        return next((r for r in self._runs.values() if r.state not in TERMINAL), None)

    def start(self, spec: MissionSpec | dict, bindings: dict[str, str]) -> RunStatus:
        sp = spec.model_dump() if hasattr(spec, "model_dump") else dict(spec)
        if (a := self.active_run()) is not None:
            raise MissionStartError("RUN_ACTIVE", f"Run {a.run_id} is still {a.state.value}. Abort it before starting another.")
        positions = self.fleet.positions() if hasattr(self.fleet, "positions") else None
        rep = validate(sp, bindings, self.fleet.list_drones(), self.fleet.get_safety_config(), positions)
        errs = [i for i in rep.issues if i.severity.value == "error"]
        if errs:
            raise MissionStartError("VALIDATION_FAILED", f"The mission has {len(errs)} error{'s' if len(errs) > 1 else ''}. Fix them before starting.",
                                    {"issues": [i.__dict__ | {"severity": i.severity.value} for i in errs]})
        sp = MissionSpec.model_validate(sp).model_dump()
        run = _Run(uuid.uuid4().hex[:6], sp, {s: bindings[s] for s in sp["slots"]})
        ids = [run.bind[s] for s in sp["slots"]]
        if not self.fleet.acquire(ids, run.owner):
            raise MissionStartError("LEASE_DENIED", "At least one bound drone is leased by someone else.")
        for s in sp["slots"]:
            total = sum(1 for st in sp["steps"] if s in (resolve_target(sp, st["target"]) or []))
            run.slots[s] = SlotProgress(s, run.bind[s], SlotState.IDLE, None, 0, total)
        self._runs[run.run_id] = run
        self._status(run)
        for s in sp["slots"]:
            threading.Thread(target=self._worker, args=(run, s), name=f"run:{run.run_id}:{s}", daemon=True).start()
        return self._pub(run)

    def _get(self, run_id: str) -> _Run:
        if run_id not in self._runs:
            raise KeyError(run_id)
        return self._runs[run_id]

    def get_status(self, run_id: str) -> RunStatus:
        return self._pub(self._get(run_id))

    def latest_status(self) -> Optional[RunStatus]:
        if not self._runs:
            return None
        return self._pub(max(self._runs.values(), key=lambda r: r.started_at))

    def pause(self, run_id: str) -> RunStatus:
        run = self._get(run_id)
        if run.state != RunState.RUNNING:
            raise MissionStartError("INVALID_STATE", "Only a running mission can be paused.")
        run.state = RunState.PAUSED
        self._mev(run, "paused")
        return self._pub(run)

    def resume(self, run_id: str) -> RunStatus:
        run = self._get(run_id)
        if run.state != RunState.PAUSED:
            raise MissionStartError("INVALID_STATE", "Only a paused mission can be resumed.")
        run.state = RunState.RUNNING
        self._mev(run, "resumed")
        return self._pub(run)

    def abort(self, run_id: str, land: bool = True) -> RunStatus:
        run = self._get(run_id)
        if run.state not in (RunState.RUNNING, RunState.PAUSED):
            raise MissionStartError("INVALID_STATE", "Only a running or paused mission can be aborted.")
        run.state = RunState.ABORTING
        self._status(run)
        threading.Thread(target=self._finish, args=(run, RunState.ABORTED,
                         "Aborted by operator" + (" (landing all)" if land else " (drones left hovering)"), land), daemon=True).start()
        return self._pub(run)

    def _finish(self, run: _Run, state: RunState, error: Optional[str], land: bool):
        with run.lock:
            if run.state in TERMINAL:
                return
        if land:
            self.fleet.broadcast("land", run.owner, drone_ids=list(run.bind.values()))
        with run.lock:
            for s, p in run.slots.items():
                if p.state in (SlotState.IDLE, SlotState.EXECUTING, SlotState.WAITING_BARRIER) and state != RunState.COMPLETED:
                    run.slots[s] = replace(p, state=SlotState.SKIPPED)
            run.state, run.error = state, error
        self.fleet.release(run.owner)  # release on any terminal state
        self._mev(run, "completed" if state == RunState.COMPLETED else "aborted", data={"state": state.value, "error": error})

    def _on_fleet_event(self, ev):
        for run in list(self._runs.values()):
            if run.state in TERMINAL or run.state == RunState.ABORTING:
                continue
            slot = next((s for s, d in run.bind.items() if d == ev.drone_id), None)
            if slot and slot not in run.failed:
                run.failed[slot] = f"{ev.type.value} on {ev.drone_id}"
                self._set_slot(run, slot, state=SlotState.FAILED)

    # ---- execution ------------------------------------------------------------------------
    def _halted(self, run: _Run) -> bool:
        return run.state in TERMINAL or run.state == RunState.ABORTING

    def _wait(self, run: _Run, slot: str, cond, deadline: float, tmsg: str) -> str:
        while True:
            if self._halted(run):
                return "stop"
            if slot in run.failed:
                return run.failed[slot]
            if cond():
                return "ok"
            if time.time() > deadline:
                return tmsg
            time.sleep(self.poll_s)

    def _cmd(self, run: _Run, slot: str, cmd: str, timeout: float) -> str:
        if slot in run.failed:
            return run.failed[slot]
        res = self.fleet.send(run.bind[slot], cmd, run.owner, timeout_s=timeout)
        for _ in range(20):  # the per-drone rate limit is a throttle: wait and retry
            if res.ok or res.error.value != "rejected_by_safety" or "rate limit" not in res.response:
                break
            time.sleep(1.0 / max(1.0, self.fleet.get_safety_config().command_rate_limit_hz) + 0.01)
            res = self.fleet.send(run.bind[slot], cmd, run.owner, timeout_s=timeout)
        if self._halted(run):
            return "stop"
        return "ok" if res.ok else f"“{cmd}” failed: {res.error.value}{' (' + res.response + ')' if res.response else ''}"

    def _pos(self, run: _Run, slot: str) -> tuple[float, float, float, float]:
        p = self.fleet.positions().get(run.bind[slot]) if hasattr(self.fleet, "positions") else None
        if not p:
            t = self.fleet.get_drone(run.bind[slot]).telemetry
            return 0.0, 0.0, float(t.height_cm), float(t.yaw_deg)
        return p["x_cm"], p["y_cm"], p["z_cm"], p["yaw_deg"]

    def _go_world(self, run: _Run, slot: str, dx: float, dy: float, dz: float, speed: int, timeout: float) -> str:
        """Fly a mission-frame offset, split into Tello `go` commands (body frame, ±500 cm, >20 cm on some axis)."""
        _, _, _, yaw = self._pos(run, slot)
        r = math.radians(yaw)
        fwd = dx * math.sin(r) + dy * math.cos(r)
        left = -dx * math.cos(r) + dy * math.sin(r)
        n = max(1, math.ceil(max(abs(fwd), abs(left), abs(dz)) / 500))
        for _ in range(n):
            f, l, u = round(fwd / n), round(left / n), round(dz / n)
            if max(abs(f), abs(l), abs(u)) <= 20:
                return "ok"  # already within the Tello's 20 cm dead zone
            r_ = self._cmd(run, slot, f"go {f} {l} {u} {max(10, min(100, speed))}", timeout)
            if r_ != "ok":
                return r_
        return "ok"

    def _perform(self, run: _Run, slot: str, st: dict) -> str:
        a, to = st["action"], float(st["timeout_s"])
        t = a["type"]
        if t == "takeoff":
            snap = self.fleet.get_drone(run.bind[slot]).telemetry
            return "ok" if snap.height_cm > 20 else self._cmd(run, slot, "takeoff", to)
        if t == "land":
            return self._cmd(run, slot, "land", to)
        if t == "move":
            return self._cmd(run, slot, f"{a['direction']} {a['distance_cm']}", to)
        if t == "go":
            o = a["offset"]
            return self._go_world(run, slot, o["x"], o["y"], o["z"], a["speed_cms"], to)
        if t == "rotate":
            return self._cmd(run, slot, f"{a['direction']} {a['degrees']}", to)
        if t == "flip":
            return self._cmd(run, slot, f"flip {_FLIP[a['direction']]}", to)
        if t == "set_speed":
            return self._cmd(run, slot, f"speed {a['speed_cms']}", to)
        if t == "hover":
            until = time.time() + a["duration_s"]
            return self._wait(run, slot, lambda: time.time() >= until, max(time.time() + to, until + 1), f"timed out after {to} s")
        if t == "formation":
            members = resolve_target(run.spec, st["target"])
            goal = expand_formation(a, members)[slot]
            x, y, z, _ = self._pos(run, slot)
            return self._go_world(run, slot, goal.x - x, goal.y - y, (goal.z - z) if goal.z else 0, a["speed_cms"], to)
        if t == "barrier":
            parts = sorted({s for p in a["participants"] for s in (resolve_target(run.spec, p) or [])})
            return self._sync(run, "b:" + a["barrier_id"], parts, slot, float(a.get("timeout_s", 60)), True)
        return f"unknown action {t}"

    def _sync(self, run: _Run, key: str, members: list[str], slot: str, timeout: float, barrier: bool) -> str:
        with run.lock:
            arrived = run.sync.setdefault(key, set())
            arrived.add(slot)
        bid = key[2:]
        if barrier:
            self._set_slot(run, slot, state=SlotState.WAITING_BARRIER)
            self._mev(run, "barrier_reached", slot=slot, data={"barrier_id": bid})
        r = self._wait(run, slot, lambda: all(m in arrived for m in members), time.time() + timeout,
                       f"barrier “{bid}” timed out after {timeout} s" if barrier else f"timed out waiting for {', '.join(m for m in members if m not in arrived)}")
        if r == "ok" and barrier:
            with run.lock:
                first = key not in run.released
                run.released.add(key)
            if first:
                self._mev(run, "barrier_released", data={"barrier_id": bid})
            self._set_slot(run, slot, state=SlotState.EXECUTING)
        return r

    def _worker(self, run: _Run, slot: str):
        sp = run.spec
        mine = [st for st in sp["steps"] if slot in (resolve_target(sp, st["target"]) or [])]
        for st in mine:
            while run.state == RunState.PAUSED:  # pause never interrupts an in-flight command
                time.sleep(self.poll_s)
            if self._halted(run) or slot in run.failed:
                break
            self._set_slot(run, slot, state=SlotState.EXECUTING, current_step_id=st["step_id"])
            self._mev(run, "step_started", st["step_id"], slot)
            r = self._perform(run, slot, st)
            members = resolve_target(sp, st["target"]) or []
            if r == "ok" and len(members) > 1 and st["action"]["type"] != "barrier":
                r = self._sync(run, "s:" + st["step_id"], members, slot, float(st["timeout_s"]), False)
            if r == "stop":
                return
            if r != "ok":
                self._mev(run, "step_failed", st["step_id"], slot, {"reason": r})
                safety = slot in run.failed
                if st["on_fail"] == "skip" and not safety:
                    with run.lock:
                        p = run.slots[slot]
                        run.slots[slot] = replace(p, steps_done=p.steps_done + 1)
                    continue
                self._set_slot(run, slot, state=SlotState.FAILED)
                if st["on_fail"] == "skip":
                    self._check_done(run)
                    return
                self._finish(run, RunState.FAILED, f"Step “{st['step_id']}” failed on {slot} ({run.bind[slot]}): {r}. on_fail={st['on_fail']}.",
                             land=st["on_fail"] == "land_all")
                return
            with run.lock:
                p = run.slots[slot]
                run.slots[slot] = replace(p, steps_done=p.steps_done + 1)
            self._mev(run, "step_done", st["step_id"], slot)
        if slot not in run.failed and not self._halted(run):
            self._set_slot(run, slot, state=SlotState.DONE, current_step_id=None)
        self._check_done(run)

    def _check_done(self, run: _Run):
        if self._halted(run):
            return
        states = [p.state for p in run.slots.values()]
        if all(s in (SlotState.DONE, SlotState.FAILED, SlotState.SKIPPED) for s in states):
            failed = SlotState.FAILED in states
            self._finish(run, RunState.FAILED if failed else RunState.COMPLETED, "One or more slots failed." if failed else None, False)
