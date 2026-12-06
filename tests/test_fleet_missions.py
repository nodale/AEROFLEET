import json
import time
from pathlib import Path

import pytest

from aerofleet.core import CmdError, DroneConfig, EventType, SafetyConfig
from aerofleet.driver.mock import MockDrone
from aerofleet.fleet import Fleet
from aerofleet.missions.engine import MissionEngine
from aerofleet.missions.model import MissionParseError, export_json_schema, load_mission, parse_mission
from aerofleet.missions.validate import validate

SAMPLES = Path(__file__).resolve().parents[1] / "aerofleet" / "missions" / "samples"
HOMES = {"A": (-120, 0), "B": (0, 0), "C": (120, 0), "D": (0, -150)}


def make_fleet(**overrides):
    def factory(cfg):
        return MockDrone(cfg, home=HOMES[cfg.drone_id], time_scale=6, **overrides.get(cfg.drone_id, {}))
    f = Fleet(factory, SafetyConfig(command_rate_limit_hz=50))
    for i in HOMES:
        f.add_drone(DroneConfig(i, f"10.0.0.{len(i)}", groups=("g",)), HOMES[i])
    time.sleep(0.25)
    return f


def wait_for(pred, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(0.05)
    return False


@pytest.fixture
def fleet():
    f = make_fleet()
    yield f
    f.close()


def test_battery_rules_fire_once_and_rearm(fleet):
    got = []
    fleet.subscribe({EventType.BATTERY_LOW, EventType.BATTERY_CRITICAL, EventType.SAFETY_ACTION}, got.append)
    d = fleet.driver("A")
    d.send("takeoff")
    d.set_battery(20)
    assert wait_for(lambda: any(e.type == EventType.BATTERY_LOW for e in got))
    d.set_battery(10)
    assert wait_for(lambda: any(e.type == EventType.SAFETY_ACTION for e in got))
    time.sleep(0.4)
    assert [e.type for e in got].count(EventType.BATTERY_LOW) == 1
    assert [e.type for e in got].count(EventType.BATTERY_CRITICAL) == 1
    d.set_battery(80)  # clears -> re-arms
    time.sleep(0.3)
    d.set_battery(20)
    assert wait_for(lambda: [e.type for e in got].count(EventType.BATTERY_LOW) == 2)


def test_link_lost_lands_and_restores(fleet):
    got = []
    fleet.subscribe(None, got.append)
    d = fleet.driver("B")
    d.send("takeoff")
    d.options = d.options.__class__(stale_after_s=0.2, lost_after_s=0.5)
    d.drop_link()
    assert wait_for(lambda: any(e.type == EventType.LINK_LOST for e in got))
    d.restore_link()
    assert wait_for(lambda: any(e.type == EventType.LINK_RESTORED for e in got))


def test_leases_and_rate_limit(fleet):
    assert fleet.acquire(["A", "B"], "mission:x")
    assert not fleet.acquire(["B", "C"], "mission:y")  # all-or-nothing
    assert fleet.get_drone("C").controlled_by is None
    assert fleet.send("A", "battery?", "operator").error == CmdError.NOT_OWNER
    assert fleet.send("C", "battery?", "anyone").ok  # unleased accepts anyone
    fleet.set_safety_config(SafetyConfig(command_rate_limit_hz=1))
    fleet.send("D", "battery?", "op")
    assert fleet.send("D", "battery?", "op").error == CmdError.REJECTED_BY_SAFETY
    fleet.release("mission:x")
    assert fleet.get_drone("A").controlled_by is None


def test_emergency_land_under_1s_with_blocked_drone(fleet):
    fleet.driver("C").block_sends(True)
    fleet.driver("C").send_nowait = lambda cmd: time.sleep(30)  # a driver that hangs forever
    t0 = time.time()
    res = fleet.emergency_land()
    assert time.time() - t0 < 1.0
    assert res["A"].ok and res["B"].ok and not res["C"].ok
    fleet.driver("C").block_sends(False)


def test_validator_reports_each_code(fleet):
    spec = json.loads((SAMPLES / "courtyard-triangle.json").read_text())
    rep = validate(spec, {"lead": "A", "left": "B"}, fleet.list_drones(), fleet.get_safety_config(), fleet.positions())
    codes = {i.code for i in rep.issues}
    assert {"UNBOUND_SLOT", "PARAM_RANGE", "GEOFENCE"} <= codes and not rep.ok
    spec["steps"][4]["action"]["distance_cm"] = 150
    spec["steps"].insert(0, dict(spec["steps"][0]))
    spec["steps"].append({"step_id": "x", "target": {"kind": "slot", "value": "ghost"}, "action": {"type": "hover", "duration_s": 1}})
    spec["steps"] = [s for s in spec["steps"] if s["step_id"] != "down"]
    rep = validate(spec, {"lead": "A", "left": "B", "right": "C"}, fleet.list_drones(), fleet.get_safety_config(), fleet.positions())
    codes = {i.code for i in rep.issues}
    assert {"DUPLICATE_STEP_ID", "UNKNOWN_SLOT", "NO_LAND_AT_END"} <= codes
    bad = {"mission_id": "m", "name": "m", "slots": ["a", "b"], "steps": [
        {"step_id": "go", "target": {"kind": "slot", "value": "a"}, "action": {"type": "move", "direction": "up", "distance_cm": 50}},
        {"step_id": "bar", "target": {"kind": "slot", "value": "a"}, "action": {"type": "barrier", "barrier_id": "q", "participants": [{"kind": "all"}]}}]}
    codes = {i.code for i in validate(bad, {"a": "A", "b": "B"}, fleet.list_drones(), fleet.get_safety_config()).issues}
    assert {"NO_TAKEOFF_BEFORE_MOVE", "BARRIER_UNREACHABLE"} <= codes


def test_mission_parse_error_has_field_and_line():
    with pytest.raises(MissionParseError) as e:
        parse_mission('{\n "mission_id": "x",\n "name": "n",\n "slots": [],\n "steps": [{"step_id": 1}]\n}')
    assert e.value.field and e.value.field.startswith("steps")
    assert "properties" in export_json_schema()
    assert load_mission(SAMPLES / "hangar-grid.json").mission_id == "hangar-grid"


def test_formation_mission_runs_to_completion_and_releases_lease(fleet):
    eng = MissionEngine(fleet)
    events = []
    eng.subscribe(events.append)
    spec = json.loads((SAMPLES / "courtyard-triangle.json").read_text())
    spec["steps"][4]["action"]["distance_cm"] = 150
    st = eng.start(spec, {"lead": "B", "left": "A", "right": "C"})
    assert wait_for(lambda: eng.get_status(st.run_id).state.value in ("completed", "failed", "aborted"), 60)
    final = eng.get_status(st.run_id)
    assert final.state.value == "completed", final.error
    # no slot passes the barrier before it is released
    rel = next(i for i, e in enumerate(events) if e.type == "barrier_released")
    reached = [i for i, e in enumerate(events) if e.type == "barrier_reached"]
    turn_starts = [i for i, e in enumerate(events) if e.type == "step_started" and e.step_id == "turn"]
    assert len(reached) == 3 and all(r < rel for r in reached) and all(t > rel for t in turn_starts)
    assert all(fleet.get_drone(d).controlled_by is None for d in "ABC")
    assert all(fleet.get_drone(d).telemetry.height_cm == 0 for d in "ABC")


def test_pause_resume_abort_releases_lease(fleet):
    eng = MissionEngine(fleet)
    spec = json.loads((SAMPLES / "hangar-grid.json").read_text())
    st = eng.start(spec, {"a": "A", "b": "B", "c": "D", "d": "C"})
    time.sleep(0.3)
    assert eng.pause(st.run_id).state.value == "paused"
    assert eng.resume(st.run_id).state.value == "running"
    eng.abort(st.run_id, land=True)
    assert wait_for(lambda: eng.get_status(st.run_id).state.value == "aborted", 30)
    assert all(fleet.get_drone(d).controlled_by is None for d in "ABCD")
