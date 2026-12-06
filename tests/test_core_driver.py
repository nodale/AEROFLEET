import time

from aerofleet.core import CmdError, FlightPhase, LinkStatus, to_jsonable
from aerofleet.driver.base import DriverOptions, parse_state, validate_command
from aerofleet.driver.mock import MockDrone
from aerofleet.core import DroneConfig


def test_parse_state_maps_fields_and_keeps_raw():
    raw = "mid:3;x:12;y:-4;z:80;mpry:0,0,0;pitch:1;roll:-2;yaw:45;vgx:2;vgy:0;vgz:-1;templ:60;temph:63;tof:90;h:80;bat:77;baro:103.2;time:30;agx:1.0;agy:2.0;agz:-1000.0;foo:bar;"
    s = parse_state(raw, "TT-01", 123.0)
    assert (s.mission_pad_id, s.pad_x_cm, s.pad_y_cm, s.pad_z_cm) == (3, 12, -4, 80)
    assert (s.battery_pct, s.height_cm, s.tof_cm, s.yaw_deg, s.temp_high_c) == (77, 80, 90, 45, 63)
    assert s.vgx == 20 and s.vgz == -10  # dm/s -> cm/s
    assert s.raw == raw and s.timestamp == 123.0


def test_parse_state_missing_fields_get_defaults():
    s = parse_state("bat:50;", "TT-02", 1.0)
    assert s.battery_pct == 50 and s.mission_pad_id == -1 and s.height_cm == 0


def test_validate_command_grammar():
    good = ["command", "takeoff", "up 20", "forward 500", "cw 360", "flip f", "speed 10", "go 100 0 0 50", "battery?", "port 8890 11111", "ap net pwd"]
    bad = ["", "up 19", "up 501", "cw 0", "flip x", "speed 101", "go 10 10 10 50", "fly", "takeoff now", "port 80 11111"]
    assert all(validate_command(c) for c in good)
    assert not any(validate_command(c) for c in bad)


def test_jsonable_uses_enum_values():
    d = to_jsonable({"a": LinkStatus.LOST, "b": [FlightPhase.HOVERING]})
    assert d == {"a": "lost", "b": ["hovering"]}


def _mock(**kw):
    m = MockDrone(DroneConfig("TT-09", "127.0.0.1"), DriverOptions(), time_scale=8, **kw)
    m.connect()
    return m


def test_mock_invalid_command_has_no_io():
    m = _mock()
    r = m.send("up 9000")
    assert r.error == CmdError.INVALID_COMMAND and m.command_log == []


def test_mock_takeoff_move_land():
    m = _mock()
    assert m.send("takeoff").ok and m.get_state().phase == FlightPhase.HOVERING
    assert m.send("forward 100").ok and abs(m.y - 100) < 2
    assert m.send("land").ok and m.get_state().phase == FlightPhase.GROUNDED


def test_mock_link_goes_stale_then_lost_and_fires_once():
    m = _mock()
    fired = []
    m.on_disconnect(fired.append)
    m.options = DriverOptions(stale_after_s=0.2, lost_after_s=0.5)
    m.drop_link()
    time.sleep(0.3)
    assert m.get_state().link == LinkStatus.STALE
    time.sleep(0.5)
    assert m.get_state().link == LinkStatus.LOST
    time.sleep(0.3)
    assert fired == ["TT-09"]


def test_mock_emergency_sets_phase():
    m = _mock(airborne_cm=100)
    m.send_nowait("emergency")
    assert m.get_state().phase == FlightPhase.EMERGENCY
