import tempfile
import time
from pathlib import Path

from fastapi.testclient import TestClient

from aerofleet.server.app import create_app
from aerofleet.server.config import load_config


def client():
    cfg = load_config()
    cfg.mode = "mock"
    cfg.missions_dir = Path(tempfile.mkdtemp())
    return TestClient(create_app(cfg))


def test_emergency_land_all_is_sent_and_lands_everyone():
    with client() as c:
        time.sleep(0.3)
        res = c.post("/api/v1/fleet/emergency-land").json()
        assert res["TT-02"]["ok"] and res["TT-06"]["ok"]
        assert res["TT-08"]["error"] == "not_connected"
        time.sleep(0.8)
        phases = {d["config"]["drone_id"]: d["telemetry"]["phase"] for d in c.get("/api/v1/drones").json()}
        assert phases["TT-02"] == "emergency"


def test_errors_use_code_message_details():
    with client() as c:
        r = c.get("/api/v1/drones/NOPE")
        assert r.status_code == 404 and set(r.json()) == {"code", "message", "details"}
        r = c.put("/api/v1/safety", json={"battery_warn_pct": 10, "battery_critical_pct": 20})
        assert r.status_code == 422 and "critical battery" in r.json()["message"]
        r = c.post("/api/v1/runs", json={"mission_id": "courtyard-triangle", "bindings": {}})
        assert r.status_code == 409 and r.json()["code"] == "VALIDATION_FAILED"


def test_websocket_channels_and_video():
    with client() as c:
        with c.websocket_connect("/api/v1/ws") as ws:
            chans = {ws.receive_json()["channel"] for _ in range(6)}
        assert {"telemetry", "position"} <= chans
        time.sleep(0.3)
        assert c.get("/api/v1/drones/TT-01/frame.jpg").headers["content-type"] == "image/jpeg"
        assert c.get("/api/v1/drones/TT-08/frame.jpg").status_code == 404
        assert c.get("/api/v1/config").json()["tiles"]["url"].startswith("https://")
