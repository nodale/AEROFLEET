"""control_server: wires drivers (A) into Fleet (B) and MissionEngine (C) and exposes the Task D HTTP/WebSocket API.

Run:  python -m aerofleet.server            (reads fleet.yaml; mode: mock | tello)
UI:   http://127.0.0.1:8000/
"""
from __future__ import annotations

import asyncio
import io
import json
import logging
import shutil
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Optional

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.concurrency import run_in_threadpool
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

from ..core import SafetyConfig, to_jsonable
from ..driver.mock import MockDrone
from ..fleet import Fleet
from ..missions.engine import MissionEngine, MissionStartError
from ..missions.model import export_json_schema
from ..missions.validate import validate
from .config import ServerConfig, load_config

log = logging.getLogger(__name__)
WEB_DIR = Path(__file__).resolve().parents[1] / "web"
SAMPLES_DIR = Path(__file__).resolve().parents[1] / "missions" / "samples"


class ApiError(Exception):
    def __init__(self, status: int, code: str, message: str, details: Optional[dict] = None):
        self.status, self.code, self.message, self.details = status, code, message, details or {}


class Hub:
    """WebSocket fan-out. Messages are {channel, ts, data}."""

    def __init__(self):
        self.clients: set[asyncio.Queue] = set()
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.drop_until = 0.0
        self.sockets: set[WebSocket] = set()

    def publish(self, channel: str, data: Any):
        msg = json.dumps({"channel": channel, "ts": time.time(), "data": data})
        for q in list(self.clients):
            if q.qsize() < 500:
                q.put_nowait(msg)

    def publish_threadsafe(self, channel: str, data: Any):
        if self.loop is not None and not self.loop.is_closed():
            self.loop.call_soon_threadsafe(self.publish, channel, data)


def _jpeg(bgr) -> bytes:
    from PIL import Image  # Pillow ships with djitellopy

    buf = io.BytesIO()
    Image.fromarray(bgr[..., ::-1]).save(buf, format="JPEG", quality=72)
    return buf.getvalue()


def create_app(cfg: Optional[ServerConfig] = None) -> FastAPI:
    cfg = cfg or load_config()
    hub = Hub()
    S: dict[str, Any] = {"run_dirty": False, "run": None}

    def factory(dc):
        entry = next(e for e in cfg.drones if e.config.drone_id == dc.drone_id)
        if cfg.mode == "tello":
            from ..driver.tello import TelloDrone
            return TelloDrone(dc)
        sim = entry.sim
        return MockDrone(dc, home=entry.home, pad_id=entry.pad_id, battery=sim.get("battery", 100),
                         airborne_cm=sim.get("airborne_cm", 0), online=sim.get("online", True))

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        hub.loop = asyncio.get_running_loop()
        fleet = Fleet(factory, cfg.safety, pads={e.pad_id: e.home for e in cfg.drones})
        fleet.subscribe(None, lambda ev: hub.publish_threadsafe("event", to_jsonable(ev)))
        await asyncio.gather(*[run_in_threadpool(fleet.add_drone, e.config, e.home) for e in cfg.drones])
        engine = MissionEngine(fleet)
        engine.subscribe(lambda ev: hub.publish_threadsafe("mission_event", to_jsonable(ev)))

        def on_status(st):
            S["run"], S["run_dirty"] = st, True
        engine.subscribe_status(on_status)
        cfg.missions_dir.mkdir(parents=True, exist_ok=True)
        if not any(cfg.missions_dir.glob("*.json")):
            for f in SAMPLES_DIR.glob("*.json"):
                shutil.copy(f, cfg.missions_dir / f.name)
        app.state.fleet, app.state.engine = fleet, engine
        task = asyncio.create_task(broadcaster(fleet))
        try:
            yield
        finally:
            task.cancel()
            fleet.close()

    async def broadcaster(fleet: Fleet):
        while True:
            await asyncio.sleep(0.2)  # telemetry at 5 Hz; run_status on change, max 5 Hz
            if not hub.clients:
                continue
            try:
                snaps = fleet.list_drones()
                hub.publish("telemetry", {s.config.drone_id: to_jsonable(s.telemetry) for s in snaps})
                hub.publish("position", fleet.positions())
                hub.publish("snapshot", {s.config.drone_id: {"controlled_by": s.controlled_by, "safety_flags": list(s.safety_flags)} for s in snaps})
                if S["run_dirty"]:
                    S["run_dirty"] = False
                    hub.publish("run_status", to_jsonable(S["run"]))
            except Exception:  # pragma: no cover
                log.exception("broadcast failed")

    app = FastAPI(title="AEROFLEET control server", version="0.1.0", lifespan=lifespan)

    @app.exception_handler(ApiError)
    async def _api_err(_: Request, e: ApiError):
        return JSONResponse({"code": e.code, "message": e.message, "details": e.details}, status_code=e.status)

    @app.exception_handler(MissionStartError)
    async def _mission_err(_: Request, e: MissionStartError):
        return JSONResponse({"code": e.code, "message": e.message, "details": e.details}, status_code=409)

    def fleet(request: Request) -> Fleet:
        return request.app.state.fleet

    def engine(request: Request) -> MissionEngine:
        return request.app.state.engine

    def drone_or_404(request: Request, drone_id: str):
        try:
            return fleet(request).get_drone(drone_id)
        except KeyError:
            raise ApiError(404, "NOT_FOUND", f"No drone called {drone_id}.")

    api = "/api/v1"

    # ---- drones ----
    @app.get(f"{api}/drones")
    def list_drones(request: Request):
        return to_jsonable(fleet(request).list_drones())

    @app.get(f"{api}/drones/{{drone_id}}")
    def get_drone(request: Request, drone_id: str):
        return to_jsonable(drone_or_404(request, drone_id))

    @app.post(f"{api}/drones/{{drone_id}}/commands")
    def command(request: Request, drone_id: str, body: dict):
        drone_or_404(request, drone_id)
        cmd = str(body.get("cmd", "")).strip()
        if not cmd:
            raise ApiError(400, "BAD_REQUEST", "Send a command in the “cmd” field.")
        return to_jsonable(fleet(request).send(drone_id, cmd, owner=str(body.get("owner") or "operator")))

    @app.get(f"{api}/drones/{{drone_id}}/frame.jpg")
    def frame_jpg(request: Request, drone_id: str):
        drone_or_404(request, drone_id)
        fr = fleet(request).get_frame(drone_id)
        if fr is None:
            raise ApiError(404, "NO_FRAME", f"{drone_id} has not sent any video yet.")
        return Response(_jpeg(fr.image), media_type="image/jpeg",
                        headers={"Cache-Control": "no-store", "X-Frame-Id": str(fr.frame_id), "X-Frame-Age": f"{time.time() - fr.timestamp:.3f}"})

    @app.get(f"{api}/drones/{{drone_id}}/video.mjpeg")
    async def video_mjpeg(request: Request, drone_id: str):
        drone_or_404(request, drone_id)
        fl = fleet(request)

        async def gen():
            last = -1
            while not await request.is_disconnected():
                fr = fl.get_frame(drone_id)
                if fr is not None and fr.frame_id != last:
                    last = fr.frame_id
                    jpg = await run_in_threadpool(_jpeg, fr.image)
                    yield b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n"
                await asyncio.sleep(1 / 15)
        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")

    @app.post(f"{api}/fleet/emergency-land")
    def emergency_land(request: Request):
        res = fleet(request).emergency_land()
        eng = engine(request)
        if (run := eng.active_run()) is not None:
            run.failed.update({s: "emergency land" for s in run.bind})
        return to_jsonable(res)

    # ---- safety ----
    @app.get(f"{api}/safety")
    def get_safety(request: Request):
        return to_jsonable(fleet(request).get_safety_config())

    @app.put(f"{api}/safety")
    def put_safety(request: Request, body: dict):
        try:
            cfg_new = SafetyConfig(**{k: v for k, v in body.items() if k in SafetyConfig.__dataclass_fields__})
        except TypeError as e:
            raise ApiError(422, "INVALID_SAFETY", str(e))
        bad = []
        if not cfg_new.battery_critical_pct < cfg_new.battery_warn_pct:
            bad.append("critical battery must be below the warning level")
        if not cfg_new.link_stale_s < cfg_new.link_lost_s:
            bad.append("stale time must be shorter than lost time")
        if not 30 <= cfg_new.max_height_cm <= 1000:
            bad.append("ceiling must be 30–1000 cm")
        if cfg_new.command_rate_limit_hz <= 0:
            bad.append("rate limit must be above 0 Hz")
        if cfg_new.link_lost_action not in ("land", "hover", "none"):
            bad.append("link-lost action must be land, hover or none")
        if bad:
            raise ApiError(422, "INVALID_SAFETY", "Not applied: " + "; ".join(bad) + ".", {"problems": bad})
        fleet(request).set_safety_config(cfg_new)
        return to_jsonable(cfg_new)

    # ---- missions ----
    def mpath(mid: str) -> Path:
        if not mid or any(c in mid for c in "/\\.") or len(mid) > 80:
            raise ApiError(400, "BAD_ID", "Mission ids may not contain slashes or dots.")
        return cfg.missions_dir / f"{mid}.json"

    def load_mission_dict(mid: str) -> dict:
        p = mpath(mid)
        if not p.exists():
            raise ApiError(404, "NOT_FOUND", f"Mission {mid} not found. Save it first.")
        return json.loads(p.read_text())

    @app.get(f"{api}/missions")
    def list_missions():
        out = []
        for p in sorted(cfg.missions_dir.glob("*.json")):
            try:
                d = json.loads(p.read_text())
                out.append({"mission_id": d.get("mission_id", p.stem), "name": d.get("name", p.stem), "updated_at": p.stat().st_mtime})
            except Exception:
                continue
        return out

    @app.get(f"{api}/missions/schema")
    def mission_schema():
        return export_json_schema()

    @app.post(f"{api}/missions/validate")
    def validate_mission(request: Request, body: dict):
        fl = fleet(request)
        rep = validate(body.get("mission") or {}, body.get("bindings") or {}, fl.list_drones(), fl.get_safety_config(), fl.positions())
        return to_jsonable(rep)

    @app.get(f"{api}/missions/{{mid}}")
    def get_mission(mid: str):
        return load_mission_dict(mid)

    @app.put(f"{api}/missions/{{mid}}")
    def put_mission(mid: str, body: dict):
        # Drafts may hold out-of-range values (validate reports them); the structure must be there.
        if body.get("mission_id") != mid or not isinstance(body.get("slots"), list) or not isinstance(body.get("steps"), list):
            raise ApiError(422, "SCHEMA", "A mission needs mission_id (matching the URL), slots and steps.")
        mpath(mid).write_text(json.dumps(body, indent=2))
        return body

    # ---- runs ----
    @app.post(f"{api}/runs")
    def start_run(request: Request, body: dict):
        spec = load_mission_dict(str(body.get("mission_id")))
        return to_jsonable(engine(request).start(spec, body.get("bindings") or {}))

    @app.get(f"{api}/runs/latest")
    def latest_run(request: Request):
        return to_jsonable(engine(request).latest_status())

    @app.get(f"{api}/runs/{{run_id}}")
    def get_run(request: Request, run_id: str):
        try:
            return to_jsonable(engine(request).get_status(run_id))
        except KeyError:
            raise ApiError(404, "NOT_FOUND", f"No run called {run_id}.")

    @app.post(f"{api}/runs/{{run_id}}/{{op}}")
    def run_op(request: Request, run_id: str, op: str, body: Optional[dict] = None):
        eng = engine(request)
        try:
            if op == "pause":
                return to_jsonable(eng.pause(run_id))
            if op == "resume":
                return to_jsonable(eng.resume(run_id))
            if op == "abort":
                return to_jsonable(eng.abort(run_id, land=bool((body or {}).get("land", True))))
        except KeyError:
            raise ApiError(404, "NOT_FOUND", f"No run called {run_id}.")
        raise ApiError(404, "NOT_FOUND", f"Unknown run operation {op}.")

    @app.get(f"{api}/events")
    def events(request: Request, limit: int = 200):
        return to_jsonable(fleet(request).recent_events(max(1, min(limit, 1000))))

    # ---- extensions (not in the frozen table; used by the map and the mock scenarios) ----
    @app.get(f"{api}/config")
    def get_config():
        return {"mode": cfg.mode, "geo": cfg.geo, "tiles": cfg.tiles,
                "pads": [{"pad_id": e.pad_id, "drone_id": e.config.drone_id, "x_cm": e.home[0], "y_cm": e.home[1]} for e in cfg.drones]}

    @app.get(f"{api}/positions")
    def positions(request: Request):
        return fleet(request).positions()

    @app.post(f"{api}/mock/scenarios/{{name}}")
    def scenario(request: Request, name: str, body: Optional[dict] = None):
        if cfg.mode != "mock":
            raise ApiError(409, "NOT_MOCK", "Scenarios only exist on the mock server.")
        body = body or {}
        if name == "ws_drop":
            secs = float(body.get("seconds", 10))
            hub.drop_until = time.time() + secs
            for ws in list(hub.sockets):
                hub.loop.create_task(ws.close(code=1012))
            return {"ok": True, "until": hub.drop_until}
        did = body.get("drone_id")
        try:
            drv = fleet(request).driver(did)
        except KeyError:
            raise ApiError(404, "NOT_FOUND", f"No drone called {did}.")
        if not isinstance(drv, MockDrone):
            raise ApiError(409, "NOT_MOCK", f"{did} is not simulated.")
        on = bool(body.get("on", True))
        if name == "drone_lost":
            drv.drop_link() if on else drv.restore_link()
        elif name == "battery_critical":
            if on:
                drv.set_battery(max(drv.bat, 18)); drv.drain_battery(1.5)
            else:
                drv.drain_battery(0)
        else:
            raise ApiError(404, "NOT_FOUND", f"Unknown scenario {name}.")
        return {"ok": True, "scenario": name, "drone_id": did, "on": on}

    @app.websocket(f"{api}/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        if time.time() < hub.drop_until:
            await ws.close(code=1013)
            return
        q: asyncio.Queue = asyncio.Queue()
        hub.clients.add(q)
        hub.sockets.add(ws)
        try:
            run = ws.app.state.engine.latest_status()
            if run is not None:
                await ws.send_text(json.dumps({"channel": "run_status", "ts": time.time(), "data": to_jsonable(run)}))

            async def reader():
                while True:
                    await ws.receive_text()  # ignore client messages; detects disconnects
            rt = asyncio.create_task(reader())
            try:
                while not rt.done():
                    try:
                        msg = await asyncio.wait_for(q.get(), 1.0)
                    except asyncio.TimeoutError:
                        continue
                    await ws.send_text(msg)
            finally:
                rt.cancel()
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            hub.clients.discard(q)
            hub.sockets.discard(ws)

    if WEB_DIR.exists():
        app.mount("/", StaticFiles(directory=WEB_DIR, html=True), name="web")
    return app
