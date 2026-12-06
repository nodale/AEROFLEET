"""Task B deliverable: MockDrone, a simulated Tello implementing DroneInterface, with scripting hooks.

Positions use the mission frame: x = right, y = forward, z = up, in cm; yaw 0 faces +y, clockwise positive.
"""
from __future__ import annotations

import math
import random
import threading
import time
from typing import Callable, Optional

import numpy as np

from ..core import CmdError, CommandResult, DroneConfig, FlightPhase, LinkStatus, TelemetryState, VideoFrame
from .base import MOVES, DriverOptions, empty_state, validate_command

_PHASE = {"ground": FlightPhase.GROUNDED, "takeoff": FlightPhase.TAKING_OFF, "hover": FlightPhase.HOVERING,
          "move": FlightPhase.MOVING, "flip": FlightPhase.MOVING, "land": FlightPhase.LANDING,
          "emergency": FlightPhase.EMERGENCY}


def body_vector(direction: str, yaw_deg: float) -> tuple[float, float, float]:
    r = math.radians(yaw_deg)
    s, c = math.sin(r), math.cos(r)
    return {"forward": (s, c, 0), "back": (-s, -c, 0), "right": (c, -s, 0), "left": (-c, s, 0),
            "up": (0, 0, 1), "down": (0, 0, -1)}[direction]


class MockDrone:
    TICK = 0.05

    def __init__(self, config: DroneConfig, options: DriverOptions = DriverOptions(), *,
                 home: tuple[float, float] = (0.0, 0.0), pad_id: int = -1, battery: float = 100.0,
                 airborne_cm: float = 0.0, online: bool = True, time_scale: float = 1.0):
        self.config = config
        self.options = options
        self.home = home
        self.pad_id = pad_id
        self.time_scale = time_scale
        self.x, self.y, self.z, self.yaw = home[0], home[1], float(airborne_cm), 0.0
        self.goal = [self.x, self.y, self.z, 0.0]
        self.mode = "hover" if airborne_cm > 0 else "ground"
        self.speed = 60.0
        self.bat = float(battery)
        self.drain_extra = 0.0
        self.temp = 72.0 if airborne_cm else 54.0
        self.motor = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.flip_t = 0.0
        self.video = True
        self.online = online  # False: drone is switched off / unreachable from the start
        self.command_log: list[str] = []
        self._connected = False
        self._link_dropped = False
        self._blocked = False
        self._fail_next: Optional[CmdError] = None
        self._last_state_at = time.time()
        self._link = LinkStatus.DISCONNECTED
        self._cbs: list[Callable[[str], None]] = []
        self._cmd_lock = threading.Lock()  # one command in flight, FIFO-ish
        self._frame: Optional[VideoFrame] = None
        self._frame_id = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"{config.drone_id}:sim", daemon=True)
        self._thread.start()

    # ---- scripting (MockDrone API from the brief) ----------------------------------------------
    def set_battery(self, pct: float): self.bat = float(pct)
    def drain_battery(self, pct_per_s: float): self.drain_extra = float(pct_per_s)
    def set_temp(self, c: float): self.temp = float(c)
    def drop_link(self): self._link_dropped = True
    def restore_link(self): self._link_dropped = False
    def set_height(self, cm: float):
        self.z = float(cm); self.goal[2] = self.z
        if cm > 1 and self.mode == "ground":
            self.mode = "hover"
    def set_pad(self, pad_id: int, x: float, y: float, z: float):
        self.pad_id, self.home = pad_id, (self.x - x, self.y - y)
    def fail_next_command(self, err: CmdError): self._fail_next = err
    def block_sends(self, blocked: bool): self._blocked = bool(blocked)

    def get_position(self) -> dict:
        return {"x_cm": round(self.x, 1), "y_cm": round(self.y, 1), "z_cm": round(self.z, 1), "yaw_deg": round(self.yaw, 1), "source": "simulated"}

    # ---- DroneInterface ----------------------------------------------------------------------
    def connect(self, timeout_s: float = 10.0) -> CommandResult:
        if not self.online:
            self._link = LinkStatus.DISCONNECTED
            return CommandResult(False, "command", "", CmdError.TIMEOUT, timeout_s * 1000, 1, time.time())
        self._connected = True
        self._last_state_at = time.time()
        self._link = LinkStatus.CONNECTED
        return CommandResult(True, "command", "ok", CmdError.NONE, 12.0, 1, time.time())

    def disconnect(self) -> None:
        self._connected = False
        self._link = LinkStatus.DISCONNECTED

    def on_disconnect(self, cb: Callable[[str], None]) -> None:
        self._cbs.append(cb)

    def send_nowait(self, cmd: str) -> None:
        self.command_log.append(cmd)
        if self._link_dropped or not self._connected:
            return
        if cmd == "emergency":
            self.mode = "emergency"
        elif cmd == "land" and self.z > 1 and self.mode != "emergency":
            self._goal_here(z=0.0); self.mode = "land"
        elif cmd == "stop" and self.z > 1:
            self._goal_here(); self.mode = "hover"

    def send(self, cmd: str, timeout_s: float = 7.0, retries: int = 2) -> CommandResult:
        ts, t0 = time.time(), time.perf_counter()
        if not validate_command(cmd):
            return CommandResult(False, cmd, "", CmdError.INVALID_COMMAND, 0.0, 0, ts)
        if not self._connected:
            return CommandResult(False, cmd, "", CmdError.NOT_CONNECTED, 0.0, 0, ts)
        with self._cmd_lock:
            self.command_log.append(cmd)
            if self._blocked:
                while self._blocked and not self._stop.is_set():
                    time.sleep(0.05)
            if self._fail_next is not None:
                err, self._fail_next = self._fail_next, None
                return CommandResult(False, cmd, "error" if err == CmdError.DRONE_ERROR else "", err, 5.0, 1, ts)
            if self._link_dropped:
                time.sleep(min(timeout_s, 1.5) / max(self.time_scale, 1))
                return CommandResult(False, cmd, "", CmdError.TIMEOUT, timeout_s * 1000 * (retries + 1), retries + 1, ts)
            time.sleep(random.uniform(0.015, 0.06) / max(self.time_scale, 1))
            resp, ok = self._apply(cmd, timeout_s)
            lat = (time.perf_counter() - t0) * 1000
            if resp == "timeout":
                return CommandResult(False, cmd, "", CmdError.TIMEOUT, lat, 1, ts)
            return CommandResult(ok, cmd, resp, CmdError.NONE if ok else CmdError.DRONE_ERROR, lat, 1, ts)

    def _goal_here(self, z: Optional[float] = None):
        self.goal = [self.x, self.y, self.z if z is None else z, self.yaw]

    def _wait_idle(self, timeout_s: float) -> bool:
        end = time.time() + timeout_s / max(self.time_scale, 1e-6)
        while time.time() < end:
            if self.mode in ("hover", "ground", "emergency"):
                return True
            time.sleep(0.03)
        return False

    def _apply(self, cmd: str, timeout_s: float) -> tuple[str, bool]:
        parts = cmd.split()
        c, a = parts[0].lower(), parts[1:]
        air = self.z > 1 and self.mode != "emergency"
        wait = lambda: ("ok", True) if self._wait_idle(max(timeout_s, 20)) else ("timeout", False)  # noqa: E731
        if c == "command" or c in ("motoron", "motoroff", "keepalive", "mon", "moff", "ap", "port", "reboot"):
            return "ok", True
        if c == "emergency":
            self.mode = "emergency"; return "ok", True
        if c == "takeoff":
            if air: return "error Already flying", False
            if self.bat < 10: return "error Battery low", False
            self.goal = [self.x, self.y, 80.0, self.yaw]; self.mode = "takeoff"; return wait()
        if c == "land":
            if not air: return "error Not flying", False
            self._goal_here(z=0.0); self.mode = "land"; return wait()
        if c == "stop":
            if air: self._goal_here(); self.mode = "hover"
            return "ok", True
        if c == "streamon": self.video = True; return "ok", True
        if c == "streamoff": self.video = False; return "ok", True
        if c == "speed": self.speed = float(a[0]); return "ok", True
        if c.endswith("?"):
            return {"battery?": str(round(self.bat)), "height?": f"{round(self.z / 10)}dm", "temp?": f"{round(self.temp - 3)}~{round(self.temp)}C",
                    "time?": f"{round(self.motor)}s", "speed?": f"{self.speed:.1f}", "tof?": f"{(round(self.z) + 8 if self.z > 1 else 10) * 10}mm",
                    "baro?": f"{102.41 + self.z / 100:.2f}", "wifi?": "82", "sn?": f"0TQZK7NED{abs(hash(self.config.drone_id)) % 10000:04d}",
                    "sdk?": "30", "attitude?": "pitch:0;roll:0;yaw:0;", "acceleration?": "agx:0;agy:0;agz:-1000;"}.get(c, "ok"), True
        if not air:
            return "error Not flying", False
        if c in MOVES:
            v, k = body_vector(c, self.yaw), float(a[0])
            self.goal = [self.x + v[0] * k, self.y + v[1] * k, max(20.0, self.z + v[2] * k), self.yaw]; self.mode = "move"; return wait()
        if c in ("cw", "ccw"):
            d = float(a[0]) * (1 if c == "cw" else -1)
            self.goal = [self.x, self.y, self.z, (self.yaw + d) % 360]; self.mode = "move"; return wait()
        if c == "flip":
            if self.bat < 50: return "error Battery below 50% for flip", False
            self.flip_t = 1.6; self.mode = "flip"; return wait()
        if c == "go":
            # Tello body frame: x forward, y left, z up
            fx, ly, uz, sp = (float(v) for v in a[:4])
            r = math.radians(self.yaw)
            dx = fx * math.sin(r) - ly * math.cos(r)
            dy = fx * math.cos(r) + ly * math.sin(r)
            self.speed = sp
            self.goal = [self.x + dx, self.y + dy, max(20.0, self.z + uz), self.yaw]; self.mode = "move"; return wait()
        if c == "rc":
            return "ok", True
        return "error", False

    def get_state(self) -> TelemetryState:
        now = time.time()
        if not self._connected:
            return empty_state(self.config.drone_id, now, LinkStatus.DISCONNECTED)
        age = now - self._last_state_at
        link = (LinkStatus.LOST if age > self.options.lost_after_s else
                LinkStatus.STALE if age > self.options.stale_after_s else LinkStatus.CONNECTED)
        air, j = self.z > 1, (random.uniform(-1, 1) if self.z > 1 else 0.0)
        near_pad = self.pad_id > 0 and math.hypot(self.x - self.home[0], self.y - self.home[1]) < 40 and self.z < 250
        vals = dict(
            battery_pct=round(self.bat), height_cm=round(self.z), tof_cm=round(self.z) + 8 if air else 10,
            baro_m=round(102.41 + self.z / 100 + j * 0.01, 2),
            pitch_deg=round(max(-20, min(20, -self.vy / 8)) + j), roll_deg=round(max(-20, min(20, self.vx / 8)) - j),
            yaw_deg=round(self.yaw - 360 if self.yaw > 180 else self.yaw),
            vgx=round(self.vy), vgy=round(self.vx), vgz=round(-self.vz),
            agx=round(self.vy * 0.4 + j * 3, 2), agy=round(self.vx * 0.4 - j * 2, 2), agz=round(-1000 + self.vz * 0.5 + j * 4, 2),
            temp_low_c=round(self.temp - 3), temp_high_c=round(self.temp), motor_time_s=round(self.motor),
            mission_pad_id=self.pad_id if near_pad else -1,
            pad_x_cm=round(self.x - self.home[0]) if near_pad else 0, pad_y_cm=round(self.y - self.home[1]) if near_pad else 0,
            pad_z_cm=round(self.z) if near_pad else 0,
        )
        raw = (f"mid:{vals['mission_pad_id']};x:{vals['pad_x_cm']};y:{vals['pad_y_cm']};z:{vals['pad_z_cm']};mpry:0,0,0;"
               f"pitch:{vals['pitch_deg']};roll:{vals['roll_deg']};yaw:{vals['yaw_deg']};vgx:{vals['vgx'] // 10};vgy:{vals['vgy'] // 10};"
               f"vgz:{vals['vgz'] // 10};templ:{vals['temp_low_c']};temph:{vals['temp_high_c']};tof:{vals['tof_cm']};h:{vals['height_cm']};"
               f"bat:{vals['battery_pct']};baro:{vals['baro_m']};time:{vals['motor_time_s']};agx:{vals['agx']};agy:{vals['agy']};agz:{vals['agz']};")
        return TelemetryState(drone_id=self.config.drone_id, timestamp=self._last_state_at, link=link, stale=age > self.options.stale_after_s,
                              phase=_PHASE[self.mode], raw=raw, **vals)

    def get_latest_frame(self) -> Optional[VideoFrame]:
        return self._frame

    def start_video(self) -> CommandResult:
        return self.send("streamon")

    def stop_video(self) -> CommandResult:
        return self.send("streamoff")

    def close(self):
        self._stop.set()

    # ---- simulation loop ---------------------------------------------------------------------
    def _run(self):
        last, n, was_lost = time.time(), 0, False
        while not self._stop.is_set():
            time.sleep(self.TICK)
            now = time.time()
            dt = (now - last) * self.time_scale
            last = now
            self._physics(dt)
            if self._connected and not self._link_dropped:
                self._last_state_at = now
            if self._connected:
                lost = now - self._last_state_at > self.options.lost_after_s
                if lost and not was_lost:
                    for cb in list(self._cbs):
                        cb(self.config.drone_id)
                was_lost = lost
            n += 1
            if self.video and self._connected and not self._link_dropped and n % 2 == 0:
                self._frame_id += 1
                self._frame = VideoFrame(self.config.drone_id, self._frame_id, now, render_frame(self))

    def _physics(self, dt: float):
        vx = vy = vz = 0.0
        if self.mode == "emergency":
            z0 = self.z; self.z = max(0.0, self.z - 260 * dt); vz = (self.z - z0) / dt if dt else 0
        else:
            gx, gy, gz, gyaw = self.goal
            zr = 70.0 if self.mode in ("takeoff", "land") else self.speed
            sz = max(-zr * dt, min(zr * dt, gz - self.z)); self.z += sz; vz = sz / dt if dt else 0
            dx, dy = gx - self.x, gy - self.y
            dist = math.hypot(dx, dy)
            if dist > 0.5:
                st = min(dist, self.speed * dt)
                self.x += dx / dist * st; self.y += dy / dist * st
                vx, vy = dx / dist * st / dt, dy / dist * st / dt
            else:
                self.x, self.y = gx, gy
            dyaw = ((gyaw - self.yaw + 540) % 360) - 180
            self.yaw = (self.yaw + max(-90 * dt, min(90 * dt, dyaw))) % 360
            done = abs(gz - self.z) < 1 and math.hypot(gx - self.x, gy - self.y) <= 0.5 and abs(dyaw) < 1
            if self.mode == "flip":
                self.flip_t -= dt
                if self.flip_t <= 0:
                    self.mode = "hover"
            elif done:
                if self.mode == "land":
                    self.mode, self.z = "ground", 0.0
                elif self.mode != "ground":
                    self.mode = "hover"
        self.vx, self.vy, self.vz = vx, vy, vz
        air = self.z > 1
        self.bat = max(0.0, self.bat - ((0.16 if air else 0.004) + self.drain_extra) * dt)
        self.temp += ((79 - self.temp) * 0.04 if air else (52 - self.temp) * 0.02) * dt
        if air:
            self.motor += dt


# ---- synthetic camera ----------------------------------------------------------------------------
_W, _H = 320, 180
_YY, _XX = np.mgrid[0:_H, 0:_W]


def render_frame(d: MockDrone) -> np.ndarray:
    """A cheap hangar-like test image (BGR) that reacts to height, pitch and heading."""
    hy = int(_H / 2 + 18 - d.z * 0.22 + (-d.vy / 8) * 3)
    img = np.empty((_H, _W, 3), np.uint8)
    t = np.clip((_YY - (hy - _H)) / max(1, _H), 0, 1)[..., None]
    wall = (np.array([27, 19, 13]) * (1 - t) + np.array([68, 54, 42]) * t)
    floor_t = np.clip((_YY - hy) / max(1, _H - hy), 0, 1)[..., None]
    floor = np.array([56, 49, 43]) * (1 - floor_t) + np.array([23, 19, 16]) * floor_t
    img[:] = np.where((_YY < hy)[..., None], wall, floor).astype(np.uint8)
    yaw_off = d.yaw / 360 * _W * 4
    lights = (((_XX + yaw_off) % 120) < 44) & (abs(_YY - (hy - 0.62 * _H)) < 2)
    img[lights] = (215, 240, 255)
    r = math.radians(d.yaw)
    fwd = d.x * math.sin(r) + d.y * math.cos(r)
    cam = max(14.0, d.z + 12)
    for j in range(14):
        dep = j * 60 - (fwd % 60) + 60
        if dep < 5:
            continue
        y = int(hy + 5 + cam * 90 / dep)
        if 0 <= y < _H:
            img[y, :] = (70, 200, 255)
    stripe = (abs(_YY - hy - 2) < 3) & ((((_XX + yaw_off) // 8) % 2) == 0)
    img[stripe] = (30, 178, 232)
    cy, cx = _H // 2, _W // 2
    img[cy, cx - 14:cx - 4] = img[cy, cx + 5:cx + 15] = (255, 210, 79)
    return img
