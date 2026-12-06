"""Task A: TelloDrone, a DroneInterface implementation on top of djitellopy.

djitellopy notes that shape this driver:
* All Tello instances share one command socket (local port 8889) and one state socket (local port 8890) and
  demultiplex by drone IP. Station mode with several drones therefore works, but `DroneConfig.local_state_port`
  cannot be honoured per drone: every drone must send state to 8890 (`assign_ports(drone, 8890, video_port)`).
* Each drone gets its own video port through `Tello(vs_udp=...)`.
* `send_command_with_return` returns an "Aborting command ..." string on timeout instead of raising.
* `BackgroundFrameRead` yields RGB frames; we convert to BGR as the Core requires.
"""
from __future__ import annotations

import logging
import queue
import threading
import time
from concurrent.futures import Future
from dataclasses import replace
from typing import Callable, Optional

from ..core import CmdError, CommandResult, DroneConfig, FlightPhase, LinkStatus, TelemetryState, VideoFrame
from .base import DriverOptions, empty_state, parse_state, phase_for, state_dict_to_raw, validate_command

log = logging.getLogger(__name__)


def _default_tello_factory(cfg: DroneConfig):
    from djitellopy import Tello  # imported lazily so mock mode and tests never open UDP sockets

    Tello.LOGGER.setLevel(logging.WARNING)
    return Tello(host=cfg.ip, retry_count=1, vs_udp=cfg.local_video_port)


class TelloDrone:
    """Reliable I/O with one Tello. Knows nothing about fleets or missions."""

    def __init__(self, config: DroneConfig, options: DriverOptions = DriverOptions(),
                 tello_factory: Callable[[DroneConfig], object] = _default_tello_factory):
        self.config = config
        self.options = options
        self._factory = tello_factory
        self._tello = None
        self._q: "queue.Queue[tuple[str, float, int, Future] | None]" = queue.Queue()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._cbs: list[Callable[[str], None]] = []
        self._lock = threading.Lock()
        self._link = LinkStatus.DISCONNECTED
        self._phase = FlightPhase.UNKNOWN
        self._last_state_obj: object = None
        self._last_state_at = 0.0
        self._last_cmd_at = 0.0
        self._state = empty_state(config.drone_id, time.time(), LinkStatus.DISCONNECTED)
        self._frame: Optional[VideoFrame] = None
        self._frame_id = 0
        self._bfr = None

    # ---- lifecycle -------------------------------------------------------------------------
    def connect(self, timeout_s: float = 10.0) -> CommandResult:
        with self._lock:
            self._link = LinkStatus.CONNECTING
        if self._tello is None:
            self._tello = self._factory(self.config)
        if not any(t.name.endswith(":cmd") for t in self._threads):
            self._spawn(self._command_worker, "cmd")
            self._spawn(self._state_poller, "state")
        res = self.send("command", timeout_s=timeout_s, retries=self.options.max_retries)
        with self._lock:
            self._link = LinkStatus.CONNECTED if res.ok else LinkStatus.DISCONNECTED
            if res.ok:
                self._last_state_at = time.time()
                self._phase = FlightPhase.GROUNDED if self._phase == FlightPhase.UNKNOWN else self._phase
        if res.ok and self.options.video_decode:
            threading.Thread(target=self.start_video, name=f"{self.config.drone_id}:video-start", daemon=True).start()
        return res

    def disconnect(self) -> None:
        self._stop.set()
        self._q.put(None)
        if self._bfr is not None:
            try:
                self._bfr.stop()
            except Exception:  # pragma: no cover - best effort
                pass
        with self._lock:
            self._link = LinkStatus.DISCONNECTED

    def on_disconnect(self, cb: Callable[[str], None]) -> None:
        self._cbs.append(cb)

    def _spawn(self, fn, name):
        t = threading.Thread(target=fn, name=f"{self.config.drone_id}:{name}", daemon=True)
        t.start()
        self._threads.append(t)

    # ---- commands --------------------------------------------------------------------------
    def send(self, cmd: str, timeout_s: float = 7.0, retries: int = 2) -> CommandResult:
        now = time.time()
        if not validate_command(cmd):
            return CommandResult(False, cmd, "", CmdError.INVALID_COMMAND, 0.0, 0, now)
        if self._tello is None or self._link == LinkStatus.DISCONNECTED and cmd != "command":
            return CommandResult(False, cmd, "", CmdError.NOT_CONNECTED, 0.0, 0, now)
        fut: Future = Future()
        self._q.put((cmd, timeout_s, retries, fut))
        return fut.result()

    def send_nowait(self, cmd: str) -> None:
        if self._tello is None or not validate_command(cmd):
            return
        try:
            self._tello.send_command_without_return(cmd)
        except Exception as e:  # pragma: no cover - socket errors
            log.warning("%s send_nowait(%s) failed: %s", self.config.drone_id, cmd, e)
        if cmd == "emergency":
            self._phase = FlightPhase.EMERGENCY
        elif cmd == "land" and self._phase != FlightPhase.EMERGENCY:
            self._phase = FlightPhase.LANDING

    def _command_worker(self):
        while not self._stop.is_set():
            item = self._q.get()
            if item is None:
                return
            cmd, timeout_s, retries, fut = item
            fut.set_result(self._execute(cmd, timeout_s, retries))

    def _execute(self, cmd: str, timeout_s: float, retries: int) -> CommandResult:
        t0, ts = time.perf_counter(), time.time()
        ph = phase_for(cmd)
        if ph:
            self._phase = ph[0]
        attempts = 0
        while True:
            attempts += 1
            resp = str(self._tello.send_command_with_return(cmd, timeout=max(1, int(round(timeout_s)))))
            self._last_cmd_at = time.time()
            if not resp.startswith("Aborting command"):
                break
            if attempts > retries:  # retry only on timeout, never on error replies
                return CommandResult(False, cmd, "", CmdError.TIMEOUT, (time.perf_counter() - t0) * 1000, attempts, ts)
        lat = (time.perf_counter() - t0) * 1000
        ok = not resp.lower().startswith("error") and (cmd.endswith("?") or resp.lower() == "ok")
        if ph:
            self._phase = ph[1] if ok else (FlightPhase.HOVERING if ph[0] == FlightPhase.MOVING else FlightPhase.UNKNOWN)
        return CommandResult(ok, cmd, resp, CmdError.NONE if ok else CmdError.DRONE_ERROR, lat, attempts, ts)

    # ---- state -----------------------------------------------------------------------------
    def _state_poller(self):
        while not self._stop.is_set():
            now = time.time()
            try:
                st = self._tello.get_current_state() if self._tello is not None else None
            except Exception:
                st = None
            if st and st is not self._last_state_obj:  # djitellopy assigns a new dict per packet
                self._last_state_obj = st
                self._last_state_at = now
                parsed = parse_state(state_dict_to_raw(st), self.config.drone_id, now)
                if self._phase in (FlightPhase.UNKNOWN, FlightPhase.GROUNDED) and parsed.tof_cm > 30 and parsed.height_cm > 20:
                    self._phase = FlightPhase.HOVERING  # already airborne when we connected
                self._state = parsed
            self._update_link(now)
            # keep-alive: Tello auto-lands after ~15 s without commands
            if (self._link == LinkStatus.CONNECTED and self._phase in (FlightPhase.HOVERING, FlightPhase.MOVING)
                    and now - self._last_cmd_at > self.options.keepalive_interval_s and self._q.empty()):
                self._last_cmd_at = now
                threading.Thread(target=self.send, args=("battery?", 3.0, 0), daemon=True).start()
            self._poll_video(now)
            time.sleep(0.05)

    def _update_link(self, now: float):
        with self._lock:
            if self._link in (LinkStatus.DISCONNECTED, LinkStatus.CONNECTING):
                return
            age = now - self._last_state_at
            new = (LinkStatus.LOST if age > self.options.lost_after_s else
                   LinkStatus.STALE if age > self.options.stale_after_s else LinkStatus.CONNECTED)
            fire = new == LinkStatus.LOST and self._link != LinkStatus.LOST
            self._link = new
        if fire:  # once per transition to LOST
            for cb in list(self._cbs):
                try:
                    cb(self.config.drone_id)
                except Exception:  # pragma: no cover
                    log.exception("on_disconnect callback failed")

    def get_state(self) -> TelemetryState:
        now = time.time()
        link = self._link
        return replace(self._state, link=link, phase=self._phase,
                       stale=link != LinkStatus.CONNECTED or now - self._last_state_at > self.options.stale_after_s)

    # ---- video -----------------------------------------------------------------------------
    def start_video(self) -> CommandResult:
        res = self.send("streamon", timeout_s=self.options.cmd_timeout_s, retries=self.options.max_retries)
        if res.ok and self._bfr is None:
            try:
                self._bfr = self._tello.get_frame_read()
            except Exception as e:
                log.warning("%s: no video frames: %s", self.config.drone_id, e)
        return res

    def stop_video(self) -> CommandResult:
        res = self.send("streamoff")
        if self._bfr is not None:
            self._bfr.stop()
            self._bfr = None
        return res

    def _poll_video(self, now: float):
        bfr = self._bfr
        if bfr is None:
            return
        if self._frame is not None and now - self._frame.timestamp < 1.0 / max(1, self.options.video_max_fps):
            return
        img = bfr.frame
        if img is None or (self._frame is not None and img is getattr(self, "_last_img", None)):
            return
        self._last_img = img
        self._frame_id += 1
        self._frame = VideoFrame(self.config.drone_id, self._frame_id, now, img[..., ::-1].copy())  # RGB -> BGR, keep newest only

    def get_latest_frame(self) -> Optional[VideoFrame]:
        return self._frame


def configure_station_mode(drone: TelloDrone, ssid: str, pwd: str) -> CommandResult:
    """Switch a Tello EDU (connected directly in AP mode) to join `ssid`. The drone reboots afterwards."""
    return drone.send(f"ap {ssid} {pwd}")


def assign_ports(drone: TelloDrone, state_port: int, video_port: int) -> CommandResult:
    """Tell the drone where to send state and video. With djitellopy, state_port must be 8890."""
    return drone.send(f"port {state_port} {video_port}")
