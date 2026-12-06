# AEROFLEET

Fleet control for DJI Tello / Tello EDU / RoboMaster TT drones: a driver built on
[djitellopy](https://github.com/damiafuentes/djitellopy), a fleet manager with safety rules,
a JSON mission engine with formations and barriers, and a dark control-room web UI with
live maps on OpenStreetMap data.

```
aerofleet/
  core.py              shared enums and dataclasses (the frozen Core spec)
  driver/tello.py      real drones, via djitellopy
  driver/mock.py       simulated drones with physics, video and fault injection
  fleet.py             registry, leases, rate limits, safety loop, emergency land
  missions/            mission schema (pydantic), validator, engine
  server/              FastAPI REST + WebSocket API, config loader
  web/                 operator UI (plain HTML/CSS/JS + Leaflet)
tests/                 pytest suite (runs fully on the mock drones)
fleet.yaml             drones, safety limits, map location
```

## Quick start (no drones needed)

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
python -m aerofleet.server          # mock mode, http://127.0.0.1:8000
```

The mock server simulates the 8 drones in `fleet.yaml`: one is offline, one is low on battery,
two are already hovering. The **Mock server scenarios** card in the Fleet view can cut a drone's
link, drain a battery to critical, or drop the WebSocket for 10 s.

Run the tests with `pytest`.

## Flying real Tellos

1. Put every drone on one Wi-Fi network (station mode). Connect to each drone's own access point
   once and run:
   ```python
   from aerofleet.core import DroneConfig
   from aerofleet.driver.base import DriverOptions
   from aerofleet.driver.tello import TelloDrone, configure_station_mode

   d = TelloDrone(DroneConfig("setup", "192.168.10.1"), DriverOptions())
   d.connect()
   configure_station_mode(d, "your-ssid", "your-password")
   ```
   The drone reboots and joins your network. Give it a fixed DHCP lease.
2. Edit `fleet.yaml`: set each drone's `ip`, a unique `local_video_port`, and its `home` position
   (cm, in the mission frame). Set `geo` to your flying site so the map is in the right place.
3. Start in live mode:
   ```bash
   python -m aerofleet.server --mode tello
   ```

### djitellopy notes

- djitellopy shares one command socket (UDP 8889) and one state socket (UDP 8890) for all drones
  and tells them apart by IP. That's why the state port must stay 8890.
- Video needs a different local port per drone. `assign_ports()` sends `port 8890 <video>` to a
  drone so several streams can run side by side (Tello EDU / TT firmware only).
- A Tello has no world position. The fleet estimates one from mission pads when a drone sees
  one, and otherwise by dead reckoning from its velocity, assuming each drone starts on its `home`
  spot facing mission +y. Treat positions on the map as estimates.
- Check your local drone rules before flying outdoors.

## Coordinates

Missions use a flat frame in centimetres: **x right, y forward, z up**, origin at the centre
of the pads. Yaw 0 faces +y and turns clockwise. `geo.lat`, `geo.lon` and `geo.heading_deg`
in `fleet.yaml` pin this frame to the map.

## API

All routes from the project brief live under `/api/v1`. Errors are
`{"code", "message", "details"}`. Extras added here:

| Route | Purpose |
|---|---|
| `GET /config` | mode, map location, tile server, pad layout |
| `GET /positions` | estimated x/y/z per drone |
| `GET /missions/schema` | JSON Schema for mission files |
| `GET /runs/latest` | the most recent run, or `null` |
| `GET /drones/{id}/frame.jpg` | latest video frame (`X-Frame-Id`, `X-Frame-Age` headers) |
| `GET /drones/{id}/video.mjpeg` | MJPEG stream |
| `POST /mock/scenarios/{drone_lost,battery_critical,ws_drop}` | fault injection (mock mode only) |

The WebSocket at `/api/v1/ws` sends `{channel, ts, data}` messages on `telemetry`, `position`,
`snapshot`, `event`, `run_status` and `mission_event`.

## Map data

Maps use [OpenStreetMap](https://www.openstreetmap.org/copyright) tiles through
[Leaflet](https://leafletjs.com/). Map data © OpenStreetMap contributors, ODbL.
The public tile server is fine for light, interactive use under the
[OSM tile usage policy](https://operations.osmfoundation.org/policies/tiles/). For heavy use or
offline fields, point `tiles.url` in `fleet.yaml` at your own tile server or another provider.
