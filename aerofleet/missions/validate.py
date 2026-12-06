"""Task C: formation expansion and the pure mission validator.

`validate` accepts a MissionSpec or a plain dict, so an editor draft with out-of-range values still gets a full
report (PARAM_RANGE issues) instead of a parse failure.
"""
from __future__ import annotations

import math
from typing import Any, Optional

from pydantic import ValidationError

from ..core import DroneSnapshot, LinkStatus, SafetyConfig
from .model import Formation, IssueSeverity, MissionSpec, ValidationIssue, ValidationReport, Vec3

BATTERY_PCT_PER_AIR_S = 0.16  # ~10 min of hover on a full Tello battery
TAKEOFF_ALT_CM = 80
PATH_CONFLICT_CM = 60


def _d(obj: Any) -> dict:
    return obj.model_dump() if hasattr(obj, "model_dump") else dict(obj or {})


def resolve_target(spec: dict, t: Optional[dict]) -> Optional[list[str]]:
    if not t:
        return None
    slots, groups = spec.get("slots") or [], spec.get("groups") or {}
    kind, val = t.get("kind"), t.get("value")
    if kind == "all":
        return list(slots)
    if kind == "group":
        return list(groups[val]) if val in groups else None
    if kind == "slot":
        return [val] if val in slots else None
    return None


def expand_formation(f: Formation | dict, slots: list[str]) -> dict[str, Vec3]:
    f = _d(f)
    n, c, sp = len(slots), f.get("center_offset") or {}, f.get("spacing_cm") or 100
    cols = math.ceil(math.sqrt(n)) if n else 1
    rows = math.ceil(n / cols) if n else 1
    out = {}
    for i, s in enumerate(slots):
        x = y = z = 0.0
        kind = f.get("kind")
        if kind == "line":
            x = (i - (n - 1) / 2) * sp
        elif kind == "circle":
            r = f.get("radius_cm") or sp
            a = math.pi / 2 + 2 * math.pi * i / n
            x, y = r * math.cos(a), r * math.sin(a)
        elif kind == "grid":
            rr, cc = divmod(i, cols)
            x, y = (cc - (cols - 1) / 2) * sp, -(rr - (rows - 1) / 2) * sp
        else:
            o = (f.get("custom_offsets") or {}).get(s) or {}
            o = _d(o)
            x, y, z = o.get("x", 0), o.get("y", 0), o.get("z", 0)
        cz = c.get("z", 0) or 0
        out[s] = Vec3(x=round(c.get("x", 0) + x), y=round(c.get("y", 0) + y),
                      z=round(cz + z + i * (f.get("altitude_stagger_cm") or 0)) if cz else 0)  # z=0 keeps current altitude
    return out


def body_vector(direction: str, yaw_deg: float) -> tuple[float, float, float]:
    r = math.radians(yaw_deg)
    s, c = math.sin(r), math.cos(r)
    return {"forward": (s, c, 0), "back": (-s, -c, 0), "right": (c, -s, 0), "left": (-c, s, 0),
            "up": (0, 0, 1), "down": (0, 0, -1)}.get(direction, (0, 0, 0))


def _tdesc(t: Optional[dict]) -> str:
    if not t:
        return "nothing"
    return "all slots" if t.get("kind") == "all" else f"group “{t.get('value')}”" if t.get("kind") == "group" else f"slot “{t.get('value')}”"


def validate(spec: MissionSpec | dict, bindings: dict[str, str], snapshots: list[DroneSnapshot], safety: SafetyConfig,
             positions: Optional[dict[str, dict]] = None) -> ValidationReport:
    """Pure function. `positions` (drone_id -> {x_cm, y_cm, z_cm, yaw_deg}) is an optional extension used as path start."""
    sp = _d(spec)
    issues: list[ValidationIssue] = []

    def add(sev, code, msg, step=None, slot=None):
        issues.append(ValidationIssue(IssueSeverity(sev), code, msg, step, slot))

    slots = list(sp.get("slots") or [])
    groups = sp.get("groups") or {}
    steps = list(sp.get("steps") or [])
    bindings = {k: v for k, v in (bindings or {}).items() if v}
    snaps = {s.config.drone_id: s for s in snapshots}
    positions = positions or {}

    if not slots:
        add("error", "UNKNOWN_SLOT", "The mission has no slots. Add at least one.")
    seen: dict[str, str] = {}
    for s in slots:
        did = bindings.get(s)
        snap = snaps.get(did) if did else None
        if not did:
            add("error", "UNBOUND_SLOT", f"Slot “{s}” has no drone. Pick one under Slots and drones.", slot=s)
        elif snap is None:
            add("error", "UNBOUND_SLOT", f"Slot “{s}” is bound to {did}, which is not in the fleet.", slot=s)
        elif snap.telemetry.link == LinkStatus.DISCONNECTED:
            add("error", "UNBOUND_SLOT", f"{did} is disconnected, so slot “{s}” cannot fly.", slot=s)
        elif did in seen:
            add("error", "UNBOUND_SLOT", f"{did} is bound to both “{seen[did]}” and “{s}”.", slot=s)
        else:
            seen[did] = s
    for g, members in groups.items():
        for s in members or []:
            if s not in slots:
                add("error", "UNKNOWN_SLOT", f"Group “{g}” lists “{s}”, which is not a slot.")

    ids: set[str] = set()
    rng = lambda v, lo, hi: isinstance(v, (int, float)) and not isinstance(v, bool) and lo <= v <= hi  # noqa: E731
    for st in steps:
        sid = st.get("step_id")
        if sid in ids:
            add("error", "DUPLICATE_STEP_ID", f"Step id “{sid}” is used more than once.", sid)
        ids.add(sid)
        if resolve_target(sp, st.get("target")) is None:
            add("error", "UNKNOWN_SLOT", f"Step “{sid}” targets {_tdesc(st.get('target'))}, which does not exist.", sid)
        a = st.get("action") or {}
        P = lambda ok, msg: None if ok else add("error", "PARAM_RANGE", msg, sid)  # noqa: E731
        t = a.get("type")
        if t == "move":
            P(rng(a.get("distance_cm"), 20, 500), f"Move distance must be 20–500 cm (step has {a.get('distance_cm')}).")
        elif t == "go":
            o = a.get("offset") or {}
            P(rng(a.get("speed_cms"), 10, 100), "Go speed must be 10–100 cm/s.")
            P(all(rng(o.get(k, 0), -500, 500) for k in "xyz"), "Each go offset must be within ±500 cm.")
            P(not all(abs(o.get(k, 0) or 0) <= 20 for k in "xyz"), "A go step must move more than 20 cm on at least one axis.")
            if a.get("pad_id") is not None:
                P(rng(a.get("pad_id"), 1, 8), "Mission pad id must be 1–8.")
        elif t == "rotate":
            P(rng(a.get("degrees"), 1, 360), f"Rotation must be 1–360° (step has {a.get('degrees')}).")
        elif t == "hover":
            P(rng(a.get("duration_s"), 1e-9, 600), "Hover must last more than 0 and at most 600 s.")
        elif t == "set_speed":
            P(rng(a.get("speed_cms"), 10, 100), "Speed must be 10–100 cm/s.")
        elif t == "formation":
            P(rng(a.get("speed_cms"), 10, 100), "Formation speed must be 10–100 cm/s.")
            if a.get("kind") == "circle":
                P(rng(a.get("radius_cm"), 1, 10_000), "A circle formation needs a radius above 0 cm.")
        elif t == "barrier":
            members = resolve_target(sp, st.get("target")) or []
            for pt in a.get("participants") or []:
                r = resolve_target(sp, pt)
                if r is None:
                    add("error", "BARRIER_UNREACHABLE", f"Barrier “{a.get('barrier_id')}” waits for {_tdesc(pt)}, which does not exist.", sid)
                    continue
                for s in r:
                    if s not in members:
                        add("error", "BARRIER_UNREACHABLE", f"Barrier “{a.get('barrier_id')}” waits for “{s}”, but “{s}” never runs this step.", sid, s)
        elif t not in ("takeoff", "land", "flip"):
            add("error", "PARAM_RANGE", f"Step “{sid}” has an unknown action “{t}”.", sid)
        if not rng(st.get("timeout_s"), 1e-9, 1e9):
            P(False, "Timeout must be above 0 s.")

    # schema errors the checks above do not cover (wrong types, missing fields)
    flagged = {(i.step_id, i.code) for i in issues}
    try:
        MissionSpec.model_validate(sp)
    except ValidationError as e:
        for err in e.errors():
            loc = err["loc"]
            sid = steps[loc[1]].get("step_id") if len(loc) > 1 and loc[0] == "steps" and isinstance(loc[1], int) and loc[1] < len(steps) else None
            if (sid, "PARAM_RANGE") in flagged or (sid, "UNKNOWN_SLOT") in flagged:
                continue
            add("error", "PARAM_RANGE", f"{'.'.join(map(str, loc))}: {err['msg']}", sid)
            flagged.add((sid, "PARAM_RANGE"))

    # ---- dead-reckoned simulation ----
    S: dict[str, dict] = {}
    for i, s in enumerate(slots):
        did = bindings.get(s)
        p = positions.get(did) if did else None
        if p:
            x, y, z, yaw = p["x_cm"], p["y_cm"], p["z_cm"], p.get("yaw_deg", 0.0)
        else:
            x, y, z, yaw = (i - (len(slots) - 1) / 2) * 100, -300.0, 0.0, 0.0
        S[s] = dict(x=x, y=y, z=z, yaw=yaw, air=z > 1, speed=60.0, path=[Vec3(x=round(x), y=round(y), z=round(z))],
                    ntm=False, bat=0.0, air_s=0.0)
    T, segs = 0.0, []
    for st in steps:
        a, sid = st.get("action") or {}, st.get("step_id")
        members = [s for s in (resolve_target(sp, st.get("target")) or []) if s in S]
        frm = {s: dict(S[s]) for s in slots}
        fpos = expand_formation(a, members) if a.get("type") == "formation" else {}
        dur = 0.0
        for s in members:
            p, d, t = S[s], 0.0, a.get("type")
            if t in ("move", "go", "rotate", "flip", "formation") and not p["air"] and not p["ntm"]:
                p["ntm"] = True
                add("error", "NO_TAKEOFF_BEFORE_MOVE", f"“{s}” runs {t} at step “{sid}” before taking off.", sid, s)
            num = lambda k, dflt=0: v if isinstance(v := a.get(k), (int, float)) else dflt  # noqa: E731
            if t == "takeoff":
                if not p["air"]:
                    p["z"], p["air"], d = TAKEOFF_ALT_CM, True, 5.0
                    p["bat"] += 1.5
                else:
                    d = 0.5
            elif t == "land":
                d, p["z"], p["air"] = 2 + p["z"] / 70, 0.0, False
            elif t == "move":
                v, k = body_vector(a.get("direction"), p["yaw"]), num("distance_cm")
                p["x"] += v[0] * k; p["y"] += v[1] * k; p["z"] += v[2] * k
                d = k / p["speed"] + 1
            elif t == "go":
                o = a.get("offset") or {}
                p["x"] += o.get("x", 0) or 0; p["y"] += o.get("y", 0) or 0; p["z"] += o.get("z", 0) or 0
                d = math.hypot(o.get("x", 0) or 0, o.get("y", 0) or 0, o.get("z", 0) or 0) / (num("speed_cms", 50) or 50) + 1
            elif t == "rotate":
                p["yaw"] = (p["yaw"] + (1 if a.get("direction") == "cw" else -1) * num("degrees")) % 360
                d = num("degrees") / 90 + 1
            elif t == "flip":
                d = 2.5; p["bat"] += 1
            elif t == "hover":
                d = num("duration_s")
            elif t == "set_speed":
                p["speed"] = num("speed_cms", p["speed"]) or p["speed"]; d = 0.2
            elif t == "barrier":
                d = 0.5
            elif t == "formation" and s in fpos:
                f = fpos[s]
                nz = f.z or p["z"]
                d = math.hypot(f.x - p["x"], f.y - p["y"], nz - p["z"]) / (num("speed_cms", 40) or 40) + 1
                p["x"], p["y"], p["z"] = f.x, f.y, nz
            if p["air"] or t == "land":
                p["air_s"] += d
            if p["z"] > safety.max_height_cm and not p.get("gf_h"):
                p["gf_h"] = True
                add("error", "GEOFENCE", f"“{s}” climbs to {round(p['z'])} cm at step “{sid}” (ceiling {safety.max_height_cm} cm).", sid, s)
            if safety.max_pad_radius_cm is not None and math.hypot(p["x"], p["y"]) > safety.max_pad_radius_cm and not p.get("gf_r"):
                p["gf_r"] = True
                add("error", "GEOFENCE", f"“{s}” ends step “{sid}” {round(math.hypot(p['x'], p['y']))} cm from the pad centre "
                    f"(limit {safety.max_pad_radius_cm} cm).", sid, s)
            pt, last = Vec3(x=round(p["x"]), y=round(p["y"]), z=round(p["z"])), p["path"][-1]
            if pt != last:
                p["path"].append(pt)
            dur = max(dur, d)
        segs.append((frm, {s: dict(S[s]) for s in slots}, sid))
        T += dur

    hit: set[tuple[str, str]] = set()
    for frm, to, sid in segs:
        for i in range(len(slots)):
            for j in range(i + 1, len(slots)):
                a, b = slots[i], slots[j]
                if (a, b) in hit:
                    continue
                for k in range(11):
                    f = k / 10
                    p1 = [frm[a][c] + (to[a][c] - frm[a][c]) * f for c in "xyz"]
                    p2 = [frm[b][c] + (to[b][c] - frm[b][c]) * f for c in "xyz"]
                    if p1[2] > 20 and p2[2] > 20:
                        dd = math.dist(p1, p2)
                        if dd < PATH_CONFLICT_CM:
                            hit.add((a, b))
                            add("error", "PATH_CONFLICT", f"“{a}” and “{b}” come within {round(dd)} cm during step “{sid}”.", sid)
                            break

    est, paths = {}, {}
    for s in slots:
        p = S[s]
        est[s] = round(p["air_s"] * BATTERY_PCT_PER_AIR_S + p["bat"], 1)
        paths[s] = p["path"]
        did = bindings.get(s)
        snap = snaps.get(did) if did else None
        if snap and snap.telemetry.link != LinkStatus.DISCONNECTED and est[s] * 1.2 > snap.telemetry.battery_pct:
            add("error", "BATTERY_INSUFFICIENT", f"“{s}” needs about {est[s]}% plus a 20% reserve, but {did} has {snap.telemetry.battery_pct}%.", slot=s)
        if p["air"]:
            add("warning", "NO_LAND_AT_END", f"“{s}” is still airborne when the mission ends.", slot=s)
    return ValidationReport(ok=not any(i.severity == IssueSeverity.ERROR for i in issues), issues=issues,
                            est_duration_s=round(T), est_battery_use_pct=est, est_paths=paths)
