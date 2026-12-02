"""Signals in the OpenDRIVE file.

1. ``carla_traffic_lights``: netconvert writes one signal per lane and arrow (type 1000011) and one
   controller per SUMO program. CARLA wants one traffic light (type 1000001) per approach and one
   controller per phase group, referenced from the junction. Approaches from opposite directions share
   a phase group, so CARLA cycles e.g. north-south, then east-west.
2. ``place_signs``: static signs (Mapillary detections + OSM stop/give-way nodes) matched to a road,
   driving direction and position just outside the road edge, with lane validity.
"""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from collections import defaultdict

from .geo import angle_diff, compass_to_math_deg, to_xy
from .xodr import OpenDrive, Road

DYNAMIC_TYPES = {"1000001", "1000011", "1000002", "1000007", "1000013"}


def _signals_el(road_el: ET.Element) -> ET.Element:
    s = road_el.find("signals")
    if s is None:
        s = ET.Element("signals")
        # OpenDRIVE order: ... lanes, objects, signals, surface
        kids = list(road_el)
        pos = len(kids)
        for i, k in enumerate(kids):
            if k.tag in ("surface", "railroad"):
                pos = i
                break
        road_el.insert(pos, s)
    return s


def _approach_heading(road: Road, s: float, orientation: str) -> float:
    h = road.pose(s)[2]
    return h if orientation == "+" else h + math.pi


# ---------------------------------------------------------------------- traffic lights
def carla_traffic_lights(od: OpenDrive) -> dict:
    root = od.root
    lights = defaultdict(list)  # (road, orientation, s-bucket) -> [signal elements]
    for rid, road in od.roads.items():
        sigs = road.el.find("signals")
        if sigs is None:
            continue
        for sig in list(sigs.findall("signal")):
            if sig.get("dynamic") == "yes" or sig.get("type") in DYNAMIC_TYPES:
                key = (rid, sig.get("orientation", "+"), round(float(sig.get("s")) / 5.0))
                lights[key].append(sig)
                sigs.remove(sig)
    sig_to_ctrl = {}
    for c in root.findall("controller"):
        for ctl in c.findall("control"):
            sig_to_ctrl[ctl.get("signalId")] = c.get("id")
        root.remove(c)
    for j in od.junctions.values():
        for c in j.findall("controller"):
            j.remove(c)

    groups = defaultdict(list)  # SUMO program -> approaches
    for (rid, ori, _), sigs in lights.items():
        road = od.roads[rid]
        s = sum(float(x.get("s")) for x in sigs) / len(sigs)
        side = "right" if ori == "+" else "left"
        lanes = road.driving_lane_ids(s, side) or [-1 if ori == "+" else 1]
        sid = f"tl_{rid}_{'p' if ori == '+' else 'm'}_{int(s)}"
        el = ET.SubElement(_signals_el(road.el), "signal", {
            "s": f"{s:.3f}", "t": f"{road.edge_t(s, side) + (-0.6 if ori == '+' else 0.6):.3f}", "id": sid,
            "name": "TrafficLight", "dynamic": "yes", "orientation": ori, "zOffset": "0", "country": "OpenDRIVE",
            "type": "1000001", "subtype": "-1", "value": "-1", "height": "3.0", "width": "0.8"})
        ET.SubElement(el, "validity", fromLane=str(min(lanes)), toLane=str(max(lanes)))
        prog = sig_to_ctrl.get(sigs[0].get("id")) or f"solo_{sid}"
        link = road.successor if ori == "+" else road.predecessor
        junction = link[1] if link and link[0] == "junction" else None
        groups[prog].append({"id": sid, "hdg": _approach_heading(road, s, ori), "junction": junction})

    first_junction = next((i for i, el in enumerate(root) if el.tag == "junction"), len(root))
    n_ctrl = 0
    for prog, apps in groups.items():
        phases, used = [], set()
        for i, a in enumerate(apps):
            if i in used:
                continue
            used.add(i)
            ph = [a]
            for k in range(i + 1, len(apps)):
                if k not in used and angle_diff(math.degrees(a["hdg"]), math.degrees(apps[k]["hdg"])) > 140:
                    ph.append(apps[k])
                    used.add(k)
                    break
            phases.append(ph)
        junction = next((a["junction"] for a in apps if a["junction"] in od.junctions), None)
        for seq, ph in enumerate(phases):
            cid = str(1000 + n_ctrl)
            n_ctrl += 1
            c = ET.Element("controller", id=cid, name=f"{prog}_{seq}", sequence=str(seq))
            for a in ph:
                ET.SubElement(c, "control", signalId=a["id"], type="0")
            root.insert(first_junction, c)
            first_junction += 1
            if junction is not None:
                ET.SubElement(od.junctions[junction], "controller", id=cid, type="0", sequence=str(seq))
    return {"traffic_lights": sum(len(a) for a in groups.values()), "signal_programs": len(groups),
            "controllers": n_ctrl}


# ---------------------------------------------------------------------- static signs
def classify(features: list[dict], mapping: dict) -> tuple[list[dict], dict]:
    """Mapillary features -> sign observations. Returns (observations, counts of unmapped values)."""
    rules = [(re.compile(r["pattern"]), r) for r in mapping["signs"]]
    obs, unmapped = [], defaultdict(int)
    for f in features:
        # the API returns "trafficsign" (docs say traffic_sign); points come as mvd_fast / panoptic
        if (f.get("type") or "").replace("_", "") != "trafficsign":
            continue
        for rx, rule in rules:
            m = rx.search(f["value"])
            if m:
                val = rule.get("value", "-1")
                if val.startswith("$"):
                    val = m.group(int(val[1:]))
                x, y = to_xy(f["lon"], f["lat"])
                hdg = None
                if f.get("direction") is not None:
                    # the sign faces aligned_direction; traffic reading it drives the opposite way
                    hdg = math.radians(compass_to_math_deg(float(f["direction"]) + 180.0))
                obs.append({"id": f"mly{f['id']}", "x": x, "y": y, "type": rule["type"], "subtype": rule["subtype"],
                            "value": val, "unit": rule.get("unit"), "name": rule["name"], "travel_hdg": hdg,
                            "source": "mapillary", "value_raw": f["value"], "last_seen": f.get("last_seen")})
                break
        else:
            unmapped[f["value"]] += 1
    return obs, dict(sorted(unmapped.items(), key=lambda kv: -kv[1]))


def _match(od: OpenDrive, o: dict, radius=20.0):
    best = None
    for d, road, s, t, h in od.nearby(o["x"], o["y"], radius):
        for ori, side in (("+", "right"), ("-", "left")):
            if not road.driving_lane_ids(s, side):
                continue
            lane_hdg = h if ori == "+" else h + math.pi
            if o["travel_hdg"] is not None:
                ad = angle_diff(math.degrees(o["travel_hdg"]), math.degrees(lane_hdg))
                if ad > 50:
                    continue
                score = d + 0.25 * ad
            else:
                # no facing: the sign stands on the side of the road it belongs to (right-hand traffic)
                if (t < 0) != (ori == "+") and road.driving_lane_ids(s, "left" if side == "right" else "right"):
                    continue
                score = d
            if road.junction != "-1":
                score += 12.0
            if best is None or score < best[0]:
                best = (score, road, s, ori, side, d)
    return best


def place_signs(od: OpenDrive, observations: list[dict]) -> dict:
    placed, unplaced, dup = [], [], 0
    taken = defaultdict(list)  # (road, ori, type, value) -> [s]
    # Mapillary first (real positions and facing), OSM fills gaps
    for o in sorted(observations, key=lambda o: (o["source"] != "mapillary", o["id"])):
        m = _match(od, o)
        if m is None:
            unplaced.append(o["id"])
            continue
        score, road, s, ori, side, d = m
        key = (road.id, ori, o["type"], o.get("value", "-1"))
        if any(abs(s - s2) < 15.0 for s2 in taken[key]):
            dup += 1
            continue
        taken[key].append(s)
        lanes = road.driving_lane_ids(s, side)
        t = road.edge_t(s, side) + (-0.6 if side == "right" else 0.6)
        attrs = {"s": f"{s:.3f}", "t": f"{t:.3f}", "id": o["id"], "name": o["name"], "dynamic": "no",
                 "orientation": ori, "zOffset": "1.8", "country": "DE", "type": o["type"],
                 "subtype": o["subtype"], "value": o.get("value", "-1") or "-1", "height": "0.7", "width": "0.7"}
        if o.get("unit"):
            attrs["unit"] = o["unit"]
        el = ET.SubElement(_signals_el(road.el), "signal", attrs)
        ET.SubElement(el, "validity", fromLane=str(min(lanes)), toLane=str(max(lanes)))
        placed.append({"id": o["id"], "road": road.id, "s": round(s, 1), "orientation": ori, "type": o["type"],
                       "name": o["name"], "value": o.get("value"), "source": o["source"], "dist_m": round(d, 1)})
    by_name = defaultdict(int)
    for p in placed:
        by_name[f"{p['name']}({p['source']})"] += 1
    return {"placed": len(placed), "duplicates_merged": dup, "unplaced": len(unplaced),
            "by_kind": dict(sorted(by_name.items())), "signs": placed, "unplaced_ids": unplaced}
