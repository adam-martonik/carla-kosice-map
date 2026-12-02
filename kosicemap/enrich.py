"""Bring Mapillary detections into the OSM data before netconvert, and extract OSM sign observations.

* traffic lights seen by Mapillary at a junction that OSM does not mark -> ``highway=traffic_signals``
  on that junction node, so netconvert builds a signal-controlled junction.
* zebra crossings seen by Mapillary with no OSM crossing nearby -> a ``highway=crossing`` node inserted
  into the closest road segment.
* OSM ``highway=stop`` / ``give_way`` nodes become sign observations (position + direction of travel),
  merged later with the Mapillary signs.
Everything that changed or disagrees is written to the region report.
"""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from collections import defaultdict

from .geo import to_xy


def _tags(el) -> dict:
    return {t.get("k"): t.get("v") for t in el.findall("tag")}


def _set_tag(el, k, v):
    for t in el.findall("tag"):
        if t.get("k") == k:
            t.set("v", v)
            return
    ET.SubElement(el, "tag", k=k, v=v)


class OsmIndex:
    CELL = 25.0

    def __init__(self, tree: ET.ElementTree, highway_types: list[str]):
        self.tree = tree
        self.root = tree.getroot()
        self.nodes = {}
        self.xy = {}
        for n in self.root.findall("node"):
            nid = n.get("id")
            self.nodes[nid] = n
            self.xy[nid] = to_xy(float(n.get("lon")), float(n.get("lat")))
        self.ways = {}
        self.refcount = defaultdict(int)
        hw = set(highway_types)
        for w in self.root.findall("way"):
            tg = _tags(w)
            if tg.get("highway") in hw:
                refs = [nd.get("ref") for nd in w.findall("nd") if nd.get("ref") in self.xy]
                self.ways[w.get("id")] = (w, refs)
                for r in set(refs):
                    self.refcount[r] += 1
        self.node_grid = defaultdict(list)
        for nid, (x, y) in self.xy.items():
            self.node_grid[(int(x // self.CELL), int(y // self.CELL))].append(nid)
        self.seg_grid = defaultdict(list)
        for wid, (_, refs) in self.ways.items():
            for i in range(len(refs) - 1):
                (x0, y0), (x1, y1) = self.xy[refs[i]], self.xy[refs[i + 1]]
                cells = {(int(x0 // self.CELL), int(y0 // self.CELL)), (int(x1 // self.CELL), int(y1 // self.CELL)),
                         (int((x0 + x1) / 2 // self.CELL), int((y0 + y1) / 2 // self.CELL))}
                for c in cells:
                    self.seg_grid[c].append((wid, i))
        self._new_id = -1

    def is_junction(self, nid) -> bool:
        return self.refcount.get(nid, 0) >= 2

    def nodes_near(self, x, y, radius):
        r = int(math.ceil(radius / self.CELL))
        cx, cy = int(x // self.CELL), int(y // self.CELL)
        out = []
        for i in range(cx - r, cx + r + 1):
            for j in range(cy - r, cy + r + 1):
                for nid in self.node_grid.get((i, j), ()):
                    nx, ny = self.xy[nid]
                    d = math.hypot(nx - x, ny - y)
                    if d <= radius:
                        out.append((d, nid))
        return sorted(out)

    def nearest_segment(self, x, y, radius):
        r = int(math.ceil(radius / self.CELL))
        cx, cy = int(x // self.CELL), int(y // self.CELL)
        best = None
        for i in range(cx - r, cx + r + 1):
            for j in range(cy - r, cy + r + 1):
                for wid, k in self.seg_grid.get((i, j), ()):
                    refs = self.ways[wid][1]
                    (x0, y0), (x1, y1) = self.xy[refs[k]], self.xy[refs[k + 1]]
                    dx, dy = x1 - x0, y1 - y0
                    L2 = dx * dx + dy * dy
                    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
                    px, py = x0 + u * dx, y0 + u * dy
                    d = math.hypot(x - px, y - py)
                    if d <= radius and (best is None or d < best[0]):
                        best = (d, wid, k, u, px, py)
        return best

    def has_tag_near(self, x, y, radius, key, values) -> bool:
        return any(_tags(self.nodes[nid]).get(key) in values for _, nid in self.nodes_near(x, y, radius))

    def insert_node(self, wid, k, x, y, lonlat, tags) -> str:
        nid = str(self._new_id)
        self._new_id -= 1
        node = ET.Element("node", id=nid, lat=f"{lonlat[1]:.7f}", lon=f"{lonlat[0]:.7f}", version="1", visible="true")
        for kk, vv in tags.items():
            ET.SubElement(node, "tag", k=kk, v=vv)
        # nodes must precede ways in the file
        first_way = next(i for i, el in enumerate(self.root) if el.tag == "way")
        self.root.insert(first_way, node)
        self.nodes[nid], self.xy[nid] = node, (x, y)
        w, refs = self.ways[wid]
        nds = w.findall("nd")
        # position of refs[k] among the nd children (refs skips missing nodes, nds does not)
        pos = [i for i, nd in enumerate(nds) if nd.get("ref") == refs[k]][0]
        new = ET.Element("nd", ref=nid)
        w.insert(list(w).index(nds[pos]) + 1, new)
        refs.insert(k + 1, nid)
        return nid


def enrich(tree: ET.ElementTree, features: list[dict], mapping: dict, highway_types: list[str]) -> dict:
    """Modify the merged OSM tree in place. Returns a report dict."""
    idx = OsmIndex(tree, highway_types)
    from .geo import to_lonlat
    tl_re = re.compile(mapping["traffic_light"])
    cw_re = re.compile(mapping["crosswalk"])
    rep = {"tls_confirmed": 0, "tls_added": [], "tls_unmatched": [], "crossings_confirmed": 0,
           "crossings_added": [], "crossings_unmatched": 0, "osm_tls_without_mapillary": []}

    lights = [f for f in features if tl_re.search(f["value"])]
    for f in lights:
        x, y = to_xy(f["lon"], f["lat"])
        if idx.has_tag_near(x, y, 35.0, "highway", {"traffic_signals"}):
            rep["tls_confirmed"] += 1
            continue
        junc = [(d, nid) for d, nid in idx.nodes_near(x, y, 30.0) if idx.is_junction(nid)]
        if not junc:
            rep["tls_unmatched"].append(f["id"])
            continue
        nid = junc[0][1]
        _set_tag(idx.nodes[nid], "highway", "traffic_signals")
        _set_tag(idx.nodes[nid], "source:traffic_signals", "mapillary")
        rep["tls_added"].append({"osm_node": nid, "mapillary": f["id"], "dist_m": round(junc[0][0], 1)})

    if lights:  # OSM signals with Mapillary coverage nearby but no detected light
        covered = defaultdict(int)
        for f in features:
            x, y = to_xy(f["lon"], f["lat"])
            covered[(int(x // 100), int(y // 100))] += 1
        light_xy = [to_xy(f["lon"], f["lat"]) for f in lights]
        for nid, n in idx.nodes.items():
            if _tags(n).get("highway") == "traffic_signals":
                x, y = idx.xy[nid]
                if covered.get((int(x // 100), int(y // 100)), 0) >= 5 and \
                        not any(math.hypot(x - lx, y - ly) < 40 for lx, ly in light_xy):
                    rep["osm_tls_without_mapillary"].append(nid)

    for f in (f for f in features if cw_re.search(f["value"])):
        x, y = to_xy(f["lon"], f["lat"])
        if idx.has_tag_near(x, y, 15.0, "highway", {"crossing", "traffic_signals"}) or \
                idx.has_tag_near(x, y, 15.0, "railway", {"crossing"}):
            rep["crossings_confirmed"] += 1
            continue
        seg = idx.nearest_segment(x, y, 8.0)
        if seg is None:
            rep["crossings_unmatched"] += 1
            continue
        d, wid, k, u, px, py = seg
        refs = idx.ways[wid][1]
        # snap to an existing vertex when close, otherwise insert a new node
        for cand in (refs[k], refs[k + 1]):
            if math.hypot(idx.xy[cand][0] - px, idx.xy[cand][1] - py) < 3.0:
                _set_tag(idx.nodes[cand], "highway", "crossing")
                _set_tag(idx.nodes[cand], "crossing", "marked")
                _set_tag(idx.nodes[cand], "source:crossing", "mapillary")
                rep["crossings_added"].append({"osm_node": cand, "mapillary": f["id"]})
                break
        else:
            nid = idx.insert_node(wid, k, px, py, to_lonlat(px, py),
                                  {"highway": "crossing", "crossing": "marked", "source": "mapillary"})
            rep["crossings_added"].append({"osm_node": nid, "mapillary": f["id"]})
    rep["_index"] = idx
    return rep


def osm_sign_observations(idx: OsmIndex) -> list[dict]:
    """highway=stop / give_way nodes as observations {x, y, kind, travel_hdg (math rad) or None}."""
    out = []
    way_of = defaultdict(list)
    for wid, (w, refs) in idx.ways.items():
        for i, r in enumerate(refs):
            way_of[r].append((wid, i))
    for nid, n in idx.nodes.items():
        tg = _tags(n)
        kind = {"stop": "206", "give_way": "205"}.get(tg.get("highway"))
        if not kind or not way_of.get(nid):
            continue
        if idx.is_junction(nid) and "direction" not in tg:
            continue  # sign on the junction node itself: approach unknown
        wid, i = way_of[nid][0]
        refs = idx.ways[wid][1]
        wtags = _tags(idx.ways[wid][0])
        direction = tg.get("direction")
        if direction not in ("forward", "backward"):
            # travel toward the closer junction end of the way
            ends = [j for j in range(len(refs)) if idx.is_junction(refs[j]) and refs[j] != nid]
            if not ends:
                continue
            j = min(ends, key=lambda j: abs(j - i))
            direction = "forward" if j > i else "backward"
        if wtags.get("oneway") in ("yes", "1", "true") and direction == "backward":
            continue
        a, b = (i, i + 1) if direction == "forward" else (i, i - 1)
        if not (0 <= b < len(refs)):
            a, b = (i - 1, i) if direction == "forward" else (i + 1, i)
        if not (0 <= a < len(refs) and 0 <= b < len(refs)):
            continue
        (x0, y0), (x1, y1) = idx.xy[refs[a]], idx.xy[refs[b]]
        x, y = idx.xy[nid]
        out.append({"id": f"osm{nid}", "x": x, "y": y, "type": kind, "subtype": "-1",
                    "name": "Stop" if kind == "206" else "Yield",
                    "travel_hdg": math.atan2(y1 - y0, x1 - x0), "source": "osm"})
    return out
