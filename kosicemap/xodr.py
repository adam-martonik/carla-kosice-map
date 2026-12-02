"""Minimal OpenDRIVE reader: reference-line evaluation, lane widths and a nearest-road lookup.

Enough to place signals: it evaluates line / arc / spiral / poly3 / paramPoly3 geometries, the
laneOffset record and lane width polynomials, and finds the road position (s, t) closest to a point.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections import defaultdict
from dataclasses import dataclass, field


def _f(el, name, default=0.0) -> float:
    v = el.get(name)
    return float(v) if v not in (None, "") else default


@dataclass
class Geometry:
    s: float
    x: float
    y: float
    hdg: float
    length: float
    kind: str
    p: dict = field(default_factory=dict)

    def local(self, ds: float) -> tuple[float, float, float]:
        """(u, v, heading offset) in the geometry's local frame at distance ds from its start."""
        k = self.kind
        if k == "line":
            return ds, 0.0, 0.0
        if k == "arc":
            c = self.p["curvature"]
            if abs(c) < 1e-12:
                return ds, 0.0, 0.0
            return math.sin(c * ds) / c, (1 - math.cos(c * ds)) / c, c * ds
        if k == "spiral":
            c0, c1 = self.p["curvStart"], self.p["curvEnd"]
            dc = (c1 - c0) / self.length if self.length > 0 else 0.0
            n = max(4, int(ds / 0.25))
            h = ds / n
            u = v = th = 0.0
            for i in range(n):  # midpoint integration of the clothoid
                sm = (i + 0.5) * h
                thm = c0 * sm + 0.5 * dc * sm * sm
                u += math.cos(thm) * h
                v += math.sin(thm) * h
            th = c0 * ds + 0.5 * dc * ds * ds
            return u, v, th
        if k == "poly3":
            a, b, c, d = (self.p[n] for n in "abcd")
            # ds is arc length, approximate u by arc length along the curve
            u = self._u_for_arclength(ds, lambda uu: b + 2 * c * uu + 3 * d * uu * uu)
            v = a + b * u + c * u * u + d * u ** 3
            return u, v, math.atan(b + 2 * c * u + 3 * d * u * u)
        if k == "paramPoly3":
            P = self.p
            t = ds / self.length if P.get("pRange", "normalized") == "normalized" and self.length > 0 else ds
            u = P["aU"] + P["bU"] * t + P["cU"] * t * t + P["dU"] * t ** 3
            v = P["aV"] + P["bV"] * t + P["cV"] * t * t + P["dV"] * t ** 3
            du = P["bU"] + 2 * P["cU"] * t + 3 * P["dU"] * t * t
            dv = P["bV"] + 2 * P["cV"] * t + 3 * P["dV"] * t * t
            return u, v, math.atan2(dv, du) if (du or dv) else 0.0
        raise ValueError(k)

    @staticmethod
    def _u_for_arclength(ds, slope, steps=32):
        u, acc, h = 0.0, 0.0, max(ds, 1e-9) / steps
        for _ in range(steps * 2):
            if acc >= ds:
                break
            acc += math.hypot(1.0, slope(u)) * h
            u += h
        return u

    def at(self, s: float) -> tuple[float, float, float]:
        ds = min(max(s - self.s, 0.0), self.length)
        u, v, dh = self.local(ds)
        ch, sh = math.cos(self.hdg), math.sin(self.hdg)
        return self.x + u * ch - v * sh, self.y + u * sh + v * ch, self.hdg + dh


@dataclass
class LaneSection:
    s: float
    right: list[tuple[int, str, list[tuple[float, float, float, float, float]]]]  # (id, type, widths)
    left: list[tuple[int, str, list[tuple[float, float, float, float, float]]]]


def _poly(recs, ds):
    """Evaluate a list of (sOffset, a, b, c, d) records at ds (record with the largest sOffset <= ds)."""
    cur = None
    for r in recs:
        if r[0] <= ds + 1e-9:
            cur = r
    if cur is None:
        return 0.0
    x = ds - cur[0]
    return cur[1] + cur[2] * x + cur[3] * x * x + cur[4] * x ** 3


@dataclass
class Road:
    id: str
    name: str
    length: float
    junction: str
    el: ET.Element
    geoms: list[Geometry]
    sections: list[LaneSection]
    lane_offset: list[tuple[float, float, float, float, float]]
    predecessor: tuple[str, str] | None
    successor: tuple[str, str] | None

    def pose(self, s: float) -> tuple[float, float, float]:
        g = self.geoms[0]
        for cand in self.geoms:
            if cand.s <= s + 1e-9:
                g = cand
        return g.at(s)

    def section(self, s: float) -> LaneSection:
        sec = self.sections[0]
        for cand in self.sections:
            if cand.s <= s + 1e-9:
                sec = cand
        return sec

    def side_lanes(self, s: float, side: str) -> list[tuple[int, str, float]]:
        """Lanes of one side ('right'/'left') from the centre outwards: (id, type, width)."""
        sec = self.section(s)
        lanes = sec.right if side == "right" else sec.left
        out = [(lid, typ, _poly(w, s - sec.s)) for lid, typ, w in lanes]
        return sorted(out, key=lambda r: abs(r[0]))

    def offset(self, s: float) -> float:
        return _poly(self.lane_offset, s) if self.lane_offset else 0.0

    def edge_t(self, s: float, side: str, curb: bool = True) -> float:
        """Lateral position (t) of the road edge on a side: the curb (start of the sidewalk) when
        ``curb`` and a sidewalk exists, else the outer edge of all lanes."""
        w = 0.0
        for _, typ, width in self.side_lanes(s, side):
            if curb and typ == "sidewalk":
                break
            w += width
        return self.offset(s) + (w if side == "left" else -w)

    def driving_lane_ids(self, s: float, side: str) -> list[int]:
        return [lid for lid, typ, w in self.side_lanes(s, side) if typ in ("driving", "bidirectional", "restricted") and w > 0.5]


def _link(el, tag):
    l = el.find("link")
    if l is None:
        return None
    t = l.find(tag)
    return (t.get("elementType"), t.get("elementId")) if t is not None else None


def parse_road(el: ET.Element) -> Road:
    geoms = []
    for g in el.find("planView").findall("geometry"):
        kind_el = list(g)[0]
        geoms.append(Geometry(_f(g, "s"), _f(g, "x"), _f(g, "y"), _f(g, "hdg"), _f(g, "length"), kind_el.tag,
                              {k: (float(v) if k != "pRange" else v) for k, v in kind_el.attrib.items()}))
    lanes_el = el.find("lanes")
    sections = []
    for sec in lanes_el.findall("laneSection"):
        sides = {}
        for side in ("right", "left"):
            se = sec.find(side)
            rows = []
            if se is not None:
                for ln in se.findall("lane"):
                    ws = [(_f(w, "sOffset"), _f(w, "a"), _f(w, "b"), _f(w, "c"), _f(w, "d")) for w in ln.findall("width")]
                    rows.append((int(ln.get("id")), ln.get("type", "driving"), ws))
            sides[side] = rows
        sections.append(LaneSection(_f(sec, "s"), sides["right"], sides["left"]))
    lo = [(_f(o, "s"), _f(o, "a"), _f(o, "b"), _f(o, "c"), _f(o, "d")) for o in lanes_el.findall("laneOffset")]
    return Road(el.get("id"), el.get("name", ""), _f(el, "length"), el.get("junction", "-1"), el, geoms, sections, lo,
                _link(el, "predecessor"), _link(el, "successor"))


class OpenDrive:
    CELL = 10.0

    def __init__(self, path):
        self.path = path
        self.tree = ET.parse(path)
        self.root = self.tree.getroot()
        self.roads: dict[str, Road] = {r.get("id"): parse_road(r) for r in self.root.findall("road")}
        self.junctions = {j.get("id"): j for j in self.root.findall("junction")}
        self._index = None

    # ------------------------------------------------------------------ spatial lookup
    def _build_index(self, step=1.0):
        idx = defaultdict(list)
        for rid, road in self.roads.items():
            n = max(1, int(road.length / step))
            for i in range(n + 1):
                s = min(road.length, i * step)
                x, y, h = road.pose(s)
                idx[(int(x // self.CELL), int(y // self.CELL))].append((rid, s, x, y, h))
        self._index = idx

    def nearby(self, x: float, y: float, radius: float):
        """Closest sample per road within radius: list of (dist, road, s, t, hdg)."""
        if self._index is None:
            self._build_index()
        r = int(math.ceil(radius / self.CELL))
        cx, cy = int(x // self.CELL), int(y // self.CELL)
        best: dict[str, tuple] = {}
        for i in range(cx - r, cx + r + 1):
            for j in range(cy - r, cy + r + 1):
                for rid, s, sx, sy, h in self._index.get((i, j), ()):
                    d = math.hypot(x - sx, y - sy)
                    if d <= radius and (rid not in best or d < best[rid][0]):
                        best[rid] = (d, s, sx, sy, h)
        out = []
        for rid, (d, s, sx, sy, h) in best.items():
            # signed lateral offset: positive to the left of the reference line
            t = -math.sin(h) * (x - sx) + math.cos(h) * (y - sy)
            out.append((d, self.roads[rid], s, t, h))
        return sorted(out, key=lambda r: r[0])

    def write(self, path):
        ET.indent(self.tree, space="    ")
        self.tree.write(path, encoding="UTF-8", xml_declaration=True)
