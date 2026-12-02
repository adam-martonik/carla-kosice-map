"""OSM download per tile (Overpass) and merging of tiles into one region file."""
from __future__ import annotations

import time
import xml.etree.ElementTree as ET
from pathlib import Path

import requests

from . import CACHE
from .geo import config, meters_to_deg
from .grid import Tile

OSM_DIR = CACHE / "osm"
UA = {"User-Agent": "carla-kosice-map/0.1 (research map builder)"}


def tile_path(t: Tile) -> Path:
    return OSM_DIR / f"{t.id}.osm"


def _query(t: Tile, cfg: dict) -> str:
    dlon, dlat = meters_to_deg(cfg["osm_buffer_m"], t.center[1])
    s, w, n, e = t.bbox[1] - dlat, t.bbox[0] - dlon, t.bbox[3] + dlat, t.bbox[2] + dlon
    hw = "|".join(cfg["highway_types"])
    ex = "|".join(cfg["exclude_service"])
    parts = [f'way["highway"~"^({hw})$"]["area"!="yes"]["service"!~"^({ex})$"]({s},{w},{n},{e});']
    if cfg.get("include_tram"):
        parts.append(f'way["railway"="tram"]({s},{w},{n},{e});')
    # signals / crossings / stop & give-way nodes come with the ways (>), standalone ones are not needed
    return f"[out:xml][timeout:180];({''.join(parts)});(._;>;);out meta;"


def fetch_tile(t: Tile, force: bool = False) -> Path:
    out = tile_path(t)
    if out.exists() and not force:
        return out
    cfg = config()
    q = _query(t, cfg)
    last = None
    for attempt in range(6):
        url = cfg["overpass_urls"][attempt % len(cfg["overpass_urls"])]
        try:
            r = requests.post(url, data={"data": q}, headers=UA, timeout=240)
            if r.status_code == 200 and r.content.lstrip().startswith(b"<?xml"):
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_bytes(r.content)
                return out
            last = f"HTTP {r.status_code}: {r.text[:200]}"
        except requests.RequestException as exc:
            last = str(exc)
        time.sleep(5 * (attempt + 1))
    raise RuntimeError(f"Overpass failed for {t.id}: {last}")


def merge(paths: list[Path]) -> ET.ElementTree:
    """Union of several OSM files (tiles overlap through the buffer): one element per (type, id)."""
    nodes, ways, bounds = {}, {}, []
    for p in paths:
        root = ET.parse(p).getroot()
        for el in root:
            if el.tag == "node":
                nodes[el.get("id")] = el
            elif el.tag == "way":
                ways[el.get("id")] = el
    root = ET.Element("osm", version="0.6", generator="carla-kosice-map")
    for k in sorted(nodes, key=int):
        root.append(nodes[k])
    for k in sorted(ways, key=int):
        root.append(ways[k])
    return ET.ElementTree(root)
