"""Mapillary map features (detected traffic signs + points such as traffic lights, crosswalks) per tile.

API v4 Graph endpoint ``/map_features``: bbox must be smaller than 0.01 deg^2, at most 2000 results per
call and no paging - a cell that returns the cap is split into four and queried again.
Token: environment variable MAPILLARY_TOKEN (or a line MAPILLARY_TOKEN=... in .env); client tokens are
created at https://www.mapillary.com/dashboard/developers. Data license: CC BY-SA (attribute Mapillary).
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path

import requests

from . import CACHE, ROOT
from .geo import config
from .grid import Tile

MLY_DIR = CACHE / "mapillary"
URL = "https://graph.mapillary.com/map_features"
FIELDS = "id,object_value,object_type,geometry,aligned_direction,first_seen_at,last_seen_at"
CAP = 2000


def token() -> str | None:
    tok = os.environ.get("MAPILLARY_TOKEN")
    if tok:
        return tok.strip()
    env = ROOT / ".env"
    if env.exists():
        for line in env.read_text(encoding="utf-8").splitlines():
            if line.strip().startswith("MAPILLARY_TOKEN="):
                return line.split("=", 1)[1].strip().strip('"\'') or None
    return None


def tile_path(t: Tile) -> Path:
    return MLY_DIR / f"{t.id}.geojson"


def _get(bbox: tuple[float, float, float, float], tok: str, cfg: dict) -> list[dict]:
    params = {"fields": FIELDS, "bbox": ",".join(f"{v:.6f}" for v in bbox), "limit": CAP}
    if cfg.get("mapillary_min_last_seen"):
        params["start_last_seen_at"] = cfg["mapillary_min_last_seen"]
    last = None
    for attempt in range(5):
        try:
            r = requests.get(URL, params=params, headers={"Authorization": f"OAuth {tok}"}, timeout=60)
            if r.status_code == 200:
                return r.json().get("data", [])
            if r.status_code in (401, 403):
                raise RuntimeError(f"Mapillary rejected the token (HTTP {r.status_code}): {r.text[:200]}")
            last = f"HTTP {r.status_code}: {r.text[:200]}"
        except requests.RequestException as exc:
            last = str(exc)
        time.sleep(2 * (attempt + 1))
    raise RuntimeError(f"Mapillary request failed for bbox {bbox}: {last}")


def _cell(bbox, tok, cfg, depth=0) -> list[dict]:
    feats = _get(bbox, tok, cfg)
    if len(feats) < CAP or depth >= 4:
        return feats
    x0, y0, x1, y1 = bbox
    xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
    out = []
    for b in ((x0, y0, xm, ym), (xm, y0, x1, ym), (x0, ym, xm, y1), (xm, ym, x1, y1)):
        out += _cell(b, tok, cfg, depth + 1)
    return out


def fetch_tile(t: Tile, force: bool = False) -> Path | None:
    """Download all map features inside the tile. Returns None when no token is configured."""
    out = tile_path(t)
    if out.exists() and not force:
        return out
    tok = token()
    if not tok:
        return None
    cfg = config()
    step = cfg["mapillary_cell_deg"]
    minlon, minlat, maxlon, maxlat = t.bbox
    feats: dict[str, dict] = {}
    lat = minlat
    while lat < maxlat - 1e-9:
        lon = minlon
        while lon < maxlon - 1e-9:
            cell = (lon, lat, min(lon + step, maxlon), min(lat + step, maxlat))
            for f in _cell(cell, tok, cfg):
                feats[f["id"]] = f
            lon += step
        lat += step
    fc = {"type": "FeatureCollection", "tile": t.id, "bbox": t.bbox, "source": "Mapillary (CC BY-SA)",
          "features": [{"type": "Feature", "id": f["id"], "geometry": f["geometry"],
                        "properties": {k: f.get(k) for k in ("object_value", "object_type", "aligned_direction",
                                                             "first_seen_at", "last_seen_at")}}
                       for f in feats.values()]}
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(fc, ensure_ascii=False), encoding="utf-8")
    return out


def load(paths: list[Path]) -> list[dict]:
    """Flat list of features {id, lon, lat, value, type, direction} from cached tile files (deduplicated)."""
    seen: dict[str, dict] = {}
    for p in paths:
        if not p or not Path(p).exists():
            continue
        for f in json.loads(Path(p).read_text(encoding="utf-8"))["features"]:
            lon, lat = f["geometry"]["coordinates"][:2]
            pr = f["properties"]
            seen[str(f["id"])] = {"id": str(f["id"]), "lon": lon, "lat": lat, "value": pr.get("object_value") or "",
                                  "type": pr.get("object_type"), "direction": pr.get("aligned_direction"),
                                  "last_seen": pr.get("last_seen_at")}
    return list(seen.values())
