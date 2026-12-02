"""Tile grid over Kosice and the progress ledger (data/tiles.json).

Tile id ``r{row:02d}c{col:02d}``: row 0 is the southern edge, col 0 the western edge.
Status per tile: pending -> fetched (OSM + Mapillary cached) -> built (part of a region build)
-> verified (checked by a person in CARLA). The ledger is committed so the team sees progress.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone

from . import DATA
from .geo import config

LEDGER = DATA / "tiles.json"
STATES = ("pending", "fetched", "built", "verified")


@dataclass(frozen=True)
class Tile:
    row: int
    col: int
    bbox: tuple[float, float, float, float]  # minlon, minlat, maxlon, maxlat

    @property
    def id(self) -> str:
        return f"r{self.row:02d}c{self.col:02d}"

    @property
    def center(self) -> tuple[float, float]:
        b = self.bbox
        return (b[0] + b[2]) / 2, (b[1] + b[3]) / 2


def grid_shape(cfg: dict | None = None) -> tuple[int, int]:
    cfg = cfg or config()
    minlon, minlat, maxlon, maxlat = cfg["bbox"]
    rows = math.ceil(round((maxlat - minlat) / cfg["tile_dlat"], 9))
    cols = math.ceil(round((maxlon - minlon) / cfg["tile_dlon"], 9))
    return rows, cols


def tile(row: int, col: int, cfg: dict | None = None) -> Tile:
    cfg = cfg or config()
    minlon, minlat, _, _ = cfg["bbox"]
    lo = minlon + col * cfg["tile_dlon"]
    la = minlat + row * cfg["tile_dlat"]
    return Tile(row, col, (round(lo, 6), round(la, 6),
                           round(lo + cfg["tile_dlon"], 6), round(la + cfg["tile_dlat"], 6)))


def parse_id(tid: str) -> Tile:
    tid = tid.strip().lower()
    if not (tid.startswith("r") and "c" in tid):
        raise ValueError(f"bad tile id {tid!r}, expected e.g. r08c09")
    r, c = tid[1:].split("c")
    rows, cols = grid_shape()
    row, col = int(r), int(c)
    if not (0 <= row < rows and 0 <= col < cols):
        raise ValueError(f"tile {tid} outside the grid {rows}x{cols}")
    return tile(row, col)


def all_tiles() -> list[Tile]:
    rows, cols = grid_shape()
    return [tile(r, c) for r in range(rows) for c in range(cols)]


def tile_at(lon: float, lat: float) -> Tile:
    cfg = config()
    minlon, minlat, _, _ = cfg["bbox"]
    return parse_id(f"r{int((lat - minlat) // cfg['tile_dlat']):02d}c{int((lon - minlon) // cfg['tile_dlon']):02d}")


def spiral_from(center: Tile) -> list[Tile]:
    """All tiles ordered by ring distance from ``center`` - the default growth order (city centre outwards)."""
    return sorted(all_tiles(), key=lambda t: (max(abs(t.row - center.row), abs(t.col - center.col)),
                                              abs(t.row - center.row) + abs(t.col - center.col), t.row, t.col))


def union_bbox(tiles: list[Tile]) -> tuple[float, float, float, float]:
    return (min(t.bbox[0] for t in tiles), min(t.bbox[1] for t in tiles),
            max(t.bbox[2] for t in tiles), max(t.bbox[3] for t in tiles))


# ---------------------------------------------------------------- ledger
def load_ledger() -> dict:
    if LEDGER.exists():
        return json.loads(LEDGER.read_text(encoding="utf-8"))
    return {"tiles": {}}


def save_ledger(ledger: dict) -> None:
    LEDGER.parent.mkdir(parents=True, exist_ok=True)
    ledger["tiles"] = dict(sorted(ledger["tiles"].items()))
    LEDGER.write_text(json.dumps(ledger, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")


def status(ledger: dict, tid: str) -> str:
    return ledger["tiles"].get(tid, {}).get("status", "pending")


def set_status(ledger: dict, tid: str, state: str, **info) -> None:
    if state not in STATES:
        raise ValueError(state)
    entry = ledger["tiles"].setdefault(tid, {})
    entry["status"] = state
    entry["updated"] = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    entry.update(info)
