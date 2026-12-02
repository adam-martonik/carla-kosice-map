"""One fixed metric frame for the whole city, so every tile and every region build share coordinates.

Transverse Mercator centred on the Kosice origin: x = east, y = north (metres). The same proj string is
passed to netconvert, so OpenDRIVE x/y and Mapillary detections land in the same frame.
"""
from __future__ import annotations

import json
import math
from functools import lru_cache

from pyproj import Transformer

from . import CONFIG


@lru_cache(maxsize=1)
def config() -> dict:
    return json.loads(CONFIG.read_text(encoding="utf-8"))


def proj_string(cfg: dict | None = None) -> str:
    lon0, lat0 = (cfg or config())["origin"]
    return f"+proj=tmerc +lat_0={lat0} +lon_0={lon0} +k=1 +x_0=0 +y_0=0 +ellps=WGS84 +units=m +no_defs"


@lru_cache(maxsize=4)
def _tf(proj: str, inverse: bool) -> Transformer:
    if inverse:
        return Transformer.from_crs(proj, "EPSG:4326", always_xy=True)
    return Transformer.from_crs("EPSG:4326", proj, always_xy=True)


def to_xy(lon: float, lat: float) -> tuple[float, float]:
    return _tf(proj_string(), False).transform(lon, lat)


def to_lonlat(x: float, y: float) -> tuple[float, float]:
    return _tf(proj_string(), True).transform(x, y)


def meters_to_deg(m: float, lat: float) -> tuple[float, float]:
    """(dlon, dlat) that span roughly m metres at latitude lat."""
    dlat = m / 111_320.0
    dlon = m / (111_320.0 * math.cos(math.radians(lat)))
    return dlon, dlat


def compass_to_math_deg(compass: float) -> float:
    """Compass bearing (0 = north, clockwise) -> math heading (0 = east, counter-clockwise)."""
    return (90.0 - compass) % 360.0


def angle_diff(a: float, b: float) -> float:
    """Smallest absolute difference of two angles in degrees (0..180)."""
    d = (a - b) % 360.0
    return min(d, 360.0 - d)
