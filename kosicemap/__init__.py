"""Tile-by-tile builder of a realistic CARLA (OpenDRIVE) map of Kosice from OSM + Mapillary."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CONFIG = ROOT / "config" / "kosice.json"
DATA = ROOT / "data"
CACHE = DATA / "cache"
OUTPUT = ROOT / "output"
