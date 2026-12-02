"""Region build: tiles -> merged + Mapillary-enriched OSM -> netconvert -> CARLA-ready OpenDRIVE.

A region is any set of tiles. Neighbouring tiles are always built together from the raw cache (one
netconvert run), so roads across tile borders are continuous - growing the map means building a larger
region, never gluing finished OpenDRIVE files.
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

from . import OUTPUT, ROOT, mapillary, osm
from .enrich import enrich, osm_sign_observations
from .geo import config, meters_to_deg, proj_string, to_lonlat
from .grid import Tile, load_ledger, save_ledger, set_status, status, union_bbox
from .signals import carla_traffic_lights, classify, place_signs
from .xodr import OpenDrive

NETCONVERT_OPTS = [
    "--geometry.remove", "--roundabouts.guess", "--ramps.guess",
    "--junctions.join", "--junctions.corner-detail", "5", "--junctions.internal-link-detail", "5",
    "--tls.guess-signals", "--tls.discard-simple", "--tls.join", "--tls.default-type", "actuated",
    "--osm.turn-lanes", "--osm.lane-access", "--osm.sidewalks", "--osm.crossings",
    "--sidewalks.guess", "--crossings.guess",
    "--edges.join-tram-dist", "1.6",
    "--remove-edges.isolated", "--output.original-names",
    "--offset.disable-normalization", "true",
    "--no-warnings", "--ignore-errors",
]


def mapping() -> dict:
    return json.loads((ROOT / "config" / "sign_mapping.json").read_text(encoding="utf-8"))


def netconvert_exe() -> str:
    exe = shutil.which("netconvert")
    if exe:
        return exe
    cand = Path(sys.executable).parent / ("netconvert.exe" if sys.platform == "win32" else "netconvert")
    if cand.exists():
        return str(cand)
    try:
        import sumo  # eclipse-sumo wheel
        for p in (Path(sumo.SUMO_HOME) / "bin").glob("netconvert*"):
            return str(p)
    except ImportError:
        pass
    raise RuntimeError("netconvert not found - pip install eclipse-sumo")


def fetch(tiles: list[Tile], force: bool = False, log=print) -> dict:
    ledger = load_ledger()
    has_token = mapillary.token() is not None
    if not has_token:
        log("! MAPILLARY_TOKEN not set - downloading OSM only (signs will come from OSM stop/give-way nodes)")
    for t in tiles:
        t0 = time.time()
        op = osm.fetch_tile(t, force)
        mp = mapillary.fetch_tile(t, force) if has_token else None
        n_mly = len(json.loads(mp.read_text(encoding="utf-8"))["features"]) if mp else None
        prev = status(ledger, t.id)
        set_status(ledger, t.id, prev if prev in ("built", "verified") and not force else "fetched",
                   osm_kb=op.stat().st_size // 1024, mapillary_features=n_mly)
        save_ledger(ledger)
        log(f"  {t.id}: osm {op.stat().st_size // 1024} kB, mapillary {n_mly if n_mly is not None else '-'} "
            f"features ({time.time() - t0:.0f} s)")
    return ledger


def build(tiles: list[Tile], name: str, log=print) -> Path:
    cfg = config()
    fetch(tiles, log=log)
    out = OUTPUT / name
    out.mkdir(parents=True, exist_ok=True)
    ids = sorted(t.id for t in tiles)
    log(f"building region '{name}' from {len(ids)} tiles")

    # 1. merge + enrich OSM
    tree = osm.merge([osm.tile_path(t) for t in tiles])
    feats = mapillary.load([mapillary.tile_path(t) for t in tiles])
    rep_enrich = enrich(tree, feats, mapping(), cfg["highway_types"])
    idx = rep_enrich.pop("_index")
    osm_path = out / f"{name}.osm"
    tree.write(osm_path, encoding="UTF-8", xml_declaration=True)

    # 2. netconvert
    b = union_bbox(tiles)
    dlon, dlat = meters_to_deg(60, (b[1] + b[3]) / 2)
    raw = out / f"{name}.raw.xodr"
    cmd = [netconvert_exe(), "--osm-files", str(osm_path), "--proj", proj_string(cfg),
           "--keep-edges.in-geo-boundary", f"{b[0] - dlon},{b[1] - dlat},{b[2] + dlon},{b[3] + dlat}",
           *NETCONVERT_OPTS, "-o", str(out / f"{name}.net.xml"), "--opendrive-output", str(raw)]
    t0 = time.time()
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"netconvert failed:\n{res.stderr[-3000:]}")
    log(f"  netconvert ok ({time.time() - t0:.0f} s)")

    # 3. signals
    od = OpenDrive(raw)
    rep_tl = carla_traffic_lights(od)
    obs_mly, unmapped = classify(feats, mapping())
    obs_osm = osm_sign_observations(idx)
    rep_signs = place_signs(od, obs_mly + obs_osm)
    xodr = out / f"{name}.xodr"
    od.write(xodr)
    raw.unlink()

    # 4. report + GeoJSON of placed signs for review
    gj = {"type": "FeatureCollection", "features": []}
    for p in rep_signs["signs"]:
        road = od.roads[p["road"]]
        x, y, _ = road.pose(p["s"])
        lon, lat = to_lonlat(x, y)
        gj["features"].append({"type": "Feature", "geometry": {"type": "Point", "coordinates": [lon, lat]},
                               "properties": {k: v for k, v in p.items()}})
    (out / f"{name}_signs.geojson").write_text(json.dumps(gj, ensure_ascii=False), encoding="utf-8")
    report = {
        "region": name, "tiles": ids, "bbox": b, "proj": proj_string(cfg),
        "roads": len(od.roads), "junctions": len(od.junctions),
        "crosswalks": sum(1 for o in od.root.iter("object") if o.get("type") == "crosswalk"),
        "mapillary_features": len(feats),
        "enrich": {k: (len(v) if isinstance(v, list) else v) for k, v in rep_enrich.items()},
        "traffic_lights": rep_tl,
        "signs": {k: v for k, v in rep_signs.items() if k not in ("signs", "unplaced_ids")},
        "mapillary_unmapped_sign_values": dict(list(unmapped.items())[:40]),
        "details": {"enrich": rep_enrich, "unplaced_signs": rep_signs["unplaced_ids"]},
    }
    (out / "report.json").write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding="utf-8")

    ledger = load_ledger()
    for t in tiles:
        if status(ledger, t.id) != "verified":
            set_status(ledger, t.id, "built", region=name)
    regions = ledger.setdefault("regions", {})
    regions[name] = {"tiles": ids, "roads": len(od.roads), "traffic_lights": rep_tl["traffic_lights"],
                     "signs": rep_signs["placed"], "built": time.strftime("%Y-%m-%dT%H:%M:%S")}
    save_ledger(ledger)
    log(f"  -> {xodr}  roads {len(od.roads)}, junctions {len(od.junctions)}, traffic lights "
        f"{rep_tl['traffic_lights']} in {rep_tl['controllers']} phase groups, signs {rep_signs['placed']}")
    return xodr


def safe_name(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", s)
