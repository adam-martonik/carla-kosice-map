"""Command line: python -m kosicemap <command> ...

  status                     grid of tiles with their state (. pending, f fetched, B built, V verified)
  next [N]                   the next N tiles to do (spiral from the city centre)
  fetch TILES                download OSM + Mapillary for tiles into data/cache
  build TILES --name NAME    build one region (OpenDRIVE for CARLA) from the tiles
  build --all --name NAME    build everything fetched so far (the growing whole-city map)
  grow [N] --name NAME       fetch the next N tiles and rebuild the region with everything done so far
  verify TILES [--note ..]   mark tiles as checked in CARLA
  coverage                   write output/coverage.html (progress map)

TILES: ids like r10c08, rectangles like r09c07:r11c09, comma separated.
"""
from __future__ import annotations

import argparse
import json
import sys

from . import OUTPUT
from .build import build, fetch, safe_name
from .geo import config
from .grid import (STATES, all_tiles, grid_shape, load_ledger, parse_id, save_ledger, set_status,
                   spiral_from, status, tile, tile_at)

MARK = {"pending": ".", "fetched": "f", "built": "B", "verified": "V"}


def parse_tiles(spec: str):
    out = []
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        if ":" in part:
            a, b = (parse_id(p) for p in part.split(":"))
            for r in range(min(a.row, b.row), max(a.row, b.row) + 1):
                for c in range(min(a.col, b.col), max(a.col, b.col) + 1):
                    out.append(tile(r, c))
        else:
            out.append(parse_id(part))
    return list({t.id: t for t in out}.values())


def centre():
    return tile_at(*config()["origin"])


def next_tiles(n: int):
    led = load_ledger()
    return [t for t in spiral_from(centre()) if status(led, t.id) == "pending"][:n]


def done_tiles():
    led = load_ledger()
    return [t for t in all_tiles() if status(led, t.id) != "pending"]


def cmd_status(_):
    led = load_ledger()
    rows, cols = grid_shape()
    print("     " + "".join(f"{c % 100:02d}"[1] for c in range(cols)) + "   (col, last digit)")
    for r in reversed(range(rows)):
        line = "".join(MARK[status(led, tile(r, c).id)] for c in range(cols))
        print(f"r{r:02d}  {line}")
    counts = {s: 0 for s in STATES}
    for t in all_tiles():
        counts[status(led, t.id)] += 1
    print("  ".join(f"{s}: {n}" for s, n in counts.items()), f"(of {rows * cols})   centre = {centre().id}")
    for name, reg in led.get("regions", {}).items():
        print(f"region {name}: {len(reg['tiles'])} tiles, {reg['roads']} roads, "
              f"{reg['traffic_lights']} traffic lights, {reg['signs']} signs ({reg['built']})")


def cmd_next(a):
    for t in next_tiles(a.n):
        print(t.id, t.bbox)


def cmd_fetch(a):
    fetch(parse_tiles(a.tiles), force=a.force)


def cmd_build(a):
    tiles = done_tiles() if a.all else parse_tiles(a.tiles or "")
    if not tiles:
        sys.exit("no tiles given (use TILES or --all)")
    build(tiles, safe_name(a.name))


def cmd_grow(a):
    new = next_tiles(a.n)
    print("new tiles:", ", ".join(t.id for t in new) or "-")
    fetch(new)
    build(done_tiles(), safe_name(a.name))


def cmd_verify(a):
    led = load_ledger()
    for t in parse_tiles(a.tiles):
        set_status(led, t.id, "verified", note=a.note) if a.note else set_status(led, t.id, "verified")
    save_ledger(led)


def cmd_coverage(_):
    led = load_ledger()
    colors = {"pending": "#9aa0a6", "fetched": "#f2b134", "built": "#3a7bd5", "verified": "#2e9e5b"}
    feats = []
    for t in all_tiles():
        st = status(led, t.id)
        x0, y0, x1, y1 = t.bbox
        info = led["tiles"].get(t.id, {})
        feats.append({"type": "Feature", "properties": {"id": t.id, "status": st, "color": colors[st],
                                                        "info": info},
                      "geometry": {"type": "Polygon", "coordinates": [[[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]]]}})
    signs = []
    for name in led.get("regions", {}):
        p = OUTPUT / name / f"{name}_signs.geojson"
        if p.exists():
            signs += json.loads(p.read_text(encoding="utf-8"))["features"]
    html = COVERAGE_HTML.replace("__TILES__", json.dumps({"type": "FeatureCollection", "features": feats})) \
                        .replace("__SIGNS__", json.dumps({"type": "FeatureCollection", "features": signs}))
    OUTPUT.mkdir(exist_ok=True)
    out = OUTPUT / "coverage.html"
    out.write_text(html, encoding="utf-8")
    print(out)


COVERAGE_HTML = """<!doctype html><html><head><meta charset="utf-8"><title>Kosice CARLA map - coverage</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css">
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>html,body,#m{height:100%;margin:0;font:13px system-ui}
.lg{background:#fff;padding:6px 8px;border-radius:4px;line-height:18px}.lg i{display:inline-block;width:12px;height:12px;margin-right:6px}</style>
</head><body><div id="m"></div><script>
const tiles=__TILES__, signs=__SIGNS__;
const m=L.map('m').setView([48.7203,21.2581],13);
L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',{maxZoom:19,attribution:'&copy; OpenStreetMap'}).addTo(m);
L.geoJSON(tiles,{style:f=>({color:f.properties.color,weight:1,fillOpacity:f.properties.status==='pending'?0.05:0.3}),
 onEachFeature:(f,l)=>l.bindTooltip(f.properties.id+' - '+f.properties.status)}).addTo(m);
const sc={Stop:'#d93025',Yield:'#f29900',MaximumSpeed:'#1a73e8',PriorityRoad:'#fbbc04'};
L.geoJSON(signs,{pointToLayer:(f,ll)=>L.circleMarker(ll,{radius:4,weight:1,color:'#222',fillColor:sc[f.properties.name]||'#7b1fa2',fillOpacity:.9}),
 onEachFeature:(f,l)=>l.bindTooltip(f.properties.name+(f.properties.value&&f.properties.value!=='-1'?' '+f.properties.value:'')+' ('+f.properties.source+', road '+f.properties.road+' '+f.properties.orientation+')')}).addTo(m);
const lg=L.control({position:'topright'});lg.onAdd=()=>{const d=L.DomUtil.create('div','lg');
d.innerHTML=[['pending','#9aa0a6'],['fetched','#f2b134'],['built','#3a7bd5'],['verified','#2e9e5b']].map(([n,c])=>`<i style="background:${c}"></i>${n}`).join('<br>');return d};lg.addTo(m);
</script></body></html>"""


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m kosicemap", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status").set_defaults(fn=cmd_status)
    s = sub.add_parser("next"); s.add_argument("n", nargs="?", type=int, default=4); s.set_defaults(fn=cmd_next)
    s = sub.add_parser("fetch"); s.add_argument("tiles"); s.add_argument("--force", action="store_true"); s.set_defaults(fn=cmd_fetch)
    s = sub.add_parser("build"); s.add_argument("tiles", nargs="?"); s.add_argument("--all", action="store_true")
    s.add_argument("--name", default="kosice"); s.set_defaults(fn=cmd_build)
    s = sub.add_parser("grow"); s.add_argument("n", nargs="?", type=int, default=4); s.add_argument("--name", default="kosice")
    s.set_defaults(fn=cmd_grow)
    s = sub.add_parser("verify"); s.add_argument("tiles"); s.add_argument("--note"); s.set_defaults(fn=cmd_verify)
    sub.add_parser("coverage").set_defaults(fn=cmd_coverage)
    a = p.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()
