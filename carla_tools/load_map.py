"""Load a built region into a running CARLA server and check it.

    python carla_tools/load_map.py output/centrum/centrum.xodr [--host localhost --port 2000]
           [--goto r10c08 | --goto 21.2581,48.7203] [--draw-signs 60]

Uses CARLA's OpenDRIVE standalone mode (client.generate_opendrive_world): road mesh, sidewalks,
traffic lights and the stop / yield / speed-limit signs are generated from the file. Prints what CARLA
actually created (landmarks by type, traffic lights, groups) so it can be compared with report.json.
"""
from __future__ import annotations

import argparse
import collections
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("xodr")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--vertex-distance", type=float, default=2.0)
    ap.add_argument("--max-road-length", type=float, default=50.0)
    ap.add_argument("--wall-height", type=float, default=0.0)
    ap.add_argument("--extra-width", type=float, default=0.6)
    ap.add_argument("--goto", help="tile id (r10c08) or lon,lat to put the spectator above")
    ap.add_argument("--draw-signs", type=float, default=0.0, help="draw landmark labels for N seconds")
    ap.add_argument("--no-load", action="store_true", help="only inspect the currently loaded world")
    a = ap.parse_args()

    import carla  # noqa: needs the carla wheel matching the server version

    client = carla.Client(a.host, a.port)
    client.set_timeout(a.timeout)
    if not a.no_load:
        data = Path(a.xodr).read_text(encoding="utf-8")
        params = carla.OpendriveGenerationParameters(
            vertex_distance=a.vertex_distance, max_road_length=a.max_road_length, wall_height=a.wall_height,
            additional_width=a.extra_width, smooth_junctions=True, enable_mesh_visibility=True)
        print(f"generating world from {a.xodr} ({len(data) // 1024} kB) ...")
        world = client.generate_opendrive_world(data, params)
    else:
        world = client.get_world()
    cmap = world.get_map()

    lm = cmap.get_all_landmarks()
    by = collections.Counter(f"{l.type}:{l.name}" for l in lm)
    tls = world.get_actors().filter("traffic.traffic_light*")
    signs = world.get_actors().filter("traffic.*")
    groups = {tuple(sorted(x.id for x in tl.get_group_traffic_lights())) for tl in tls}
    print(f"landmarks: {len(lm)}  traffic-light actors: {len(tls)} in {len(groups)} groups  "
          f"traffic actors total: {len(signs)}")
    for k, n in by.most_common(25):
        print(f"  {n:5d}  {k}")
    bad = [l for l in lm if l.waypoint is None or l.waypoint.lane_type != carla.LaneType.Driving]
    print(f"landmarks not on a driving lane: {len(bad)}")
    rep = Path(a.xodr).with_name("report.json")
    if rep.exists():
        r = json.loads(rep.read_text(encoding="utf-8"))
        print(f"report.json: traffic lights {r['traffic_lights']['traffic_lights']}, signs {r['signs']['placed']}")

    if a.goto:
        from kosicemap.geo import to_xy
        if "," in a.goto:
            lon, lat = map(float, a.goto.split(","))
        else:
            from kosicemap.grid import parse_id
            lon, lat = parse_id(a.goto).center
        x, y = to_xy(lon, lat)
        # OpenDRIVE is right-handed (y north), CARLA/UE is left-handed: y flips
        world.get_spectator().set_transform(carla.Transform(carla.Location(x=x, y=-y, z=180.0),
                                                            carla.Rotation(pitch=-90.0)))
        print(f"spectator above {lon:.5f},{lat:.5f} -> carla ({x:.1f}, {-y:.1f})")

    if a.draw_signs > 0:
        for l in lm:
            tr = l.transform
            label = l.name + (f" {int(l.value)}" if l.value and l.value > 0 else "")
            world.debug.draw_string(tr.location + carla.Location(z=2.5), label, False,
                                    carla.Color(255, 60, 60), a.draw_signs, True)
            fwd = tr.get_forward_vector()
            world.debug.draw_arrow(tr.location + carla.Location(z=1.0),
                                   tr.location + carla.Location(x=2 * fwd.x, y=2 * fwd.y, z=1.0),
                                   0.1, 0.3, carla.Color(60, 160, 255), a.draw_signs)
        print(f"drew {len(lm)} landmark labels for {a.draw_signs:.0f} s")


if __name__ == "__main__":
    main()
