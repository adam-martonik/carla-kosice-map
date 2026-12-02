"""Offline tests (no network, no CARLA): python -m unittest discover -s tests -v"""
import math
import tempfile
import textwrap
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from kosicemap import grid
from kosicemap.build import mapping
from kosicemap.enrich import enrich, osm_sign_observations
from kosicemap.geo import compass_to_math_deg, to_lonlat, to_xy
from kosicemap.signals import carla_traffic_lights, classify, place_signs
from kosicemap.xodr import OpenDrive

# straight two-way road along +x (east): 2 driving lanes + sidewalk per side, then a junction, then road 2
XODR = textwrap.dedent("""\
    <?xml version="1.0" encoding="UTF-8"?>
    <OpenDRIVE>
      <header revMajor="1" revMinor="4"/>
      <road name="A" length="100" id="1" junction="-1">
        <link><successor elementType="junction" elementId="9"/></link>
        <planView><geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
        <lanes><laneSection s="0">
          <left>
            <lane id="2" type="sidewalk"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane>
            <lane id="1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane>
          </left>
          <center><lane id="0" type="none"/></center>
          <right>
            <lane id="-1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane>
            <lane id="-2" type="sidewalk"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane>
          </right>
        </laneSection></lanes>
        <signals>
          <signal id="s0" s="99" t="-1.6" orientation="+" dynamic="yes" country="OpenDRIVE" type="1000011" subtype="10"><validity fromLane="-1" toLane="-1"/></signal>
          <signal id="s1" s="99" t="-1.6" orientation="+" dynamic="yes" country="OpenDRIVE" type="1000011" subtype="30"><validity fromLane="-1" toLane="-1"/></signal>
        </signals>
      </road>
      <road name="B" length="50" id="2" junction="-1">
        <link><predecessor elementType="junction" elementId="9"/></link>
        <planView><geometry s="0" x="120" y="0" hdg="0" length="50"><arc curvature="0.01"/></geometry></planView>
        <lanes><laneSection s="0">
          <left><lane id="1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></left>
          <center><lane id="0" type="none"/></center>
          <right><lane id="-1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></right>
        </laneSection></lanes>
        <signals>
          <signal id="s2" s="1" t="1.6" orientation="-" dynamic="yes" country="OpenDRIVE" type="1000011" subtype="30"><validity fromLane="1" toLane="1"/></signal>
        </signals>
      </road>
      <controller id="tls1"><control signalId="s0"/><control signalId="s1"/><control signalId="s2"/></controller>
      <junction id="9" name="j"/>
    </OpenDRIVE>
    """)


def load_od():
    d = tempfile.mkdtemp()
    p = Path(d) / "t.xodr"
    p.write_text(XODR, encoding="utf-8")
    return OpenDrive(p)


class Geo(unittest.TestCase):
    def test_roundtrip_and_compass(self):
        x, y = to_xy(21.27, 48.73)
        lon, lat = to_lonlat(x, y)
        self.assertAlmostEqual(lon, 21.27, places=7)
        self.assertAlmostEqual(lat, 48.73, places=7)
        self.assertGreater(x, 0)
        self.assertGreater(y, 0)
        self.assertEqual(compass_to_math_deg(0), 90)   # north
        self.assertEqual(compass_to_math_deg(90), 0)   # east

    def test_grid(self):
        rows, cols = grid.grid_shape()
        self.assertEqual(len(grid.all_tiles()), rows * cols)
        t = grid.tile_at(21.2581, 48.7203)
        self.assertEqual(grid.parse_id(t.id), t)
        self.assertEqual(grid.spiral_from(t)[0], t)
        x0, y0, x1, y1 = t.bbox
        self.assertTrue(x0 <= 21.2581 < x1 and y0 <= 48.7203 < y1)


class Xodr(unittest.TestCase):
    def test_geometry_and_lanes(self):
        od = load_od()
        a, b = od.roads["1"], od.roads["2"]
        self.assertEqual(a.pose(50)[:2], (50.0, 0.0))
        x, y, h = b.pose(50)
        # arc of radius 100 over 50 m
        self.assertAlmostEqual(x, 120 + 100 * math.sin(0.5), places=6)
        self.assertAlmostEqual(y, 100 * (1 - math.cos(0.5)), places=6)
        self.assertAlmostEqual(h, 0.5, places=6)
        self.assertAlmostEqual(a.edge_t(10, "right"), -3.5)
        self.assertAlmostEqual(a.edge_t(10, "right", curb=False), -5.5)
        self.assertEqual(a.driving_lane_ids(10, "left"), [1])
        near = od.nearby(30, -2, 10)
        self.assertEqual(near[0][1].id, "1")
        self.assertAlmostEqual(near[0][3], -2.0)


class Signs(unittest.TestCase):
    def test_traffic_lights_regrouped(self):
        od = load_od()
        rep = carla_traffic_lights(od)
        sigs = [s for s in od.root.iter("signal")]
        self.assertEqual(rep["traffic_lights"], 2)  # one per approach, not one per arrow
        self.assertTrue(all(s.get("type") == "1000001" for s in sigs))
        # opposite approaches (east-bound on A, west-bound on B) share one phase group
        self.assertEqual(rep["controllers"], 1)
        self.assertEqual(len(od.junctions["9"].findall("controller")), 1)

    def test_mapillary_sign_orientation(self):
        od = load_od()
        lon, lat = to_lonlat(40, -4.5)
        lon2, lat2 = to_lonlat(60, 4.5)
        feats = [
            # stop sign right of road A facing west (270) -> read by east-bound traffic -> right lanes, '+'
            {"id": "1", "lon": lon, "lat": lat, "value": "regulatory--stop--g1", "type": "traffic_sign", "direction": 270},
            # 50 km/h left of road A facing east -> west-bound traffic -> '-'
            {"id": "2", "lon": lon2, "lat": lat2, "value": "regulatory--maximum-speed-limit-50--g1",
             "type": "traffic_sign", "direction": 90},
            {"id": "3", "lon": lon2, "lat": lat2, "value": "complementary--something--g1", "type": "traffic_sign",
             "direction": 90},
            {"id": "4", "lon": lon2, "lat": lat2, "value": "object--traffic-light--general-upright", "type": "point",
             "direction": 90},
        ]
        obs, unmapped = classify(feats, mapping())
        self.assertEqual(len(obs), 2)
        self.assertEqual(unmapped, {"complementary--something--g1": 1})
        rep = place_signs(od, obs)
        self.assertEqual(rep["placed"], 2)
        by = {s["name"]: s for s in rep["signs"]}
        self.assertEqual(by["Stop"]["orientation"], "+")
        self.assertEqual(by["MaximumSpeed"]["orientation"], "-")
        self.assertEqual(by["MaximumSpeed"]["value"], "50")
        el = {s.get("id"): s for s in od.root.iter("signal")}
        self.assertEqual(el["mly1"].find("validity").get("fromLane"), "-1")
        self.assertAlmostEqual(float(el["mly1"].get("t")), -4.1)  # 0.6 m behind the right curb
        self.assertAlmostEqual(float(el["mly2"].get("t")), 4.1)

    def test_duplicates_merged(self):
        od = load_od()
        obs = [{"id": f"o{i}", "x": 40 + i, "y": -4, "type": "206", "subtype": "-1", "name": "Stop",
                "travel_hdg": 0.0, "source": "mapillary"} for i in range(3)]
        rep = place_signs(od, obs)
        self.assertEqual((rep["placed"], rep["duplicates_merged"]), (1, 2))


OSM = """<?xml version="1.0"?><osm version="0.6">
{nodes}
<way id="100"><nd ref="1"/><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/></way>
<way id="200"><nd ref="4"/><nd ref="2"/><nd ref="5"/><tag k="highway" v="residential"/></way>
<way id="300"><nd ref="2"/><nd ref="6"/><nd ref="7"/><tag k="highway" v="residential"/></way>
</osm>"""


class Enrich(unittest.TestCase):
    def tree(self):
        pts = {1: (-100, 0), 2: (0, 0), 3: (100, 0), 4: (0, -100), 5: (0, 100), 6: (100, 100), 7: (200, 100)}
        nodes = []
        for i, (x, y) in pts.items():
            lon, lat = to_lonlat(x, y)
            tag = '<tag k="highway" v="stop"/>' if i == 6 else ""
            nodes.append(f'<node id="{i}" lat="{lat:.8f}" lon="{lon:.8f}">{tag}</node>')
        return ET.ElementTree(ET.fromstring(OSM.format(nodes="\n".join(nodes))))

    def test_light_and_crossing(self):
        tree = self.tree()
        l1 = to_lonlat(8, 6)
        c1 = to_lonlat(-50, 2)
        feats = [{"id": "L", "lon": l1[0], "lat": l1[1], "value": "object--traffic-light--general-upright"},
                 {"id": "C", "lon": c1[0], "lat": c1[1], "value": "marking--discrete--crosswalk-zebra"}]
        rep = enrich(tree, feats, mapping(), ["residential"])
        idx = rep.pop("_index")
        self.assertEqual(rep["tls_added"][0]["osm_node"], "2")
        self.assertEqual(len(rep["crossings_added"]), 1)
        nid = rep["crossings_added"][0]["osm_node"]
        self.assertTrue(nid.startswith("-"))
        refs = [nd.get("ref") for nd in tree.getroot().find("way[@id='100']").findall("nd")]
        self.assertEqual(refs, ["1", nid, "2", "3"])
        # stop on way 300 at node 6: travels toward junction node 2 -> heading west-south-west (-135 deg)
        obs = osm_sign_observations(idx)
        self.assertEqual(len(obs), 1)
        self.assertAlmostEqual(math.degrees(obs[0]["travel_hdg"]), -135.0, delta=0.5)


if __name__ == "__main__":
    unittest.main()
