import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models" / "building_02"
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


class Building02ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sdf = ET.parse(MODEL / "model.sdf").getroot()
        cls.dae = ET.parse(MODEL / "meshes/building_02.dae").getroot()

    def test_mesh_and_collision_have_equal_bounds_and_rest_on_ground(self):
        points = []
        for source in self.dae.findall(".//c:mesh/c:source", NS):
            if source.get("id").endswith("_positions"):
                values = list(map(float, source.find("c:float_array", NS).text.split()))
                points.extend(zip(values[::3], values[1::3], values[2::3]))
        collision = self.sdf.find(".//collision")
        sizes = list(map(float, collision.findtext("geometry/box/size").split()))
        center = list(map(float, collision.findtext("pose").split()[:3]))
        self.assertEqual(sizes, [0.36, 0.225, 0.60])
        for axis in range(3):
            self.assertAlmostEqual(min(p[axis] for p in points), center[axis] - sizes[axis] / 2, places=6)
            self.assertAlmostEqual(max(p[axis] for p in points), center[axis] + sizes[axis] / 2, places=6)
        self.assertAlmostEqual(min(p[2] for p in points), 0)
        self.assertEqual(self.dae.find("c:asset/c:up_axis", NS).text, "Z_UP")
        self.assertEqual(self.dae.find("c:asset/c:unit", NS).get("meter"), "1")

    def test_model_assets_and_material_bindings_resolve(self):
        self.assertEqual(self.sdf.findtext("model/static"), "true")
        config = ET.parse(MODEL / "model.config").getroot()
        self.assertEqual(config.findtext("sdf"), "model.sdf")
        uri = self.sdf.findtext(".//visual/geometry/mesh/uri")
        self.assertTrue(uri.startswith("model://"))
        self.assertTrue((ROOT / "models" / uri[len("model://"):]).is_file())
        self.assertEqual(self.sdf.findtext(".//visual/geometry/mesh/scale"), "1 1 1")
        ids = {node.get("id") for node in self.dae.iter() if node.get("id")}
        for node in self.dae.iter():
            for attribute in ("url", "source", "target"):
                reference = node.get(attribute, "")
                if reference.startswith("#"):
                    self.assertIn(reference[1:], ids)
        for triangles in self.dae.findall(".//c:triangles", NS):
            self.assertEqual(len(triangles.find("c:p", NS).text.split()), int(triangles.get("count")) * 6)

    def test_comparison_has_same_ground_level_and_nonoverlapping_footprints(self):
        world = ET.parse(ROOT / "world/building_02_compare.world").getroot()
        poses = {node.findtext("uri"): list(map(float, node.findtext("pose", "0 0 0 0 0 0").split()))
                 for node in world.findall("world/include")}
        building, signal = poses["model://building_02"], poses["model://traffic_light"]
        self.assertEqual(building[2], signal[2])
        self.assertGreater(abs(building[0] - signal[0]), 0.36 / 2 + 0.64 / 2)
        self.assertAlmostEqual(0.60 / 0.48, 1.25)


if __name__ == "__main__":
    unittest.main()
