import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models" / "building_03"
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


class Building03ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sdf = ET.parse(MODEL / "model.sdf").getroot()
        cls.dae = ET.parse(MODEL / "meshes/building_03.dae").getroot()

    def test_mesh_bounds_are_scene_scale_and_rest_on_ground(self):
        points = []
        for source in self.dae.findall(".//c:mesh/c:source", NS):
            if source.get("id", "").endswith("_positions"):
                values = list(map(float, source.find("c:float_array", NS).text.split()))
                points.extend(zip(values[::3], values[1::3], values[2::3]))
        bounds = [(min(p[axis] for p in points), max(p[axis] for p in points)) for axis in range(3)]
        self.assertAlmostEqual(bounds[0][1] - bounds[0][0], 0.52, places=6)
        self.assertAlmostEqual(bounds[1][1] - bounds[1][0], 0.40, places=6)
        self.assertAlmostEqual(bounds[2][1] - bounds[2][0], 0.60, places=6)
        self.assertAlmostEqual(bounds[2][0], 0.0, places=6)
        self.assertEqual(self.dae.find("c:asset/c:up_axis", NS).text, "Z_UP")
        self.assertEqual(self.dae.find("c:asset/c:unit", NS).get("meter"), "1")

    def test_static_model_assets_and_internal_dae_references_resolve(self):
        self.assertEqual(self.sdf.findtext("model/static"), "true")
        config = ET.parse(MODEL / "model.config").getroot()
        self.assertEqual(config.findtext("sdf"), "model.sdf")
        uri = self.sdf.findtext(".//visual/geometry/mesh/uri")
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

    def test_u_shape_collision_boxes_cover_ground_and_expected_footprint(self):
        collisions = self.sdf.findall(".//collision")
        self.assertEqual({node.get("name") for node in collisions}, {"left_wing", "right_wing", "back_wing"})
        for collision in collisions:
            pose = list(map(float, collision.findtext("pose").split()))
            size = list(map(float, collision.findtext("geometry/box/size").split()))
            self.assertGreaterEqual(pose[2] - size[2] / 2, -1e-9)
            self.assertLessEqual(pose[2] + size[2] / 2, 0.60 + 1e-9)
            self.assertGreater(size[0], 0)
            self.assertGreater(size[1], 0)
            self.assertGreater(size[2], 0)


if __name__ == "__main__":
    unittest.main()
