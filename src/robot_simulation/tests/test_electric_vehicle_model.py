import json
from pathlib import Path
import struct
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
NAME = "electric_vehicle_3d"
MODEL = ROOT / "models" / NAME
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


class ElectricVehicleModelTest(unittest.TestCase):
    def setUp(self):
        self.dae = ET.parse(MODEL / "meshes" / (NAME + ".dae")).getroot()
        self.sdf = ET.parse(MODEL / "model.sdf").getroot()

    def test_visual_has_person_scale_bounds(self):
        points = []
        for source in self.dae.findall(".//c:source", NS):
            if source.get("id", "").endswith("_positions"):
                values = list(map(float, source.find("c:float_array", NS).text.split()))
                points.extend(zip(values[::3], values[1::3], values[2::3]))
        bounds = [(min(p[i] for p in points), max(p[i] for p in points)) for i in range(3)]
        self.assertAlmostEqual(bounds[0][0], -0.07, places=6)
        self.assertAlmostEqual(bounds[0][1], 0.07, places=6)
        self.assertAlmostEqual(bounds[1][0], -0.025, places=6)
        self.assertAlmostEqual(bounds[1][1], 0.025, places=6)
        self.assertAlmostEqual(bounds[2][0], 0.0, places=6)
        self.assertAlmostEqual(bounds[2][1], 0.10, places=6)
        self.assertEqual(self.dae.find("c:asset/c:unit", NS).get("meter"), "1")
        self.assertEqual(self.dae.findtext("c:asset/c:up_axis", namespaces=NS), "Z_UP")

    def test_is_real_geometry_without_image_texture(self):
        self.assertFalse(self.dae.findall(".//c:image", NS))
        self.assertFalse(self.dae.findall(".//c:texture", NS))
        self.assertGreater(len(self.dae.findall(".//c:material", NS)), 4)
        self.assertGreater(sum(int(node.get("count")) for node in self.dae.findall(".//c:triangles", NS)), 5000)
        with (MODEL / (NAME + ".glb")).open("rb") as stream:
            self.assertEqual(stream.read(4), b"glTF")
            stream.seek(12)
            size, kind = struct.unpack("<II", stream.read(8))
            self.assertEqual(kind, 0x4E4F534A)
            gltf = json.loads(stream.read(size))
        self.assertFalse(gltf.get("images"))
        self.assertGreater(len(gltf.get("meshes", [])), 20)

    def test_gazebo_references_and_collisions(self):
        self.assertEqual(self.sdf.find("model").get("name"), NAME)
        self.assertEqual(self.sdf.findtext("model/static"), "true")
        self.assertEqual(self.sdf.findtext(".//mesh/scale"), "1 1 1")
        uri = self.sdf.findtext(".//mesh/uri")
        self.assertTrue((ROOT / "models" / uri[len("model://"):]).is_file())
        self.assertGreaterEqual(len(self.sdf.findall(".//collision")), 4)
        ids = {node.get("id") for node in self.dae.iter() if node.get("id")}
        for node in self.dae.iter():
            for key in ("url", "target", "source"):
                ref = node.get(key, "")
                if ref.startswith("#"):
                    self.assertIn(ref[1:], ids)


if __name__ == "__main__":
    unittest.main()
