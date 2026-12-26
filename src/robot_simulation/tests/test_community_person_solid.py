import json
from pathlib import Path
import struct
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
NAME = 'person_community_01_solid'
MODEL = ROOT / 'models' / NAME
NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


class CommunityPersonSolidTest(unittest.TestCase):
    def setUp(self):
        self.dae = ET.parse(MODEL / 'meshes' / (NAME + '.dae')).getroot()
        self.sdf = ET.parse(MODEL / 'model.sdf').getroot()

    def test_visual_has_requested_three_dimensional_bounds(self):
        points = []
        for source in self.dae.findall('.//c:source', NS):
            if source.get('id', '').endswith('_positions'):
                values = list(map(float, source.find('c:float_array', NS).text.split()))
                points.extend(zip(values[::3], values[1::3], values[2::3]))
        for axis, (low, high) in enumerate(((-0.025, 0.025), (-0.0025, 0.0025), (0, 0.15))):
            self.assertAlmostEqual(min(p[axis] for p in points), low, places=7)
            self.assertAlmostEqual(max(p[axis] for p in points), high, places=7)
            self.assertGreater(len({round(p[axis], 7) for p in points}), 10)
        self.assertEqual(self.dae.find('c:asset/c:unit', NS).get('meter'), '1')
        self.assertEqual(self.dae.findtext('c:asset/c:up_axis', namespaces=NS), 'Z_UP')

    def test_geometry_uses_colors_without_image_textures(self):
        self.assertFalse(self.dae.findall('.//c:image', NS))
        self.assertFalse(self.dae.findall('.//c:texture', NS))
        self.assertGreater(len(self.dae.findall('.//c:material', NS)), 5)
        triangle_count = sum(int(node.get('count')) for node in self.dae.findall('.//c:triangles', NS))
        self.assertGreater(triangle_count, 1000)
        with (MODEL / (NAME + '.glb')).open('rb') as stream:
            self.assertEqual(stream.read(4), b'glTF')
            stream.seek(12)
            size, kind = struct.unpack('<II', stream.read(8))
            self.assertEqual(kind, 0x4e4f534a)
            gltf = json.loads(stream.read(size))
        self.assertFalse(gltf.get('images'))
        self.assertGreater(len(gltf['meshes']), 20)

    def test_gazebo_collision_and_references(self):
        self.assertEqual(self.sdf.findtext('model/static'), 'true')
        self.assertEqual(self.sdf.findtext('.//mesh/scale'), '1 1 1')
        uri = self.sdf.findtext('.//mesh/uri')
        self.assertTrue((ROOT / 'models' / uri[len('model://'):]).is_file())
        self.assertEqual(self.sdf.findtext('.//collision/geometry/box/size'), '0.05 0.005 0.15')
        self.assertEqual(self.sdf.findtext('.//collision/pose'), '0 0 0.075 0 0 0')
        ids = {node.get('id') for node in self.dae.iter() if node.get('id')}
        for node in self.dae.iter():
            for key in ('url', 'target', 'source'):
                ref = node.get(key, '')
                if ref.startswith('#'):
                    self.assertIn(ref[1:], ids)


if __name__ == '__main__':
    unittest.main()
