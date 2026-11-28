from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gazebo_world import prepare_work_area_world


class GazeboWorkAreaTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.source = Path(self.temporary.name) / 'source.sdf'
        self.destination = Path(self.temporary.name) / 'area.sdf'
        # A translated car and road must not translate the safety area.
        self.source.write_text('''<sdf version="1.9"><world name="test">
            <model name="driving_pad"><pose>52 8 0 0 0 0</pose></model>
            <include><name>follow_car</name><pose>0 10 0 0 0 0</pose></include>
            </world></sdf>''', encoding='utf-8')

    def build(self, area):
        result = prepare_work_area_world(self.source, self.destination, area)
        self.assertEqual(result, self.destination)
        self.world = ET.parse(result).getroot().find('world')
        return self.world.find("model[@name='follow_work_area']")

    @staticmethod
    def components(visual):
        return ([float(x) for x in visual.findtext('pose').split()],
                [float(x) for x in visual.findtext('geometry/box/size').split()])

    def test_exact_north_east_bounds_and_no_car_offset(self):
        model = self.build({'north_min_m': -60, 'north_max_m': 22,
                            'east_min_m': -18, 'east_max_m': 118, 'margin_m': 5})
        expected = {'south': ([50, -60], [136, .45]),
                    'north': ([50, 22], [136, .45]),
                    'west': ([-18, -19], [.45, 82]),
                    'east': ([118, -19], [.45, 82])}
        for side, (position, size) in expected.items():
            visual = model.find(f"link/visual[@name='outer_{side}']")
            pose, dimensions = self.components(visual)
            self.assertEqual(pose[:2], position)
            self.assertEqual(dimensions[:2], size)
            self.assertGreater(pose[2] - dimensions[2] / 2, .031)
        self.assertEqual(self.world.findtext('include/pose'), '0 10 0 0 0 0')
        self.assertEqual(self.world.findtext("model[@name='driving_pad']/pose"), '52 8 0 0 0 0')

    def test_dashed_buffer_stays_inside_the_inset_rectangle(self):
        model = self.build({'north_min_m': -60, 'north_max_m': 22,
                            'east_min_m': -18, 'east_max_m': 118, 'margin_m': 5})
        visuals = [v for v in model.findall('link/visual') if v.get('name').startswith('inner_')]
        self.assertGreater(len(visuals), 4)
        for visual in visuals:
            pose, size = self.components(visual)
            side = visual.get('name').split('_')[1]
            if side in ('north', 'south'):
                self.assertEqual(pose[1], 17 if side == 'north' else -55)
                self.assertGreaterEqual(pose[0] - size[0] / 2, -13)
                self.assertLessEqual(pose[0] + size[0] / 2, 113)
            else:
                self.assertEqual(pose[0], 113 if side == 'east' else -13)
                self.assertGreaterEqual(pose[1] - size[1] / 2, -55)
                self.assertLessEqual(pose[1] + size[1] / 2, 17)
        north = sorted((self.components(v) for v in visuals if v.get('name').startswith('inner_north_')),
                       key=lambda value: value[0][0])
        for first, second in zip(north, north[1:]):
            self.assertLess(first[0][0] + first[1][0] / 2, second[0][0] - second[1][0] / 2)

    def test_markings_are_visual_only_and_replace_previous_overlay(self):
        self.build({})
        prepare_work_area_world(self.destination, self.destination, {})
        world = ET.parse(self.destination).getroot().find('world')
        models = world.findall("model[@name='follow_work_area']")
        self.assertEqual(len(models), 1)
        self.assertEqual(models[0].findtext('static'), 'true')
        self.assertEqual(models[0].findall('.//collision'), [])
        self.assertEqual(models[0].findall('.//sensor'), [])
        self.assertEqual(models[0].findall('.//plugin'), [])

    def test_invalid_geometry_is_rejected(self):
        for area in ({'north_max_m': -60}, {'east_max_m': -18},
                     {'margin_m': 0}, {'margin_m': 100},
                     {'north_min_m': float('nan')}, {'east_max_m': float('inf')}):
            with self.subTest(area=area), self.assertRaises(ValueError):
                prepare_work_area_world(self.source, self.destination, area)


if __name__ == '__main__':
    unittest.main()
