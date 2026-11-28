import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gazebo_landing import make_world
from landing_board_damage import (PROFILES, VISUAL_PREFIX, apply_world_damage,
                                  damage_shapes, render_board)
from gepard_vision.detection import ArucoDetector, marker_image


class LandingBoardDamageTests(unittest.TestCase):
    def make_scene(self, directory, visible=True):
        source = Path(directory)/'source.sdf'
        destination = Path(directory)/'landing.sdf'
        source.write_text('<sdf version="1.9"><world name="test"><model name="ground">'
                          '<link name="ground"><collision name="ground"><geometry>'
                          '<box><size>100 100 .1</size></box></geometry></collision>'
                          '</link></model></world></sdf>')
        make_world(source, destination, board_visible=visible)
        return destination

    def test_profile_determinism_serializable_and_bounded_geometry(self):
        for profile in PROFILES:
            with self.subTest(profile=profile):
                shapes = damage_shapes(profile)
                self.assertEqual(shapes, json.loads(json.dumps(damage_shapes(profile))))
                self.assertLessEqual(len(shapes), 45)
                for shape in shapes:
                    self.assertGreater(shape['width_m'], 0)
                    self.assertGreater(shape['height_m'], 0)
                    self.assertTrue(all(0 <= c <= 1 for c in shape['color_rgb']))
                    c, s = abs(math.cos(shape['yaw_rad'])), abs(math.sin(shape['yaw_rad']))
                    extent_x = (c*shape['width_m']+s*shape['height_m'])/2
                    extent_y = (s*shape['width_m']+c*shape['height_m'])/2
                    self.assertLessEqual(abs(shape['x_m'])+extent_x, .4)
                    self.assertLessEqual(abs(shape['y_m'])+extent_y, .4)
        self.assertEqual(damage_shapes('clean'), [])
        self.assertNotEqual(damage_shapes('worn', 17), damage_shapes('worn', 18))

    def test_clean_raster_is_original_id_and_physical_dimensions(self):
        board = render_board('clean', pixels=700)
        self.assertEqual(board.shape, (700, 700, 3))
        self.assertEqual(board.dtype, np.uint8)
        self.assertTrue(np.all(board[:70] == 255))
        self.assertTrue(np.all(board[:, :70] == 255))
        np.testing.assert_array_equal(board[70:630, 70:630, 0], marker_image(0, 560))
        observation = ArucoDetector().detect(board[:, :, ::-1].copy())
        self.assertIsNotNone(observation)
        self.assertEqual(observation.marker_id, 0)
        np.testing.assert_allclose(observation.center, [349.5, 349.5], atol=.2)

    def test_scratches_and_corner_damage_are_visible_on_the_print(self):
        clean = render_board('clean')
        worn = render_board('worn')
        severe = render_board('severe')
        # Printed upper-left corner at (-.265,+.265), independently mapped
        # into the image; severe wear must erase the black corner there.
        self.assertTrue(np.all(clean[169, 169] == 0))
        np.testing.assert_array_equal(severe[169, 169], [209, 230, 235])
        self.assertGreater(np.count_nonzero(np.any(worn != clean, axis=2)), 5000)
        self.assertGreater(np.count_nonzero(np.any(severe != clean, axis=2)),
                           np.count_nonzero(np.any(worn != clean, axis=2)))

    def test_world_changes_only_overlay_visuals_and_is_idempotent(self):
        with tempfile.TemporaryDirectory() as directory:
            world = self.make_scene(directory)
            original = ET.tostring(ET.parse(world).getroot())
            metadata = apply_world_damage(world, 'worn')
            first = world.read_bytes()
            self.assertEqual(metadata['shape_count'], 24)
            self.assertFalse(metadata['physics_modified'])
            self.assertEqual(metadata, apply_world_damage(world, 'worn'))
            self.assertEqual(first, world.read_bytes())
            tree = ET.parse(world)
            deck = tree.getroot().find("world/model[@name='follow_car']/link[@name='deck']")
            overlays = [v for v in deck.findall('visual') if v.get('name').startswith(VISUAL_PREFIX)]
            for visual in overlays:
                deck.remove(visual)
            self.assertEqual(ET.tostring(tree.getroot()), original)
            apply_world_damage(world, 'clean')
            self.assertEqual(ET.tostring(ET.parse(world).getroot()), original)

    def test_world_overlay_matches_print_geometry_and_layer_order(self):
        with tempfile.TemporaryDirectory() as directory:
            world = self.make_scene(directory)
            metadata = apply_world_damage(world, 'severe')
            deck = ET.parse(world).getroot().find("world/model[@name='follow_car']/link[@name='deck']")
            prior_top = 1.004
            for index, shape in enumerate(metadata['shapes']):
                visual = deck.find(f"visual[@name='{VISUAL_PREFIX}{index:02d}']")
                pose = [float(x) for x in visual.findtext('pose').split()]
                size = [float(x) for x in visual.findtext('geometry/box/size').split()]
                self.assertGreater(pose[2]-size[2]/2, prior_top)
                prior_top = pose[2]+size[2]/2
                self.assertLess(prior_top, 1.005)
                # Compare the local rectangle's two unit-axis endpoints after
                # inverting print x=-local_y, print y=local_x.
                for dx, dy in ((shape['width_m']/2, 0.), (0., shape['height_m']/2)):
                    local_x = pose[0]+math.cos(pose[5])*dx-math.sin(pose[5])*dy
                    local_y = pose[1]+math.sin(pose[5])*dx+math.cos(pose[5])*dy
                    print_x = shape['x_m']+math.cos(shape['yaw_rad'])*dx-math.sin(shape['yaw_rad'])*dy
                    print_y = shape['y_m']+math.sin(shape['yaw_rad'])*dx+math.cos(shape['yaw_rad'])*dy
                    np.testing.assert_allclose([-local_y, local_x], [print_x, print_y], atol=1e-11)
                np.testing.assert_allclose(size[:2], [shape['width_m'], shape['height_m']], atol=1e-11)
                self.assertIsNone(visual.find('collision'))
                self.assertEqual(visual.findtext('cast_shadows'), 'false')

    def test_invalid_input_does_not_create_marker_or_modify_world(self):
        for profile in ('unknown', '', None):
            with self.assertRaises(ValueError):
                damage_shapes(profile)
        for pixels in (0, 63, 8193, 700.5, True):
            with self.assertRaises(ValueError):
                render_board('clean', pixels=pixels)
        with self.assertRaises(ValueError):
            damage_shapes('worn', seed=True)
        with tempfile.TemporaryDirectory() as directory:
            world = self.make_scene(directory, visible=False)
            original = world.read_bytes()
            with self.assertRaises(ValueError):
                apply_world_damage(world, 'worn')
            self.assertEqual(world.read_bytes(), original)


if __name__ == '__main__':
    unittest.main()
