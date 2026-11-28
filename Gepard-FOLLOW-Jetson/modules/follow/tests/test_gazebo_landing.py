"""Cross-check printed/rendered geometry and physical touchdown evidence."""
import ast
import math
from pathlib import Path
import sys
import tempfile
import threading
import tomllib
import types
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import gazebo_landing
from gepard_landing.vision import DEFAULT_MARKERS


def fill_box(image, x_mm, y_mm, width_mm, height_mm, color):
    """Rasterize rectangles using pixel centres, preserving physical dimensions."""
    scale = image.shape[0] / 800
    x0, y0 = math.ceil(x_mm*scale-.5), math.ceil(y_mm*scale-.5)
    x1, y1 = math.ceil((x_mm+width_mm)*scale-.5), math.ceil((y_mm+height_mm)*scale-.5)
    image[max(0,y0):min(image.shape[0],y1), max(0,x0):min(image.shape[1],x1)] = color


class LandingGeometryTests(unittest.TestCase):
    def test_landing_profile_uses_nadir_without_changing_follow_profile(self):
        landing = tomllib.loads((ROOT/'config/landing-vision.toml').read_text(encoding='utf-8'))
        follow = tomllib.loads((ROOT/'config/vision-sim.toml').read_text(encoding='utf-8'))
        self.assertAlmostEqual(landing['camera']['pitch_down_rad'], math.pi/2)
        self.assertAlmostEqual(follow['camera']['pitch_down_rad'], math.radians(75))
        for key in ('width', 'height', 'model', 'update_rate_hz', 'horizontal_fov_rad', 'offset_frd_m'):
            self.assertEqual(landing['camera'][key], follow['camera'][key])
        self.assertEqual(landing['image_effects'], follow['image_effects'])
        self.assertEqual(landing['marker']['id'], 0)
        self.assertAlmostEqual(landing['marker']['surface_height_m'], gazebo_landing.BOARD_HEIGHT)

    def test_print_and_gazebo_tiles_decode_same_ids_without_mirroring(self):
        """A transposed board could decode while giving the wrong landing offset."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            world = gazebo_landing.make_world(ROOT / 'simulation/gazebo/gepard_follow.sdf', path/'world.sdf')
            gazebo_landing.write_board(path/'board.svg')
            source = ET.parse(world)
            svg = ET.parse(path/'board.svg')
            visual_names = [v.get('name', '') for v in source.findall("world/model[@name='follow_car']/link/visual")]
            self.assertEqual({m.marker_id for m in DEFAULT_MARKERS}, {0})
            self.assertFalse(any(n.startswith('aruco_1_') for n in visual_names))
            self.assertEqual(sum(n.startswith('aruco_0_') for n in visual_names), 49)
            printed = np.full((1600, 1600), 255, np.uint8)
            rendered = printed.copy()
            for rect in svg.getroot():
                if rect.get('fill') == 'black':
                    fill_box(printed, *(float(rect.get(k)) for k in ('x','y','width','height')), 0)
            for tile in source.findall("world/model[@name='follow_car']/link/visual"):
                if not tile.get('name', '').startswith('aruco_'):
                    continue
                x, y, *_ = map(float, tile.findtext('pose').split())
                sx, sy, _ = map(float, tile.findtext('geometry/box/size').split())
                color = 255 if tile.findtext('material/diffuse').startswith('1 ') else 0
                # Model +X is board top, +Y is board left; camera sees front face.
                fill_box(rendered, 400-(y+sy/2)*1000, 400-(x+sx/2)*1000, sy*1000, sx*1000, color)
            self.assertTrue(np.array_equal(printed, rendered), 'Printed and simulated boards differ')
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
            detector = cv2.aruco.ArucoDetector(dictionary)
            for image in (printed, rendered):
                corners, ids, _ = detector.detectMarkers(image)
                self.assertIsNotNone(ids)
                decoded = {int(i): c.reshape(4,2) for i,c in zip(ids.flatten(),corners)}
                self.assertEqual(set(decoded), {m.marker_id for m in DEFAULT_MARKERS})
                for marker in DEFAULT_MARKERS:
                    x, y = marker.center_xy_m
                    wanted = np.array([800+x*2000, 800-y*2000])
                    self.assertLess(np.linalg.norm(decoded[marker.marker_id].mean(axis=0)-wanted), 2)
                    expected_edge = marker.code_size_m*2000
                    self.assertLess(abs(np.linalg.norm(decoded[marker.marker_id][1]-decoded[marker.marker_id][0])-expected_edge), 2)

    def test_absent_board_keeps_the_same_physical_landing_platform(self):
        source = ROOT/'simulation/gazebo/gepard_follow.sdf'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            visible = ET.parse(gazebo_landing.make_world(source, root/'visible.sdf'))
            absent = ET.parse(gazebo_landing.make_world(source, root/'absent.sdf', board_visible=False))
        path = "world/model[@name='follow_car']"
        for suffix in ('pose', 'link/collision', 'link/sensor', "plugin[@name='gz::sim::systems::VelocityControl']"):
            self.assertEqual(ET.tostring(visible.find(path+'/'+suffix)), ET.tostring(absent.find(path+'/'+suffix)))
        names = [v.get('name', '') for v in absent.findall(path+'/link/visual')]
        self.assertIn('deck_visual', names)
        self.assertNotIn('board', names)
        self.assertFalse(any(name.startswith('aruco_') for name in names))

    def test_platform_is_physical_and_original_world_and_drone_are_preserved(self):
        source = ROOT / 'simulation/gazebo/gepard_follow.sdf'
        original = source.read_bytes()
        with tempfile.TemporaryDirectory() as directory:
            world = ET.parse(gazebo_landing.make_world(source, Path(directory)/'world.sdf')).getroot().find('world')
        self.assertEqual(source.read_bytes(), original)
        before = ET.fromstring(original).find('world')
        drone_before = before.find("include[name='iris']")
        drone_after = world.find("include[name='iris']")
        self.assertIsNotNone(drone_before)
        self.assertEqual(ET.tostring(drone_before), ET.tostring(drone_after))
        pad = world.find("model[@name='follow_car']")
        self.assertEqual(pad.findtext('static'), 'false')
        collision = pad.find("link/collision[@name='landing_deck']")
        self.assertIsNotNone(collision, 'Touchdown needs physical deck collision')
        top = float(collision.findtext('pose').split()[2]) + float(collision.findtext('geometry/box/size').split()[2])/2
        self.assertAlmostEqual(top, gazebo_landing.DECK_HEIGHT)
        self.assertGreater(gazebo_landing.BOARD_HEIGHT, top)
        self.assertLess(gazebo_landing.BOARD_HEIGHT-top, .01)
        self.assertIsNotNone(pad.find("plugin[@name='gz::sim::systems::VelocityControl']"))
        self.assertIsNotNone(world.find("plugin[@name='gz::sim::systems::Contact']"))
        self.assertEqual(pad.findtext("link/sensor[@type='contact']/contact/collision"), 'landing_deck')
        self.assertEqual(pad.findtext("link/sensor[@type='contact']/contact/topic"), '/gepard/landing/contact')
        ground = world.find("model[@name='ground']/link[@name='ground']")
        self.assertIsNotNone(ground.find("collision[@name='ground']"))
        self.assertEqual(ground.findtext("sensor[@name='landing_ground_contact']/contact/collision"), 'ground')
        self.assertEqual(ground.findtext("sensor[@name='landing_ground_contact']/contact/topic"), '/gepard/landing/ground-contact')

    def test_platform_acceleration_has_no_step_at_motion_start_or_cruise(self):
        dt = .001
        speed = gazebo_landing.platform_speed
        for t in (-1, 0, 5, 10):
            self.assertEqual(speed(t, 0), 0)
        for boundary in (0,5):
            left = (speed(boundary,1)-speed(boundary-dt,1))/dt
            right = (speed(boundary+dt,1)-speed(boundary,1))/dt
            self.assertLess(abs(left-right), .001)
        samples = [speed(t/100,1) for t in range(1001)]
        self.assertTrue(all(a <= b for a,b in zip(samples,samples[1:])))
        self.assertAlmostEqual(samples[-1],1)
        self.assertLess(max((b-a)/.01 for a,b in zip(samples,samples[1:])), .32)

    def test_relative_vision_has_no_simulator_or_world_pose_import(self):
        # This architecture gate prevents evaluation truth leaking into the
        # independent camera estimator. Geometry tests above use only pixels.
        tree = ast.parse((ROOT/'gepard_landing/vision.py').read_text(encoding='utf-8'))
        modules = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                modules.extend(n.name for n in node.names)
            elif isinstance(node, ast.ImportFrom):
                modules.append(node.module or '')
        forbidden = ('gazebo_', 'gz.', 'run_gazebo', 'run_landing')
        self.assertFalse([m for m in modules if m.startswith(forbidden)])


class LandingContactTests(unittest.TestCase):
    def setUp(self):
        class Node:
            def __init__(self):
                self.sent = []
            def advertise(self, *args):
                return self
            def subscribe(self, *args):
                return True
            def publish(self, message):
                self.sent.append(message)

        class Scene:
            def __init__(self):
                self.lock = threading.Lock()
                self.node = Node()
                self.drone = (100., 7., 0., 1.195)
                self._pose_stamps = {'iris':10_000_000_000,'follow_car':10_030_000_000}

        class Twist:
            def __init__(self):
                self.linear = types.SimpleNamespace(x=0., y=0., z=0.)

        modules = {}
        for name, attributes in [('gazebo_transport', {'Scene':Scene}),
                                 ('gz.msgs10.contacts_pb2', {'Contacts':object}),
                                 ('gz.msgs10.twist_pb2', {'Twist':Twist})]:
            module = types.ModuleType(name)
            module.__dict__.update(attributes)
            modules[name] = module
        with patch.dict(sys.modules, modules):
            self.scene = gazebo_landing.create_scene()
        self.scene.pad = (100., 7., 0., 0.)

    @staticmethod
    def contacts(first, second, sec=10):
        contact = types.SimpleNamespace(collision1=types.SimpleNamespace(name=first), collision2=types.SimpleNamespace(name=second))
        return types.SimpleNamespace(contact=[contact], header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec,nsec=0)))

    def test_touchdown_requires_iris_deck_pair_and_fresh_physical_poses(self):
        iris = 'iris::iris_with_standoffs::base_link::front_left_leg_collision'
        deck = 'follow_car::deck::landing_deck'
        with patch.object(gazebo_landing.time, 'monotonic', return_value=100.):
            self.scene._contacts(self.contacts(iris, 'ground::ground::ground'))
            self.assertIsNone(self.scene.first_contact)
            self.scene.drone = (90.,7.,0.,1.195)
            self.scene._contacts(self.contacts(deck,iris))
            self.assertIsNone(self.scene.first_contact, 'Stale pose cannot certify touchdown error')
            self.scene.drone = (100.,7.,0.,1.195)
            self.scene._contacts(self.contacts(deck,iris))
        self.assertIsNotNone(self.scene.first_contact)
        self.assertEqual(self.scene.first_contact['collision_pairs'], [[deck,iris]])

    def test_twist_moves_east_in_actual_platform_heading(self):
        self.scene.drive(1.)
        msg = self.scene.node.sent[-1]
        with tempfile.TemporaryDirectory() as directory:
            world = ET.parse(gazebo_landing.make_world(ROOT/'simulation/gazebo/gepard_follow.sdf',Path(directory)/'world.sdf'))
        yaw = float(world.findtext("world/model[@name='follow_car']/pose").split()[5])
        east = math.cos(yaw)*msg.linear.x - math.sin(yaw)*msg.linear.y
        north = math.sin(yaw)*msg.linear.x + math.cos(yaw)*msg.linear.y
        self.assertAlmostEqual(east,1.)
        self.assertAlmostEqual(north,0.)
        self.assertEqual(msg.linear.z,0.)

    def test_ground_contact_requires_an_iris_leg_and_never_a_deck_or_body(self):
        iris = 'iris::iris_with_standoffs::base_link::front_left_leg_collision'
        ground = 'ground::ground::ground'
        deck = 'follow_car::deck::landing_deck'
        with patch.object(gazebo_landing.time, 'monotonic', return_value=100.):
            for first, second in ((iris, deck), (deck, ground),
                    (iris.replace('front_left_leg_collision', 'base_collision'), ground),
                    (iris.replace('iris::', 'other_drone::'), ground),
                    (iris, 'notground::ground::ground')):
                self.scene._ground_contacts(self.contacts(first, second))
            self.assertEqual(self.scene.ground_snapshot(), (None, 0))
            self.scene.pad = None  # Ordinary ground landing needs no platform pose.
            self.scene._ground_contacts(self.contacts(ground, iris))
            self.scene._ground_contacts(self.contacts(ground, iris))  # Duplicate.
            self.scene._ground_contacts(self.contacts(ground, iris, 9))  # Reordered.
        first, count = self.scene.ground_snapshot()
        self.assertEqual(count, 1)
        self.assertEqual(first['collision_pairs'], [[ground, iris]])
        self.assertEqual(first['sim_time_s'], 10)
        self.assertIsNone(self.scene.first_contact)

    def test_ground_contact_requires_fresh_drone_pose(self):
        iris = 'iris::iris_with_standoffs::base_link::rear_right_leg_collision'
        with patch.object(gazebo_landing.time, 'monotonic', return_value=100.):
            self.scene.drone = (90., 0., 0., .195)
            self.scene._ground_contacts(self.contacts(iris, 'ground::ground::ground'))
            self.assertEqual(self.scene.ground_snapshot(), (None, 0))
            self.scene.drone = (100., 0., 0., .195)
            self.scene._ground_contacts(self.contacts(iris, 'ground::ground::ground'))
        self.assertEqual(self.scene.ground_snapshot()[1], 1)

    def test_reset_contacts_excludes_initial_rest_and_queued_old_events(self):
        iris = 'iris::iris_with_standoffs::base_link::rear_right_leg_collision'
        ground, deck = 'ground::ground::ground', 'follow_car::deck::landing_deck'
        with patch.object(gazebo_landing.time, 'monotonic', return_value=100.):
            self.scene._ground_contacts(self.contacts(iris, ground))
            self.scene._contacts(self.contacts(iris, deck))
            self.scene.reset_contacts()
            self.assertEqual(self.scene.ground_snapshot(), (None, 0))
            self.assertEqual(self.scene.landing_snapshot(), (self.scene.pad, None, None, 0))
            self.assertIsNone(self.scene.last_contact_before(100))
            self.assertIsNone(self.scene.raw_contact_sample)
            self.scene._ground_contacts(self.contacts(iris, ground))
            self.scene._contacts(self.contacts(iris, deck))
            self.assertEqual(self.scene.ground_snapshot(), (None, 0))
            self.assertEqual(self.scene.contact_count, 0)
            self.scene._ground_contacts(self.contacts(iris, ground, 11))
            self.scene._contacts(self.contacts(iris, deck, 12))
        self.assertEqual(self.scene.ground_snapshot()[0]['sim_time_s'], 11)
        self.assertEqual(self.scene.ground_snapshot()[1], 1)
        self.assertEqual(self.scene.first_contact['sim_time_s'], 12)
        self.assertEqual(self.scene.contact_count, 1)

    def test_physical_snapshot_keeps_each_body_exposure_timestamp(self):
        drone,pad,drone_time,pad_time=self.scene.physical_snapshot()
        self.assertEqual(drone,self.scene.drone)
        self.assertEqual(pad,self.scene.pad)
        self.assertEqual(drone_time,10.)
        self.assertEqual(pad_time,10.03)
        del self.scene._pose_stamps['follow_car']
        self.assertIsNone(self.scene.physical_snapshot()[3])

    def test_contact_selection_does_not_compare_new_callback_to_old_csv_row(self):
        iris = 'iris::iris_with_standoffs::base_link::front_left_leg_collision'
        deck = 'follow_car::deck::landing_deck'
        with patch.object(gazebo_landing.time, 'monotonic', return_value=100.):
            for stamp in (10, 11, 12):
                self.scene._contacts(self.contacts(deck, iris, stamp))
        self.assertIsNone(self.scene.last_contact_before(9.9))
        self.assertEqual(self.scene.last_contact_before(11.94), 11)
        self.assertEqual(self.scene.last_contact_before(12), 12)
        self.assertEqual(self.scene.last_contact, 12)


if __name__ == '__main__':
    unittest.main()
