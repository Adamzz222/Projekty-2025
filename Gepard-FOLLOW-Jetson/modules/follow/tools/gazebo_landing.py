"""Simulation-only collision platform and measured touchdown transport.

The platform is driven by Gazebo VelocityControl, not teleported. Its poses
and contacts are evaluation data, never observations for the vision process.
"""
from collections import deque
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gepard_vision.detection import marker_image

DECK_HEIGHT = 1.0
BOARD_HEIGHT = 1.004
MARKERS = ((0, .64, 0., 0.),)


def make_world(source, destination, *, board_visible=True):
    """Create the physical platform; optionally omit all printed-board visuals."""
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    for model in list(world.findall('model')):
        if model.get('name') != 'ground':
            world.remove(model)
    for include in world.findall('include'):
        if include.findtext('name') == 'follow_car':
            world.remove(include)
    ET.SubElement(world, 'plugin', filename='gz-sim-contact-system',
                  name='gz::sim::systems::Contact')
    model = ET.SubElement(world, 'model', name='follow_car')
    ET.SubElement(model, 'pose').text = '0 7 0 0 0 1.5707963267948966'
    ET.SubElement(model, 'static').text = 'false'
    link = ET.SubElement(model, 'link', name='deck')
    ET.SubElement(link, 'gravity').text = 'false'
    inertia = ET.SubElement(link, 'inertial')
    ET.SubElement(inertia, 'mass').text = '1000'
    tensor = ET.SubElement(inertia, 'inertia')
    for key, value in [('ixx', 755), ('iyy', 755), ('izz', 1500)]:
        ET.SubElement(tensor, key).text = str(value)
    collision = ET.SubElement(link, 'collision', name='landing_deck')
    ET.SubElement(collision, 'pose').text = '0 0 .9 0 0 0'
    ET.SubElement(ET.SubElement(ET.SubElement(collision, 'geometry'), 'box'), 'size').text = '3 3 .2'
    ode = ET.SubElement(ET.SubElement(ET.SubElement(collision, 'surface'), 'friction'), 'ode')
    ET.SubElement(ode, 'mu').text = '.8'
    ET.SubElement(ode, 'mu2').text = '.8'
    sensor = ET.SubElement(link, 'sensor', name='landing_contact', type='contact')
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '100'
    contact = ET.SubElement(sensor, 'contact')
    ET.SubElement(contact, 'collision').text = 'landing_deck'
    ET.SubElement(contact, 'topic').text = '/gepard/landing/contact'

    def tile(name, x, y, sx, sy, top, thick, color):
        visual = ET.SubElement(link, 'visual', name=name)
        ET.SubElement(visual, 'pose').text = f'{x} {y} {top-thick/2} 0 0 0'
        ET.SubElement(visual, 'cast_shadows').text = 'false'
        ET.SubElement(ET.SubElement(ET.SubElement(visual, 'geometry'), 'box'), 'size').text = f'{sx} {sy} {thick}'
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'lighting').text = 'false'
        for tag in ('ambient', 'diffuse', 'emissive'):
            ET.SubElement(material, tag).text = color

    tile('deck_visual', 0, 0, 3, 3, DECK_HEIGHT, .2, '.12 .22 .27 1')
    for x, y, sx, sy in ((1.44, 0, .08, 2.9), (-1.44, 0, .08, 2.9),
                          (0, 1.44, 2.9, .08), (0, -1.44, 2.9, .08)):
        tile(f'edge_{x}_{y}', x, y, sx, sy, DECK_HEIGHT+.001, .002, '1 .7 .06 1')
    if board_visible:
        tile('board', 0, 0, .8, .8, BOARD_HEIGHT-.002, .002, '1 1 1 1')
        for marker_id, size, bx, by in MARKERS:
            pattern = marker_image(marker_id, 7)
            cell = size/7
            for row in range(7):
                for col in range(7):
                    color = '1 1 1 1' if pattern[row, col] else '0 0 0 1'
                    tile(f'aruco_{marker_id}_{row}_{col}', by+(3-row)*cell,
                         -bx+(3-col)*cell, cell, cell, BOARD_HEIGHT, .002, color)
    velocity = ET.SubElement(model, 'plugin', filename='gz-sim-velocity-control-system',
                             name='gz::sim::systems::VelocityControl')
    ET.SubElement(velocity, 'topic').text = '/gepard/landing/velocity'
    publisher = ET.SubElement(model, 'plugin', filename='gz-sim-pose-publisher-system',
                              name='gz::sim::systems::PosePublisher')
    for key, value in {'publish_model_pose':'true', 'publish_link_pose':'false',
                       'use_pose_vector_msg':'true', 'update_frequency':'50'}.items():
        ET.SubElement(publisher, key).text = value
    # A quiet grid gives useful visual scale during the final approach.
    ground = world.find("model[@name='ground']/link")
    if ground is None or ground.find("collision[@name='ground']") is None:
        raise ValueError('Landing world requires ground::ground::ground collision')
    ground_sensor = ET.SubElement(ground, 'sensor', name='landing_ground_contact', type='contact')
    ET.SubElement(ground_sensor, 'always_on').text = 'true'
    ET.SubElement(ground_sensor, 'update_rate').text = '100'
    ground_contact = ET.SubElement(ground_sensor, 'contact')
    ET.SubElement(ground_contact, 'collision').text = 'ground'
    ET.SubElement(ground_contact, 'topic').text = '/gepard/landing/ground-contact'
    for i in range(-10, 101, 5):
        v = ET.SubElement(ground, 'visual', name=f'grid_{i}')
        ET.SubElement(v, 'pose').text = f'{i} 7 .003 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(v, 'geometry'), 'box'), 'size').text = '.04 30 .004'
        mat = ET.SubElement(v, 'material')
        ET.SubElement(mat, 'ambient').text = '.65 .7 .6 1'
        ET.SubElement(mat, 'diffuse').text = '.65 .7 .6 1'
    tree.write(destination, encoding='utf-8', xml_declaration=True)
    return destination


def write_board(destination):
    svg = ET.Element('svg', xmlns='http://www.w3.org/2000/svg', width='800mm', height='800mm', viewBox='0 0 800 800')
    ET.SubElement(svg, 'rect', width='800', height='800', fill='white')
    for marker_id, size, bx, by in MARKERS:
        pattern = marker_image(marker_id, 7)
        size, bx, by = size*1000, bx*1000, by*1000
        for r in range(7):
            for c in range(7):
                if not pattern[r, c]:
                    ET.SubElement(svg, 'rect', x=str(400+bx-size/2+c*size/7),
                                  y=str(400-by-size/2+r*size/7), width=str(size/7), height=str(size/7), fill='black')
    ET.ElementTree(svg).write(destination, encoding='utf-8', xml_declaration=True)


def platform_speed(elapsed, speed):
    """Five-second smooth acceleration, then constant 0 or 1 m/s east."""
    if elapsed <= 0:
        return 0.
    return speed*(.5-.5*math.cos(math.pi*min(elapsed/5, 1)))


def create_scene():
    from gazebo_transport import Scene
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.twist_pb2 import Twist

    class LandingScene(Scene):
        def __init__(self):
            self.pad = None
            self.first_contact = None
            self.last_contact = None
            self.contact_times = deque(maxlen=2000)
            self.contact_count = 0
            self.raw_contact_sample = None
            self.first_ground_contact = None
            self.last_ground_contact = None
            self.ground_contact_count = 0
            self._contact_reset_time = -1.
            super().__init__()
            self.velocity = self.node.advertise('/gepard/landing/velocity', Twist)
            if not self.node.subscribe(Contacts, '/gepard/landing/contact', self._contacts):
                raise RuntimeError('Cannot subscribe to physical deck contacts')
            if not self.node.subscribe(Contacts, '/gepard/landing/ground-contact', self._ground_contacts):
                raise RuntimeError('Cannot subscribe to physical ground contacts')

        def _car_pose(self, msg):
            for p in msg.pose:
                if p.name == 'follow_car':
                    with self.lock:
                        if self._new_pose(p):
                            self.pad = (time.monotonic(), p.position.y, p.position.x, p.position.z)
                            self.pose_count += 1

        def _contacts(self, msg):
            if msg.contact and self.raw_contact_sample is None:
                self.raw_contact_sample = str(msg)[:6000]
            # Only an actual Iris/deck collision counts, never a height threshold.
            def is_pair(c):
                names = (c.collision1.name, c.collision2.name)
                return (any('iris' in n.split('::') for n in names)
                        and any(n.endswith('follow_car::deck::landing_deck') for n in names))
            collisions = [c for c in msg.contact if is_pair(c)]
            if not collisions:
                return
            stamp = msg.header.stamp.sec+msg.header.stamp.nsec/1e9
            with self.lock:
                now = time.monotonic()
                if (not math.isfinite(stamp) or stamp < 0
                        or stamp <= self._contact_reset_time
                        or self.last_contact is not None and stamp <= self.last_contact
                        or self.drone is None or self.pad is None
                        or not 0 <= now-self.drone[0] <= .2 or not 0 <= now-self.pad[0] <= .2):
                    return
                if self.first_contact is None:
                    self.first_contact = {'sim_time_s':stamp, 'drone':self.drone, 'pad':self.pad,
                        'collision_pairs':[[c.collision1.name,c.collision2.name] for c in collisions]}
                self.last_contact = stamp
                self.contact_times.append(stamp)
                self.contact_count += 1

        def _ground_contacts(self, msg):
            # A vehicle resting on its feet is different from a body/rotor
            # crash or a platform-ground collision. Neither certifies landing.
            leg_names = {'front_left_leg_collision', 'front_right_leg_collision',
                         'rear_left_leg_collision', 'rear_right_leg_collision'}

            def is_pair(c):
                first, second = c.collision1.name.split('::'), c.collision2.name.split('::')
                def is_leg(parts):
                    return ('iris' in parts and len(parts) >= 4
                            and parts[-3:-1] == ['iris_with_standoffs', 'base_link']
                            and parts[-1] in leg_names)
                def is_ground(parts):
                    return parts[-3:] == ['ground', 'ground', 'ground']
                return is_leg(first) and is_ground(second) or is_ground(first) and is_leg(second)

            collisions = [c for c in msg.contact if is_pair(c)]
            if not collisions:
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec / 1e9
            with self.lock:
                now = time.monotonic()
                if (not math.isfinite(stamp) or stamp < 0
                        or stamp <= self._contact_reset_time
                        or self.last_ground_contact is not None and stamp <= self.last_ground_contact
                        or self.drone is None or not 0 <= now-self.drone[0] <= .2):
                    return
                if self.first_ground_contact is None:
                    self.first_ground_contact = {'sim_time_s':stamp, 'drone':self.drone,
                        'collision_pairs':[[c.collision1.name,c.collision2.name] for c in collisions]}
                self.last_ground_contact = stamp
                self.ground_contact_count += 1

        def reset_contacts(self):
            """Start flight evaluation after takeoff, excluding initial rest.

            The physics watermark also rejects queued pre-reset sensor events;
            clearing counters alone could count a delayed takeoff-ground event.
            """
            with self.lock:
                stamps = [stamp / 1e9 for stamp in self._pose_stamps.values()]
                self._contact_reset_time = max([getattr(self, 'sim_time', None) or 0., *stamps])
                self.first_contact = self.last_contact = self.raw_contact_sample = None
                self.contact_times.clear()
                self.contact_count = 0
                self.first_ground_contact = self.last_ground_contact = None
                self.ground_contact_count = 0

        def ground_snapshot(self):
            with self.lock:
                return self.first_ground_contact, self.ground_contact_count

        def drive(self, east_mps):
            msg = Twist()
            # Model +X points north, local -Y points east.
            msg.linear.y = -east_mps
            self.velocity.publish(msg)

        def landing_snapshot(self):
            with self.lock:
                return self.pad, self.first_contact, self.last_contact, self.contact_count

        def last_contact_before(self, sim_time_s):
            """Match contact evidence to the recorded trajectory's end time."""
            with self.lock:
                return next((t for t in reversed(self.contact_times) if t <= sim_time_s), None)

        def physical_snapshot(self):
            """Positions and their own physics stamps, captured atomically.

            The world clock can be newer than either independently delivered
            pose. Evaluation must interpolate each body on its own timestamps,
            especially when a moving platform covers 20 cm in 0.2 seconds.
            """
            with self.lock:
                drone_ns = self._pose_stamps.get('iris')
                pad_ns = self._pose_stamps.get('follow_car')
                return (self.drone, self.pad,
                        None if drone_ns is None else drone_ns / 1e9,
                        None if pad_ns is None else pad_ns / 1e9)

    return LandingScene()
