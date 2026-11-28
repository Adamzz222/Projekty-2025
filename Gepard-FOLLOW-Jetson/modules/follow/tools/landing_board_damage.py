"""Repeatable physical wear on the single 80 cm landing board.

Rectangles are expressed in print coordinates: x right, y up, yaw CCW.
The same geometry drives the BGR preview and thin Gazebo visuals. There are
no new collisions, target coordinates, or changes to the ArUco detector.
"""
import hashlib
import json
import math
from pathlib import Path
import random
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gepard_vision.detection import marker_image

PROFILES = ('clean', 'worn', 'cut', 'severe')
BOARD_SIZE_M = .8
MARKER_SIZE_M = .64
BOARD_TOP_M = 1.004
VISUAL_PREFIX = 'board_damage_'


def damage_shapes(profile, seed=17):
    """Return JSON-compatible rectangles; seed changes only the small stains."""
    if profile not in PROFILES:
        raise ValueError(f'Unknown board damage profile: {profile}')
    if type(seed) is not int:
        raise ValueError('seed must be an integer')
    if profile == 'clean':
        return []
    rng = random.Random(seed)
    shapes = []

    def add(x, y, width, height, yaw, color):
        shapes.append(dict(x_m=x, y_m=y, width_m=width, height_m=height,
                           yaw_rad=yaw, color_rgb=list(color)))

    # Specks are substantially smaller than a 91 mm code cell. Brown pigment
    # lies on both the white and black portions, with no detector-aware mask.
    for _ in range(20):
        shade = rng.uniform(.75, 1.15)
        add(rng.uniform(-.29, .29), rng.uniform(-.29, .29),
            rng.uniform(.004, .018), rng.uniform(.004, .014),
            rng.uniform(-math.pi, math.pi),
            (.34*shade, .25*shade, .14*shade))
    # Two marks on the paper margin and narrow scrapes across the printed bits.
    add(-.365, -.10, .035, .073, .13, (.43, .32, .19))
    add(.355, .19, .046, .039, -.22, (.39, .29, .17))
    add(-.015, .10, .46, .004, -.23, (.94, .93, .88))
    add(.02, -.11, .43, .006, .29, (.91, .90, .85))
    if profile in ('cut', 'severe'):
        # Cuts pass through the outer black border, including both ends.
        add(0., .035, .73, .012, .09, (.96, .95, .91))
        add(-.22, -.24, .23, .018, -.58, (.94, .92, .85))
    if profile == 'severe':
        add(-.265, .265, .19, .19, 0., (.92, .90, .82))
        add(.015, -.055, .75, .070, -.10, (.91, .88, .79))
    return shapes


def _corners(shape):
    half = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])
    half *= [shape['width_m']/2, shape['height_m']/2]
    yaw = shape['yaw_rad']
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)],
                         [math.sin(yaw), math.cos(yaw)]])
    return half @ rotation.T + [shape['x_m'], shape['y_m']]


def render_board(profile, seed=17, pixels=1000):
    """Rasterize the physical 80 cm board, including its 8 cm white margin."""
    shapes = damage_shapes(profile, seed)
    if type(pixels) is not int or not 64 <= pixels <= 8192:
        raise ValueError('pixels must be an integer between 64 and 8192')
    coordinates = (np.arange(pixels)+.5)/pixels*BOARD_SIZE_M - BOARD_SIZE_M/2
    inside = np.flatnonzero(np.abs(coordinates) < MARKER_SIZE_M/2)
    cells = np.floor((coordinates[inside]+MARKER_SIZE_M/2)/MARKER_SIZE_M*7).astype(int)
    pattern = marker_image(0, 7)
    board = np.full((pixels, pixels, 3), 255, np.uint8)
    board[inside[:, None], inside[None, :]] = pattern[cells[:, None], cells[None, :], None]
    scale = pixels/BOARD_SIZE_M
    for shape in shapes:
        corners = _corners(shape)
        corners[:, 1] *= -1
        raster = (corners+BOARD_SIZE_M/2)*scale-.5
        color_bgr = tuple(round(255*c) for c in reversed(shape['color_rgb']))
        cv2.fillConvexPoly(board, np.rint(raster*256).astype(np.int32),
                           color_bgr, lineType=cv2.LINE_8, shift=8)
    return board


def apply_world_damage(world_path, profile, seed=17):
    """Replace this helper's overlays on follow_car/deck, leaving physics intact.

    A board-less world is rejected: damage must not create a visible target in
    the intentionally absent-marker scenario. Reapplying a profile is idempotent.
    """
    shapes = damage_shapes(profile, seed)
    tree = ET.parse(world_path)
    link = tree.getroot().find("world/model[@name='follow_car']/link[@name='deck']")
    if link is None or link.find("visual[@name='board']") is None:
        raise ValueError('Expected the printed board in follow_car/deck')
    if link.find("visual[@name='aruco_0_0_0']") is None:
        raise ValueError('Expected the single ArUco ID 0 print')
    for visual in list(link.findall('visual')):
        if (visual.get('name') or '').startswith(VISUAL_PREFIX):
            link.remove(visual)
    for index, shape in enumerate(shapes):
        visual = ET.SubElement(link, 'visual', name=f'{VISUAL_PREFIX}{index:02d}')
        # Print x points along -local y, print y along local x. Layer spacing
        # prevents z fighting, including overlaps between dirt and scratches.
        z = BOARD_TOP_M+.00002*(index+1)
        ET.SubElement(visual, 'pose').text = (
            f"{shape['y_m']:.12g} {-shape['x_m']:.12g} {z:.12g} 0 0 "
            f"{shape['yaw_rad']-math.pi/2:.12g}")
        ET.SubElement(visual, 'cast_shadows').text = 'false'
        box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = f"{shape['width_m']:.12g} {shape['height_m']:.12g} .00001"
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'lighting').text = 'false'
        rgba = ' '.join(f'{c:.12g}' for c in shape['color_rgb'])+' 1'
        for key in ('ambient', 'diffuse', 'emissive'):
            ET.SubElement(material, key).text = rgba
    tree.write(world_path, encoding='utf-8', xml_declaration=True)
    digest = hashlib.sha256(json.dumps(shapes, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    return dict(profile=profile, seed=seed, board_size_m=BOARD_SIZE_M,
                marker_size_m=MARKER_SIZE_M, marker_id=0,
                dictionary='DICT_5X5_1000', shape_count=len(shapes),
                shapes_sha256=digest, shapes=shapes,
                physics_modified=False)
