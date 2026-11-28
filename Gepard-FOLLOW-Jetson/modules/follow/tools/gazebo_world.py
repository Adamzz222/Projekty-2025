"""Make the slalom road from the same analytic curve used by the car."""
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from gazebo_path import slalom_geometry


def prepare_slalom_world(source: Path, destination: Path, north_offset: float = 0):
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    old_track = world.find("model[@name='test_track']")
    takeoff_marks = [copy.deepcopy(v) for v in old_track.findall('./link/visual')
                     if v.attrib['name'].startswith('takeoff_')]
    world.remove(old_track)
    model = ET.SubElement(world, 'model', name='slalom_track')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='road')

    def visual(name, east, north, z, yaw, color):
        item = ET.SubElement(link, 'visual', name=name)
        ET.SubElement(item, 'pose').text = f'{east:.6f} {north:.6f} {z:.4f} 0 0 {yaw:.8f}'
        mat = ET.SubElement(item, 'material')
        ET.SubElement(mat, 'ambient').text = color
        ET.SubElement(mat, 'diffuse').text = color
        return ET.SubElement(item, 'geometry')

    count = 240
    for i in range(count):
        a = slalom_geometry(2 * math.pi * i / count)
        b = slalom_geometry(2 * math.pi * (i+1) / count)
        n, e = (a[0]+b[0])/2 + north_offset, (a[1]+b[1])/2
        dn, de = b[0]-a[0], b[1]-a[1]
        length, yaw = math.hypot(dn, de), math.atan2(dn, de)
        for label, width, z, color in (
            ('edge', 6.5, .006, '.85 .86 .78 1'),
            ('asphalt', 6.0, .016, '.12 .15 .17 1'),
        ):
            geom = visual(f'{label}_{i}', e, n, z, yaw, color)
            box = ET.SubElement(geom, 'box')
            ET.SubElement(box, 'size').text = f'{length+.12:.6f} {width} .008'
        if i % 3 == 0:
            geom = visual(f'dash_{i}', e, n, .027, yaw, '.9 .9 .8 1')
            box = ET.SubElement(geom, 'box')
            ET.SubElement(box, 'size').text = f'{length*.65:.6f} .13 .008'
        if i % 12 == 6:
            for side in (-1, 1):
                pe, pn = e + side*3.8*dn/length, n - side*3.8*de/length
                # Leave the crossing unobstructed: these are visual course
                # markers, not an obstacle-avoidance test.
                if math.hypot(pn-2-north_offset, pe) < 7:
                    continue
                geom = visual(f'pylon_{i}_{side}', pe, pn, .4, 0, '1 .43 .06 1')
                cylinder = ET.SubElement(geom, 'cylinder')
                ET.SubElement(cylinder, 'radius').text = '.16'
                ET.SubElement(cylinder, 'length').text = '.8'
    for mark in takeoff_marks:
        link.append(mark)
    shift_car_spawn(world, north_offset)
    tree.write(destination, encoding='utf-8', xml_declaration=True)
    return destination


def shift_car_spawn(world, north_offset):
    for include in world.findall('include'):
        if include.findtext('name') == 'follow_car':
            pose = include.find('pose')
            values = [float(v) for v in pose.text.split()]
            values[1] += north_offset
            pose.text = ' '.join(str(v) for v in values)


def prepare_random_world(source: Path, destination: Path, north_offset: float = 0):
    """Open driving pad: no fixed road forces the procedural target's path."""
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    old_track = world.find("model[@name='test_track']")
    marks = [copy.deepcopy(v) for v in old_track.findall('./link/visual')
             if v.attrib['name'].startswith('takeoff_')]
    world.remove(old_track)
    model = ET.SubElement(world, 'model', name='driving_pad')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='surface')

    def box(name, east, north, z, size, color):
        visual = ET.SubElement(link, 'visual', name=name)
        ET.SubElement(visual, 'pose').text = f'{east} {north} {z} 0 0 0'
        geometry = ET.SubElement(visual, 'geometry')
        ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = size
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'ambient').text = color
        ET.SubElement(material, 'diffuse').text = color

    center_east = 52
    box('asphalt', center_east, north_offset, .016, '260 240 .008', '.14 .17 .19 1')
    # Sparse painted grid makes speed and lateral motion readable in FPV.
    for i in range(-110, 111, 10):
        box(f'grid_n_{i}', center_east, i+north_offset, .027, '250 .06 .008', '.32 .35 .35 1')
        box(f'grid_e_{i}', i+center_east, north_offset, .027, '.06 230 .008', '.32 .35 .35 1')
    for i in range(-110, 111, 10):
        for side in (-1, 1):
            box(f'marker_n_{i}_{side}', i+center_east, side*116+north_offset, .4,
                '.35 .35 .8', '1 .43 .06 1')
            box(f'marker_e_{i}_{side}', side*126+center_east, i+north_offset, .4,
                '.35 .35 .8', '1 .43 .06 1')
    for mark in marks:
        link.append(mark)
    shift_car_spawn(world, north_offset)
    tree.write(destination, encoding='utf-8', xml_declaration=True)
    return destination


def prepare_work_area_world(source: Path, destination: Path, area: dict) -> Path:
    """Paint geofence coordinates on the ground, without physical barriers.

    The flight area's local north/east coordinates share the takeoff origin.
    They are deliberately independent of any car route's north_offset.
    """
    north_min = float(area.get('north_min_m', -60))
    north_max = float(area.get('north_max_m', 70))
    east_min = float(area.get('east_min_m', -18))
    east_max = float(area.get('east_max_m', 118))
    margin = float(area.get('margin_m', 5))
    if not all(math.isfinite(value) for value in
               (north_min, north_max, east_min, east_max, margin)):
        raise ValueError('Work area coordinates and margin must be finite')
    if margin <= 0 or north_max - north_min <= 2 * margin or east_max - east_min <= 2 * margin:
        raise ValueError('Work area must contain a positive inner margin')

    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None:
        raise ValueError('Source SDF must contain a world')
    previous = world.find("model[@name='follow_work_area']")
    if previous is not None:
        world.remove(previous)
    model = ET.SubElement(world, 'model', name='follow_work_area')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='paint')

    def line(name, east, north, length, along_east, width, color):
        visual = ET.SubElement(link, 'visual', name=name)
        # Thin paint sits above both asphalt and the pre-existing grid.
        ET.SubElement(visual, 'pose').text = f'{east:.6f} {north:.6f} .04 0 0 0'
        ET.SubElement(visual, 'cast_shadows').text = 'false'
        box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
        dimensions = (length, width) if along_east else (width, length)
        ET.SubElement(box, 'size').text = f'{dimensions[0]:.6f} {dimensions[1]:.6f} .008'
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'ambient').text = color
        ET.SubElement(material, 'diffuse').text = color

    center_north = (north_min + north_max) / 2
    center_east = (east_min + east_max) / 2
    for name, north in (('south', north_min), ('north', north_max)):
        line(f'outer_{name}', center_east, north, east_max - east_min,
             True, .45, '.95 .08 .04 1')
    for name, east in (('west', east_min), ('east', east_max)):
        line(f'outer_{name}', east, center_north, north_max - north_min,
             False, .45, '.95 .08 .04 1')

    def dashed(name, start, end, fixed, along_east):
        # Equal spacing, symmetric ends, with no segment extending beyond
        # the inset rectangle even when its length is not a multiple of 5 m.
        count = max(1, math.ceil((end - start) / 5))
        pitch = (end - start) / count
        for index in range(count):
            center = start + (index + .5) * pitch
            east, north = (center, fixed) if along_east else (fixed, center)
            line(f'inner_{name}_{index}', east, north, pitch * .55,
                 along_east, .25, '1 .82 .04 1')

    for name, north in (('south', north_min + margin), ('north', north_max - margin)):
        dashed(name, east_min + margin, east_max - margin, north, True)
    for name, east in (('west', east_min + margin), ('east', east_max - margin)):
        dashed(name, north_min + margin, north_max - margin, east, False)

    tree.write(destination, encoding='utf-8', xml_declaration=True)
    return destination
