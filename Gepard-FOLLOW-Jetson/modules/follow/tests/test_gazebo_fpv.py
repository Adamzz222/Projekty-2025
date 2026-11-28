import math
from pathlib import Path
import struct
import sys
import tempfile
import tomllib
import unittest
import xml.etree.ElementTree as ET
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gazebo_fpv import add_camera, prepare_camera_model, rgb_png


class DroneCameraTests(unittest.TestCase):
    def test_nadir_camera_accepts_vertical_optical_axis_but_not_past_it(self):
        model = ET.fromstring('<model><link name="base_link"/></model>')
        sensor = add_camera(model, math.pi/2)
        pitch = float(sensor.findtext('pose').split()[4])
        self.assertAlmostEqual(math.cos(pitch), 0., places=10)
        self.assertAlmostEqual(math.sin(pitch), 1., places=10)
        for invalid in (-.001, math.pi/2 + 1e-9, math.nan, math.inf):
            with self.assertRaises(ValueError):
                add_camera(model, invalid)

    def test_b0429_sensor_and_projector_share_15_degree_camera_configuration(self):
        root = Path(__file__).resolve().parents[1]
        camera = tomllib.loads((root / 'config/vision-sim.toml').read_text())['camera']
        model = ET.fromstring('<model><link name="base_link"/></model>')
        sensor = add_camera(model, camera['pitch_down_rad'], width=camera['width'],
                            height=camera['height'], horizontal_fov_rad=camera['horizontal_fov_rad'],
                            update_rate_hz=camera['update_rate_hz'])
        self.assertEqual(sensor.findtext('camera/image/width'), '1920')
        self.assertEqual(sensor.findtext('camera/image/height'), '1200')
        self.assertEqual(float(sensor.findtext('update_rate')), 30)
        pitch = float(sensor.findtext('pose').split()[4])
        self.assertAlmostEqual(90-math.degrees(pitch), 15, places=8)
        self.assertAlmostEqual(float(sensor.findtext('camera/horizontal_fov')), math.pi/2)
        for rate in (0, math.inf, 121):
            with self.assertRaises(ValueError):
                add_camera(model, update_rate_hz=rate)

    def test_runtime_override_preserves_upstream_and_copies_mesh_resources(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            upstream, runtime = root / "upstream", root / "runtime"
            source = upstream / "models/iris_with_standoffs"
            (source / "meshes").mkdir(parents=True)
            body = b'<sdf version="1.9"><model name="iris_with_standoffs"><link name="base_link"><inertial><mass>1.5</mass></inertial></link></model></sdf>'
            (source / "model.sdf").write_bytes(body)
            (source / "model.config").write_text("<model/>", encoding="utf-8")
            (source / "meshes/body.dae").write_bytes(b"mesh-resource")
            output = prepare_camera_model(upstream, runtime, distance_m=10)
            self.assertEqual((source / "model.sdf").read_bytes(), body)
            self.assertEqual((output.parent / "meshes/body.dae").read_bytes(), b"mesh-resource")
            self.assertTrue((output.parent / "model.config").is_file())
            link = ET.parse(output).getroot().find("model/link")
            self.assertEqual(link.findtext("inertial/mass"), "1.5")
            self.assertIsNotNone(link.find("sensor[@type='camera']"))

    def test_camera_keeps_original_body_dynamics_and_points_down_forward(self):
        model = ET.fromstring("""<model name="iris"><link name="base_link">
          <inertial><mass>1.5</mass><inertia><ixx>.008</ixx><iyy>.015</iyy><izz>.017</izz></inertia></inertial>
          <collision name="body"><geometry><box><size>1 1 1</size></box></geometry></collision>
        </link></model>""")
        original_body = ET.tostring(model.find("link"))
        sensor = add_camera(model)
        xyz_rpy = [float(v) for v in sensor.findtext("pose").split()]
        pitch = xyz_rpy[4]
        # Camera +X optical axis rotated around +Y has a negative Z component.
        forward, down = math.cos(pitch), math.sin(pitch)
        self.assertGreater(forward, 0)
        self.assertGreater(down, 0)
        self.assertAlmostEqual(down / forward, 8 / 10, places=10)
        model.find("link").remove(sensor)
        self.assertEqual(ET.tostring(model.find("link")), original_body)

    def test_png_preserves_colors_and_excludes_transport_row_padding(self):
        # Two 2-pixel rows, padded to 8 bytes: red, green / blue, white.
        pixels = bytes([255, 0, 0, 0, 255, 0, 9, 9,
                        0, 0, 255, 255, 255, 255, 7, 7])
        png = rgb_png(2, 2, 8, pixels)
        self.assertEqual(png[:8], b"\x89PNG\r\n\x1a\n")
        chunks, offset = {}, 8
        while offset < len(png):
            size = struct.unpack(">I", png[offset:offset + 4])[0]
            kind = png[offset + 4:offset + 8]
            payload = png[offset + 8:offset + 8 + size]
            crc = struct.unpack(">I", png[offset + 8 + size:offset + 12 + size])[0]
            self.assertEqual(crc, zlib.crc32(kind + payload) & 0xffffffff)
            chunks[kind] = payload
            offset += 12 + size
        self.assertEqual(struct.unpack(">IIBBBBB", chunks[b"IHDR"]), (2, 2, 8, 2, 0, 0, 0))
        self.assertEqual(zlib.decompress(chunks[b"IDAT"]),
                         b"\0" + pixels[:6] + b"\0" + pixels[8:14])
        with self.assertRaises(ValueError):
            rgb_png(2, 2, 5, pixels)
        with self.assertRaises(ValueError):
            rgb_png(2, 2, 8, pixels[:-1])


if __name__ == "__main__":
    unittest.main()
