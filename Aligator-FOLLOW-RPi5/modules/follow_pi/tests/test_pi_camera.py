"""Exercise the image → landing bridge boundary without CSI or an autopilot."""
import contextlib
from dataclasses import replace
import io
import json
import math
import socket
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

import pi_camera as pi
from gepard_landing.bridge import LandingBuffer


class PiCameraTests(unittest.TestCase):
    def setUp(self):
        self.model = replace(pi.load_calibration(pi.ROOT / "config/camera.example.json"),
                             width=640, height=480, intrinsics=(500., 500., 319.5, 239.5))
        self.detector = pi.make_detector(self.model)

    def image(self, marker=0):
        aruco = cv2.aruco
        generate = getattr(aruco, "generateImageMarker", None) or aruco.drawMarker
        tile = generate(self.detector.dictionary, marker, 128)
        image = np.full((480, 640, 3), 255, np.uint8)
        image[176:304, 256:384] = tile[:, :, None]
        return image

    def test_metric_axes_and_aruco_orientation(self):
        rgb = self.image()
        obs = self.detector.detect(rgb, 100, 100)
        self.assertIsNotNone(obs)
        np.testing.assert_allclose(obs.position_body_m, (0, 0, 2.5), atol=.025)
        np.testing.assert_allclose(pi.marker_forward_body(obs, self.model), (1, 0, 0), atol=.04)
        rgb[176:304, 256:384] = np.rot90(rgb[176:304, 256:384], -1)
        obs = self.detector.detect(rgb, 200, 200)
        np.testing.assert_allclose(pi.marker_forward_body(obs, self.model), (0, 1, 0), atol=.04)

    def test_follow_heading_with_camera_tilted_at_30m(self):
        model = pi.load_calibration(pi.ROOT / "config/follow-camera.example.json")
        detector = pi.make_detector(model)
        pitch = model.pitch_down_rad
        body_to_camera = np.array([[0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)],
                                   [math.cos(pitch), 0, math.sin(pitch)]])
        center = np.array([6., 0., 30.])
        for yaw in (0., .5, 1.57, 3.):
            forward = (math.cos(yaw), math.sin(yaw), 0)
            right = (-math.sin(yaw), math.cos(yaw), 0)
            board_to_body = np.column_stack((right, forward, [0, 0, -1]))
            r = cv2.Rodrigues(body_to_camera @ board_to_body)[0]
            corners = cv2.projectPoints(detector.markers[0].object_corners, r, body_to_camera @ center,
                                        detector.camera_matrix, detector.distortion)[0].reshape(4, 2)
            obs = detector.pose_from_corners(0, corners, 100, 100)
            self.assertIsNotNone(obs)
            np.testing.assert_allclose(obs.position_body_m, center, atol=1e-5)
            np.testing.assert_allclose(pi.marker_forward_body(obs, model), forward, atol=.01)

    def test_publication_includes_only_fresh_accepted_exposures(self):
        # Blank, wrong ID, a valid exposure, then an exposure whose processing
        # ends too late. A real UDP receiver validates the resulting wire bytes.
        now = 1_000_000_000
        frames = [np.zeros((480, 640, 3), np.uint8), self.image(1), self.image(), self.image()]
        source = Mock(last_scaler_crop=(0, 0, 640, 480), last_exposure_us=999)
        source.read.side_effect = [(im, now + index) for index, im in enumerate(frames)]
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            rx.bind(("127.0.0.1", 0))
            rx.settimeout(.1)
            args = SimpleNamespace(frames=len(frames), session="bench", target_port=rx.getsockname()[1])
            times = [now, now, now+1, now+1, now+2, now+2, now+3, now+3+pi.MAX_AGE_NS+1]
            output = io.StringIO()
            with patch.object(pi.time, "monotonic_ns", side_effect=times), contextlib.redirect_stdout(output):
                pi.observe(source, self.model, self.detector, args, tx)
            rows = [json.loads(line) for line in output.getvalue().splitlines()]
            self.assertEqual([r["published"] for r in rows], [False, False, True, False])
            self.assertEqual(rows[-1]["status"], "INFERENCE_TOO_LATE")
            packet = json.loads(rx.recv(4096))
            m = LandingBuffer().accept(packet, now+3)
            self.assertEqual(m.capture_mono_ns, now+2)
            self.assertEqual(m.seq, 0)
            self.assertLess(abs(m.position_body_m[2]-2.5), .025)
            with self.assertRaises(socket.timeout):
                rx.recv(4096)

    def test_sensor_age_survives_clock_conversion(self):
        self.assertEqual(pi.boot_to_monotonic(480_000_000, 500_000_000, 380_000_000), 360_000_000)
        for value in (None, True, 501, 0):
            with self.assertRaises(ValueError):
                pi.boot_to_monotonic(value, 500, 400)

    def test_repeated_exposure_or_wrong_crop_releases_capture(self):
        expected = (0, 0, 640, 480)
        source = pi.PiCameraSource(replace(self.model, measured=True, scaler_crop=expected))
        req = Mock()
        req.get_metadata.side_effect = [
            {"SensorTimestamp": 95, "ScalerCrop": expected},
            {"SensorTimestamp": 95, "ScalerCrop": expected},
            {"SensorTimestamp": 96, "ScalerCrop": (20, 20, 600, 440)},
        ]
        req.make_array.return_value = self.image()
        source.camera = Mock()
        source.camera.capture_request.return_value = req
        with patch.object(pi.time, "monotonic_ns", return_value=90), \
                patch.object(pi.time, "CLOCK_BOOTTIME", 7, create=True), \
                patch.object(pi.time, "clock_gettime_ns", return_value=100, create=True):
            rgb, stamp = source.read()
            self.assertEqual(stamp, 85)
            self.assertEqual(rgb.shape, (480, 640, 3))
            with self.assertRaisesRegex(ValueError, "SensorTimestamp"):
                source.read()
            with self.assertRaisesRegex(ValueError, "ScalerCrop"):
                source.read()
        self.assertEqual(req.release.call_count, 3)
        self.assertEqual(req.make_array.call_count, 1)

    def test_uncalibrated_publication_stops_before_camera_access(self):
        with patch.object(pi, "PiCameraSource") as source, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(pi.main(["--publish"]), 1)
        source.assert_not_called()

    def test_follow_profile_cannot_publish_landing(self):
        profile = str(pi.ROOT / "config/follow-camera.example.json")
        with patch.object(pi, "PiCameraSource") as source, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(pi.main(["--calibration", profile]), 1)
        source.assert_not_called()
