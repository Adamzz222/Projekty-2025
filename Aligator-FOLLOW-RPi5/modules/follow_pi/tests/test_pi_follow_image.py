"""A physical marker projection runs through decoded pixels to the FOLLOW bridge schema."""

from pathlib import Path
import unittest

import cv2
import numpy as np

from bench import printed_board
from follow_camera import FollowObservations
from gepard_follow.config import load_config
from gepard_follow.geofence import WorkAreaConfig, WorkAreaGuard
from gepard_follow.target import TargetBuffer
from pi_camera import load_calibration, make_detector, marker_forward_body
from pi_telemetry import AircraftPose


ROOT = Path(__file__).resolve().parents[1]


class FollowImageTests(unittest.TestCase):
    def test_projected_marker_top_towards_east(self):
        model = load_calibration(ROOT / "config/follow-camera.example.json")
        detector = make_detector(model)
        cfg = load_config(ROOT / "config/follow.toml")
        source = FollowObservations(cfg, 120.5)
        # At yaw zero the body axes align with NED. This car points east:
        # printed right is south, printed top is east. Project its full 80 cm
        # board from 3 m below the aircraft through the tilted FOLLOW camera.
        center = np.array((.85, .12, 3.))
        physical = center + np.array(((.4, .4, 0), (-.4, .4, 0), (-.4,-.4, 0), (.4,-.4, 0)))
        optical = (physical - model.offset_frd_m) @ detector.camera_to_body
        pixels, _ = cv2.projectPoints(optical, np.zeros(3), np.zeros(3),
                                     detector.camera_matrix, detector.distortion)
        board = printed_board(500)
        source_corners = np.float32(((0, 0), (499, 0), (499, 499), (0, 499)))
        warp = cv2.getPerspectiveTransform(source_corners, pixels.reshape(4, 2).astype(np.float32))
        gray = cv2.warpPerspective(board, warp, (model.width, model.height), borderValue=170)
        image = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
        aircraft = AircraftPose(50., 19., (1., 0., 0., 0.))
        for index in range(7):
            capture = 1_000_000_000 + index * 100_000_000
            received = capture + 15_000_000
            obs = detector.detect(image, capture, now_ns=received)
            self.assertIsNotNone(obs, detector.last_reason)
            axis = marker_forward_body(obs, model)
            packet = source.packet(capture, received, aircraft, obs.body_origin_position_m, axis)
        target = TargetBuffer("car-1", .25, 0, 13, 4).accept(packet, received)
        n, e = WorkAreaGuard(WorkAreaConfig(origin_lat_deg=50, origin_lon_deg=19)).local_ne(
            target.lat_deg, target.lon_deg)
        self.assertAlmostEqual(n, .85, delta=.03)
        self.assertAlmostEqual(e, .12, delta=.03)
        self.assertAlmostEqual(target.heading_rad, np.pi / 2, delta=.025)
        self.assertEqual(target.capture_mono_ns, capture)


if __name__ == "__main__":
    unittest.main()
