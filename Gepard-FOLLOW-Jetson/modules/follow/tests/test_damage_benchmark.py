"""Check image-only benchmark geometry and honest rejection/ID accounting."""
import math
from pathlib import Path
import sys
import unittest

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None

if cv2 is not None:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
    from benchmark_landing_damage import DecodeRecorder, HEIGHTS, PROFILES, project_board, raster_frame, summarize
    from landing_board_damage import render_board
    from gepard_landing.vision import RelativeLandingVision
    from gepard_vision.geolocation import CameraCalibration


@unittest.skipIf(cv2 is None, 'OpenCV/numpy require requirements-vision.txt')
class DamageBenchmarkTests(unittest.TestCase):
    def setUp(self):
        self.camera = CameraCalibration(1920, 1200, math.pi/2, math.pi/2, (0, 0, .15))

    def test_nadir_physical_scale_and_optical_origin(self):
        corners, body, optical = project_board(self.camera, 30., 0., 0., 0., 0., 0.)
        # fx=960 px, .8 m / 30 m -> 25.6 px; no CG offset sneaks in.
        np.testing.assert_allclose(corners, [[947.2, 587.2], [972.8, 587.2], [972.8, 612.8], [947.2, 612.8]], atol=1e-9)
        np.testing.assert_allclose(body, [0, 0, 30], atol=1e-12)
        np.testing.assert_allclose(optical, [0, 0, 30], atol=1e-12)

    def test_real_decoding_round_trip_from_tilted_raster(self):
        corners, expected, _ = project_board(self.camera, 5., .17, -.13, .07, -.04, .72)
        image = raster_frame(render_board('clean'), self.camera, corners)
        vision = RelativeLandingVision(self.camera)
        observation = vision.detect(image, 1_000_000, 1_000_000)
        self.assertIsNotNone(observation, vision.last_reason)
        self.assertEqual(observation.marker_id, 0)
        np.testing.assert_allclose(observation.position_body_m, expected, atol=.02)

    def test_raw_wrong_id_is_counted_without_becoming_an_observation(self):
        board = np.full((1000, 1000, 3), 255, np.uint8)
        marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000), 11, 800)
        board[100:900, 100:900] = marker[:, :, None]
        corners, _, _ = project_board(self.camera, 3., 0., 0., 0., 0., .2)
        vision = RelativeLandingVision(self.camera)
        recorder = DecodeRecorder(vision.detector)
        vision.detector = recorder
        self.assertIsNone(vision.detect(raster_frame(board, self.camera, corners), 1, 1))
        self.assertIn(11, recorder.ids)
        self.assertGreater(recorder.calls, 0)

    def test_missing_measurement_does_not_become_zero_error(self):
        rows = [dict(profile=profile, camera_height_m=height, detected=False, reason='MARKER_LOST',
                     raw_wrong_ids=[], marker_id=None, expected_code_clipped=False,
                     projected_code_min_edge_px=20., xy_error_m=None, depth_error_m=None)
                for profile in PROFILES for height in HEIGHTS]
        groups = summarize(rows)
        self.assertEqual(len(groups), 24)
        for group in groups:
            self.assertEqual(group['samples'], 1)
            self.assertEqual(group['detected'], 0)
            self.assertEqual(group['rejected'], 1)
            self.assertIsNone(group['xy_error_median_m'])
            self.assertIsNone(group['absolute_depth_error_p95_m'])


if __name__ == '__main__':
    unittest.main()
