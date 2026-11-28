"""Camera-only landing geometry, default single marker, and opt-in layouts."""
import math
import unittest

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None

if cv2 is not None:
    from gepard_landing.vision import MarkerSpec, RelativeLandingVision
    from gepard_vision.geolocation import CameraCalibration


@unittest.skipIf(cv2 is None, "Pi camera tests require OpenCV and NumPy")
class LandingVisionTests(unittest.TestCase):
    def setUp(self):
        self.camera = CameraCalibration(width=1920, height=1200, hfov_rad=math.pi / 2,
                                        pitch_down_rad=math.pi / 2, offset_frd_m=(.2, 0, .15))
        self.vision = RelativeLandingVision(self.camera)
        self.stamp = 1_000_000_000

    def enable_optional_multimarker_board(self, tilted_camera=False):
        if tilted_camera:
            self.camera = CameraCalibration(width=1920, height=1200, hfov_rad=math.pi / 2,
                                            pitch_down_rad=math.radians(75), offset_frd_m=(.2, 0, .15))
        self.vision = RelativeLandingVision(
            self.camera, markers=(MarkerSpec(0, .64), MarkerSpec(1, .05, (0., .36))))

    def project(self, spec, center_body=(0, 0, 5), heading=.3, roll=0, pitch=0):
        # Independent frame construction: board right=body right; printed top
        # =body forward; printed normal=body up. Camera axes explicitly written.
        theta = self.camera.pitch_down_rad
        optical_from_body = np.array([[0, 1, 0], [-math.sin(theta), 0, math.cos(theta)],
                                      [math.cos(theta), 0, math.sin(theta)]])
        c, s = math.cos(heading), math.sin(heading)
        yaw_rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        tilt = np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])
        board_to_body = tilt @ yaw_rotation @ np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
        rotation = optical_from_body @ board_to_body
        # Offset belongs to the PRINTED BOARD, never to camera axes.
        center_camera = optical_from_body @ np.asarray(center_body)
        marker_camera = center_camera + rotation @ np.array([*spec.center_xy_m, 0])
        rvec, _ = cv2.Rodrigues(rotation)
        points, _ = cv2.projectPoints(spec.object_corners, rvec, marker_camera,
                                      self.vision.camera_matrix, np.zeros(5))
        return points.reshape(4, 2)

    def render(self, items):
        canvas = np.full((1200, 1920, 3), 255, dtype=np.uint8)
        for identity, corners in items:
            if hasattr(cv2.aruco, "generateImageMarker"):
                tag = cv2.aruco.generateImageMarker(self.vision.dictionary, identity, 280)
            else:
                tag = cv2.aruco.drawMarker(self.vision.dictionary, identity, 280)
            source = np.array([[0, 0], [279, 0], [279, 279], [0, 279]], dtype=np.float32)
            transform = cv2.getPerspectiveTransform(source, np.asarray(corners, dtype=np.float32))
            warped = cv2.warpPerspective(tag, transform, (1920, 1200), flags=cv2.INTER_NEAREST,
                                         borderValue=255)
            canvas = np.minimum(canvas, warped[:, :, None])
        return canvas

    def test_metric_round_trip_for_altitude_heading_and_vehicle_tilt(self):
        spec = self.vision.markers[0]
        for height in (1.5, 5, 15, 30):
            for heading in (-2.7, -.1, 1.2, 3.0):
                expected = np.array([height * .06, -height * .04, height])
                corners = self.project(spec, expected, heading, roll=.08, pitch=-.12)
                observation = self.vision.pose_from_corners(0, corners, self.stamp, self.stamp)
                self.assertIsNotNone(observation, self.vision.last_reason)
                np.testing.assert_allclose(observation.position_body_m, expected, atol=1e-7)
                self.assertLess(observation.reprojection_error_px, 1e-7)

    def test_camera_origin_and_body_origin_remain_distinct(self):
        expected = np.array([.3, -.2, 3.0])
        obs = self.vision.pose_from_corners(0, self.project(self.vision.markers[0], expected), self.stamp, self.stamp)
        np.testing.assert_allclose(obs.position_body_m, expected, atol=1e-8)
        np.testing.assert_allclose(obs.body_origin_position_m, expected + (.2, 0, .15), atol=1e-8)
        self.assertAlmostEqual(obs.distance_m, np.linalg.norm(expected), places=7)

    def test_image_bounds_use_sensor_corners_and_independent_width_height(self):
        spec = self.vision.markers[0]
        for center, heading in (((.2, -.15, 3.), .7), ((-2.65, .1, 5.), -.3)):
            points = self.project(spec, center, heading=heading)
            obs = self.vision.pose_from_corners(0, points, self.stamp, self.stamp)
            self.assertIsNotNone(obs, self.vision.last_reason)
            expected = (min(points[:, 0])/1920, min(points[:, 1])/1200,
                        max(points[:, 0])/1920, max(points[:, 1])/1200)
            np.testing.assert_allclose(obs.image_bounds_norm, expected, atol=1e-12)
            xmin, ymin, xmax, ymax = expected
            self.assertAlmostEqual(obs.image_margin_fraction, min(xmin, ymin, 1-xmax, 1-ymax))
            points[:] = 0  # Metadata and saved corners cannot alias caller data.
            np.testing.assert_allclose(obs.image_bounds_norm, expected, atol=1e-12)
        self.assertLess(obs.image_margin_fraction, .1)
        self.assertEqual(self.vision.last_reason, 'OBSERVED',
                         'A valid near-edge exposure remains observed; policy owns acquisition')

    def test_small_marker_offset_rotates_with_board_heading(self):
        self.enable_optional_multimarker_board()
        for heading in (-2.2, -.3, 1.8):
            expected = np.array([.1, -.05, 1.5])
            corners = self.project(self.vision.markers[1], expected, heading)
            obs = self.vision.pose_from_corners(1, corners, self.stamp, self.stamp)
            self.assertIsNotNone(obs, self.vision.last_reason)
            np.testing.assert_allclose(obs.position_body_m, expected, atol=1e-7)

    def test_small_sensor_noise_at_final_approach_is_bounded(self):
        rng = np.random.default_rng(937)
        expected = np.array([.07, -.11, 1.8])
        errors = []
        for _ in range(40):
            corners = self.project(self.vision.markers[0], expected, heading=.7)
            corners += rng.normal(0, .15, corners.shape)
            obs = self.vision.pose_from_corners(0, corners, self.stamp, self.stamp)
            self.assertIsNotNone(obs, self.vision.last_reason)
            errors.append(np.linalg.norm(np.asarray(obs.position_body_m) - expected))
        self.assertLess(max(errors), .015)

    def test_real_decoder_uses_large_marker_when_both_are_visible(self):
        self.enable_optional_multimarker_board()
        center = np.array([.1, -.05, 2.5])
        image = self.render([(s.marker_id, self.project(s, center)) for s in self.vision.markers.values()])
        obs = self.vision.detect(image, self.stamp, self.stamp)
        self.assertIsNotNone(obs, self.vision.last_reason)
        self.assertEqual(obs.marker_id, 0)
        np.testing.assert_allclose(obs.position_body_m, center, atol=.025)

    def test_real_decoder_hands_over_to_offset_small_marker_near_ground(self):
        # Retain coverage of the optional legacy layout; default landing has
        # neither this small marker nor this 15-degree camera tilt.
        self.enable_optional_multimarker_board(tilted_camera=True)
        center = np.array([0.0, 0.0, .7])
        small = self.vision.markers[1]
        # The large marker is clipped by the sensor while the small top-border
        # marker remains fully visible. It must still report BOARD center.
        image = self.render([(s.marker_id, self.project(s, center, heading=0))
                             for s in self.vision.markers.values()])
        obs = self.vision.detect(image, self.stamp, self.stamp)
        self.assertIsNotNone(obs, self.vision.last_reason)
        self.assertEqual(obs.marker_id, small.marker_id)
        np.testing.assert_allclose(obs.position_body_m, center, atol=.025)

    def test_blank_after_valid_frame_never_reuses_old_pose(self):
        image = self.render([(0, self.project(self.vision.markers[0]))])
        self.assertIsNotNone(self.vision.detect(image, self.stamp, self.stamp))
        self.assertIsNone(self.vision.detect(np.full_like(image, 255), self.stamp + 1, self.stamp + 1))
        self.assertEqual(self.vision.last_reason, "MARKER_LOST")

    def test_default_detector_accepts_only_centered_large_marker(self):
        self.assertEqual(set(self.vision.markers), {0})
        self.assertEqual(self.vision.markers[0], MarkerSpec(0, .64))
        small = MarkerSpec(1, .05, (0., .36))
        points = self.project(small, (0., 0., 1.5))
        self.assertIsNone(self.vision.detect(self.render([(1, points)]), self.stamp, self.stamp))
        self.assertIsNone(self.vision.pose_from_corners(1, points, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "WRONG_ID")

    def test_nadir_camera_loses_large_marker_when_approaching_too_close(self):
        spec = self.vision.markers[0]
        visible = self.render([(0, self.project(spec, (0., 0., 1.), heading=0))])
        self.assertIsNotNone(self.vision.detect(visible, self.stamp, self.stamp))
        # At 40 cm the 64 cm code cannot fit vertically in this sensor/FOV.
        # It must not turn partial cells into a landing fix or reuse old pose.
        clipped = self.render([(0, self.project(spec, (0., 0., .4), heading=0))])
        self.assertIsNone(self.vision.detect(clipped, self.stamp + 1, self.stamp + 1))
        self.assertEqual(self.vision.last_reason, "MARKER_LOST")

    def test_wrong_id_does_not_become_a_landing_target(self):
        points = self.project(self.vision.markers[0])
        self.assertIsNone(self.vision.detect(self.render([(42, points)]), self.stamp, self.stamp))
        self.assertIsNone(self.vision.pose_from_corners(42, points, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "WRONG_ID")

    def test_duplicate_identity_is_rejected(self):
        spec = self.vision.markers[0]
        image = self.render([(0, self.project(spec, (0, -1, 5))),
                             (0, self.project(spec, (0, 1, 5)))])
        self.assertIsNone(self.vision.detect(image, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "AMBIGUOUS_ID")

    def test_inconsistent_two_marker_layout_is_rejected(self):
        self.enable_optional_multimarker_board()
        image = self.render([(0, self.project(self.vision.markers[0], (0, 0, 2.5))),
                             (1, self.project(self.vision.markers[1], (0, .7, 2.5)))])
        self.assertIsNone(self.vision.detect(image, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "INCONSISTENT_BOARD")

    def test_capture_age_and_future_timestamp_are_rejected(self):
        points = self.project(self.vision.markers[0])
        self.assertIsNone(self.vision.pose_from_corners(0, points, self.stamp, self.stamp + 250_000_001))
        self.assertEqual(self.vision.last_reason, "STALE_FRAME")
        self.assertIsNone(self.vision.pose_from_corners(0, points, self.stamp + 1, self.stamp))
        self.assertEqual(self.vision.last_reason, "FUTURE_FRAME")
        self.assertIsNotNone(self.vision.pose_from_corners(0, points, self.stamp, self.stamp + 250_000_000))

    def test_undersized_and_clipped_marker_are_rejected(self):
        points = self.project(self.vision.markers[0], (0, 0, 80))
        self.assertIsNone(self.vision.pose_from_corners(0, points, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "MARKER_TOO_SMALL")
        points = self.project(self.vision.markers[0], (0, 0, .3))
        self.assertIsNone(self.vision.pose_from_corners(0, points, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "CLIPPED_MARKER")

    def test_non_square_corner_outlier_fails_reprojection_gate(self):
        points = self.project(self.vision.markers[0], (0, 0, 3))
        points[0] += (35, 28)
        self.assertIsNone(self.vision.pose_from_corners(0, points, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "POSE_REJECTED")

    def test_out_of_range_depth_is_rejected(self):
        vision = RelativeLandingVision(self.camera, max_depth_m=3)
        points = self.project(self.vision.markers[0], (0, 0, 5))
        self.assertIsNone(vision.pose_from_corners(0, points, self.stamp, self.stamp))
        self.assertEqual(vision.last_reason, "POSE_REJECTED")

    def test_nonfinite_and_crossed_corners_are_rejected(self):
        points = self.project(self.vision.markers[0])
        bad = points.copy()
        bad[0, 0] = np.nan
        self.assertIsNone(self.vision.pose_from_corners(0, bad, self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "INVALID_CORNERS")
        self.assertIsNone(self.vision.pose_from_corners(0, points[[0, 2, 1, 3]], self.stamp, self.stamp))
        self.assertEqual(self.vision.last_reason, "DEGENERATE_MARKER")

    def test_calibration_shape_and_settings_fail_explicitly(self):
        with self.assertRaises(ValueError):
            self.vision.detect(np.zeros((540, 960, 3), dtype=np.uint8), self.stamp, self.stamp)
        with self.assertRaises(ValueError):
            RelativeLandingVision(self.camera, markers=(MarkerSpec(0, .64), MarkerSpec(0, .05)))
        with self.assertRaises(ValueError):
            RelativeLandingVision(self.camera, min_depth_m=2, max_depth_m=1)
        with self.assertRaises(ValueError):
            RelativeLandingVision(self.camera, distortion_coefficients=[np.nan] * 5)
        with self.assertRaises(ValueError):
            self.vision.pose_from_corners(0, self.project(self.vision.markers[0]), -1, 0)


if __name__ == "__main__":
    unittest.main()
