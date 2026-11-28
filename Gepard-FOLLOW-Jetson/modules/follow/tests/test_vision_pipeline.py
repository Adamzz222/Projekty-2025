import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gepard_vision.detection import ArucoDetector, marker_image
from gepard_vision.geolocation import CameraCalibration, DronePose, GroundProjector, GeolocationError
from gepard_vision.synchronization import PoseHistory, TimedPose
from gepard_vision.estimator import TargetEstimator


class MarkerTests(unittest.TestCase):
    def image(self, identifiers):
        image = np.full((500, 1000, 3), 255, dtype=np.uint8)
        for i, identity in enumerate(identifiers):
            image[100:300, 50+i*300:250+i*300] = marker_image(identity, 200)[:, :, None]
        return image

    def test_explicit_identity_and_no_silent_switch(self):
        detector = ArucoDetector(0)
        self.assertEqual(detector.detect(self.image([0, 1])).marker_id, 0)
        self.assertIsNone(detector.detect(self.image([1])))
        self.assertIsNone(detector.detect(self.image([])))
        self.assertEqual(detector.detect(self.image([0])).marker_id, 0)

    def test_duplicate_id_is_ambiguous(self):
        detector = ArucoDetector(0)
        self.assertIsNone(detector.detect(self.image([0, 0])))
        self.assertEqual(detector.last_reason, 'AMBIGUOUS_ID')

    def test_perspective_center_and_rotation(self):
        image = np.full((500, 500), 255, dtype=np.uint8)
        image[100:300, 100:300] = marker_image(0, 200)
        matrix = cv2.getPerspectiveTransform(np.float32([[100,100],[300,100],[300,300],[100,300]]),
                                            np.float32([[110,90],[360,140],[280,340],[150,300]]))
        warped = cv2.warpPerspective(image, matrix, (500,500), borderValue=255)
        observation = ArucoDetector().detect(cv2.cvtColor(warped, cv2.COLOR_GRAY2RGB))
        expected = cv2.perspectiveTransform(np.float32([[[199.5,199.5]]]), matrix)[0,0]
        self.assertIsNotNone(observation)
        self.assertLess(np.linalg.norm(np.array(observation.center)-expected), 1.5)


class SynchronizationTests(unittest.TestCase):
    def test_slow_simulator_preserves_physical_velocity_and_host_freshness_clock(self):
        estimator = TargetEstimator(initial_heading_rad=0)
        for index in range(201):
            estimate = estimator.update(1_000_000_000+index*100_000_000,
                                        index*.05*3, 0, sample_time_ns=index*50_000_000)
        self.assertAlmostEqual(estimate.vn_mps, 3, delta=.05)
        self.assertEqual(estimate.capture_mono_ns, 21_000_000_000)

    def test_interpolates_only_bounded_matching_exposure(self):
        history = PoseHistory(.15)
        history.add(TimedPose(1_000_000_000, 5_000_000_000, (0,0,8), (1,0,0,0)))
        history.add(TimedPose(1_100_000_000, 5_100_000_000, (0,1,8), (1,0,0,0)))
        sample = history.at(1_050_000_000)
        self.assertEqual(sample.position_enu, (0,.5,8))
        self.assertEqual(sample.received_ns, 5_050_000_000)
        self.assertIsNone(history.at(1_110_000_000))
        self.assertFalse(history.add(TimedPose(1_100_000_000, 6_000_000_000, (0,1,8), (1,0,0,0))))
        self.assertEqual(history.at(1_100_000_000).received_ns, 5_100_000_000)
        history.add(TimedPose(2_000_000_000, 6_000_000_000, (0,4,8), (1,0,0,0)))
        self.assertIsNone(history.at(1_500_000_000))


@unittest.skipUnless(sys.platform == 'linux', 'Gepard native geometry builds in Linux/WSL')
class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.projector = GroundProjector(CameraCalibration(1920,1080,1.2))

    def test_center_ray_and_roof_plane_include_lever_arm(self):
        pose = DronePose(0,0,8,(1,0,0,0))
        p = self.projector.project(960,540,pose)
        self.assertAlmostEqual(p.north_m, .2+(8-.15)/math.tan(math.atan2(8,10)), places=8)
        roof = self.projector.project(960,540,pose,1.412)
        self.assertAlmostEqual(roof.north_m, .2+(8-.15-1.412)/.8, places=8)
        self.assertAlmostEqual(roof.east_m, 0, places=8)

    def test_gazebo_north_pose_and_roundtrip_with_tilt(self):
        pose = DronePose.from_gazebo(2,3,8,(math.sqrt(.5),0,0,math.sqrt(.5)))
        self.assertAlmostEqual(abs(pose.quaternion_wxyz[0]), 1)
        for q in ((1,0,0,0),(math.cos(.1),0,math.sin(.1),0)):
            pose = DronePose(3,2,8,q)
            for u,v in ((960,540),(500,800),(1400,300)):
                p = self.projector.project(u,v,pose)
                pixel = self.projector.pixel_for_ground(p.north_m,p.east_m,pose)
                self.assertAlmostEqual(pixel[0],u,places=7)
                self.assertAlmostEqual(pixel[1],v,places=7)

    def test_bad_plane_and_outside_pixel_rejected(self):
        pose = DronePose(0,0,8,(1,0,0,0))
        with self.assertRaises(GeolocationError):
            self.projector.project(960,540,pose,9)
        with self.assertRaises(GeolocationError):
            self.projector.project(-1,540,pose)


if __name__ == '__main__':
    unittest.main()
