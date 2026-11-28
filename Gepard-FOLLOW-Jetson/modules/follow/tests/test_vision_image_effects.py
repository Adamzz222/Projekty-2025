from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gepard_vision.detection import ArucoDetector, marker_image
from gepard_vision.image_effects import ImageEffects


class ImageEffectsTests(unittest.TestCase):
    def test_twenty_pixel_ar0234_code_across_rotations(self):
        board = np.full((420, 420), 255, np.uint8)
        board[70:350, 70:350] = marker_image(0, 280)
        source = np.float32([[70,70], [349,70], [349,349], [70,349]])
        detector, effects = ArucoDetector(), ImageEffects(True, haze_strength=.1)
        observed = 0
        for index in range(36):
            angle = index * np.pi / 18
            rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
            destination = np.float32([[-10,-10], [10,-10], [10,10], [-10,10]]) @ rotation.T + (100.3,100.1)
            transform = cv2.getPerspectiveTransform(source, np.float32(destination))
            gray = cv2.warpPerspective(board, transform, (200,200), borderValue=170)
            result = detector.detect(effects.apply(cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB), index*33333333))
            if result:
                observed += 1
                self.assertEqual(result.marker_id, 0)
                self.assertLess(np.linalg.norm(np.array(result.center)-(100.3,100.1)), 1)
        self.assertGreaterEqual(observed, 34)
        # No persistence: a blank current frame cannot reuse the previous code.
        self.assertIsNone(detector.detect(np.full((200,200,3), 170, np.uint8)))

    def test_exposure_is_reproducible_independent_of_skipped_frames(self):
        effects = ImageEffects(enabled=True)
        rgb = np.full((60, 80, 3), 127, dtype=np.uint8)
        first = effects.apply(rgb, 100_000_000)
        other = effects.apply(rgb, 150_000_000)
        repeated = effects.apply(rgb, 100_000_000)
        np.testing.assert_array_equal(first, repeated)
        self.assertFalse(np.array_equal(first, other))
        self.assertAlmostEqual(float(first.mean()), 127, delta=.1)
        self.assertAlmostEqual(float(first.std()), 3, delta=.1)

    def test_no_effect_preserves_pixels_without_aliasing_input(self):
        rgb = np.arange(180, dtype=np.uint8).reshape(6, 10, 3)
        for effects in (ImageEffects(), ImageEffects(True, 0, 0)):
            result = effects.apply(rgb, 0)
            np.testing.assert_array_equal(result, rgb)
            self.assertFalse(np.shares_memory(result, rgb))

    def test_noise_saturates_and_never_mutates_source(self):
        rgb = np.zeros((80, 80, 3), dtype=np.uint8)
        rgb[:, 40:] = 255
        original = rgb.copy()
        result = ImageEffects(True).apply(rgb, 500_000_000)
        np.testing.assert_array_equal(rgb, original)
        self.assertEqual(result.dtype, np.uint8)
        self.assertEqual(result.shape, rgb.shape)
        self.assertEqual(int(result.min()), 0)
        self.assertEqual(int(result.max()), 255)
        self.assertLess(float(result[:, :30].mean()), 2)
        self.assertGreater(float(result[:, 50:].mean()), 253)

    def test_thirty_pixel_perspective_marker_survives_mild_degradation(self):
        # A 64 cm black code occupies roughly 30 pixels at 30 m AGL with
        # the 1920 px / 1.2 rad camera. Exercise subpixel perspective edges.
        board = np.full((420, 420), 255, dtype=np.uint8)
        board[70:350, 70:350] = marker_image(0, 280)
        source = np.float32([[70,70], [349,70], [349,349], [70,349]])
        destination = np.float32([[85.1,80.4], [115.2,81.7], [114.0,110.9], [84.6,111.3]])
        transform = cv2.getPerspectiveTransform(source, destination)
        image = cv2.warpPerspective(board, transform, (200, 200),
                                    flags=cv2.INTER_LINEAR, borderValue=170)
        rgb = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
        detector = ArucoDetector(0)
        effects = ImageEffects(True, haze_strength=.10)
        expected_center = cv2.perspectiveTransform(np.float32([[[209.5,209.5]]]), transform)[0,0]
        for index in range(12):
            with self.subTest(exposure=index):
                observation = detector.detect(effects.apply(rgb, index*50_000_000))
                self.assertIsNotNone(observation)
                self.assertEqual(observation.marker_id, 0)
                self.assertLess(np.linalg.norm(np.array(observation.center)-expected_center), 1)

    def test_invalid_configuration_is_rejected(self):
        for arguments in ({'noise_stddev': -1}, {'noise_stddev': float('nan')},
                          {'blur_sigma_px': float('inf')}, {'seed': -1},
                          {'enabled': 'yes'}):
            with self.subTest(arguments=arguments), self.assertRaises(ValueError):
                ImageEffects(**arguments)

    def test_haze_reduces_contrast_before_detection(self):
        source = np.zeros((20, 30, 3), dtype=np.uint8)
        source[:, 15:] = 255
        result = ImageEffects(True, noise_stddev=0, blur_sigma_px=0, haze_strength=.1).apply(source, 1)
        self.assertEqual(int(result[10, 3, 0]), 21)
        self.assertEqual(int(result[10, 22, 0]), 250)
        self.assertLess(int(result.max())-int(result.min()), 255)


if __name__ == '__main__':
    unittest.main()
