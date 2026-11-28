import unittest

import cv2
import numpy as np

from calibrate import PATTERN, fit_views


class CalibrationTest(unittest.TestCase):
    def test_held_out_board_views_recover_known_lens(self):
        board = np.zeros((np.prod(PATTERN), 3), np.float32)
        board[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * .022
        k = np.array([[900., 0, 727.], [0, 905., 543.], [0, 0, 1.]])
        rng = np.random.default_rng(17)
        views = []
        for _ in range(30):
            rotation = rng.uniform(-.45, .45, 3)
            translation = rng.uniform([-.32, -.26, .48], [.15, .15, .99])
            corners = cv2.projectPoints(board, rotation, translation, k, np.zeros(5))[0]
            if np.all(corners >= 0) and np.all(corners < (1456, 1088)):
                views.append(corners)
        lens, metrics = fit_views(views, (1456, 1088), 22.)
        self.assertAlmostEqual(lens["fx"], k[0, 0], places=1)
        self.assertLess(metrics["held_out_worst_rms_px"], .001)
        self.assertGreater(metrics["held_out_views"], 0)
        with self.assertRaisesRegex(ValueError, "Move the board"):
            fit_views([views[0]] * 14, (1456, 1088), 22.)

    def test_too_few_views_do_not_create_calibration(self):
        with self.assertRaisesRegex(ValueError, "14"):
            fit_views([], (1456, 1088), 22.)
