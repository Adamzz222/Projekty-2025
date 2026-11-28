import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gepard_vision.estimator import TargetEstimator


def ns(t):
    return round(t * 1_000_000_000)


class VisionEstimatorTests(unittest.TestCase):
    def test_body_heading_stays_forward_during_reverse_and_missing_angle(self):
        estimator = TargetEstimator()
        for i in range(121):
            result = estimator.update(ns(i / 30), -i / 10, 0,
                                      observed_heading_rad=0 if i < 60 else None)
            self.assertEqual(result.heading_rad, 0)
        self.assertTrue(result.ready)
        self.assertAlmostEqual(result.vn_mps, -3, delta=.05)
        self.assertEqual(result.capture_mono_ns, ns(4))

    def test_measured_heading_wraps_short_way_and_rejections_do_not_change_it(self):
        estimator = TargetEstimator()
        for i in range(31):
            before = estimator.update(ns(i / 30), 0, 0, observed_heading_rad=math.pi-.02)
        result = estimator.update(ns(31 / 30), 0, 0, observed_heading_rad=-math.pi+.02)
        self.assertGreater(abs(result.heading_rad), 3.1)
        self.assertIsNone(estimator.update(ns(32 / 30), 100, 0, observed_heading_rad=0))
        self.assertIs(estimator.latest, result)
        for angle in (True, math.nan, math.inf):
            with self.assertRaises(ValueError):
                estimator.update(ns(33 / 30), 0, 0, observed_heading_rad=angle)
            self.assertIs(estimator.latest, result)

    def test_stationary_start_requires_explicit_heading_or_observed_motion(self):
        unknown = TargetEstimator()
        assumed = TargetEstimator(initial_heading_rad=0)
        for i in range(31):
            first = unknown.update(ns(i / 20), 10, 4)
            second = assumed.update(ns(i / 20), 10, 4)
        self.assertFalse(first.ready)
        self.assertIsNone(first.heading_rad)
        self.assertTrue(second.ready)
        self.assertEqual((second.vn_mps, second.ve_mps, second.an_mps2, second.ae_mps2), (0, 0, 0, 0))

    def test_filters_noisy_constant_motion_without_raw_difference_spikes(self):
        rng = np.random.default_rng(731)
        estimator = TargetEstimator()
        errors, velocity_errors, raw_velocity_errors = [], [], []
        previous = None
        for i in range(401):
            t = i / 20
            point = np.array((3 * t, 4 * t)) + rng.normal(0, 0.25, 2)
            result = estimator.update(ns(t), *point)
            self.assertIsNotNone(result)
            if t > 3:
                errors.append(math.hypot(result.north_m - 3 * t, result.east_m - 4 * t))
                velocity_errors.append(math.hypot(result.vn_mps - 3, result.ve_mps - 4))
                raw_velocity_errors.append(np.linalg.norm((point - previous) * 20 - (3, 4)))
            previous = point
        self.assertTrue(result.ready)
        self.assertLess(np.mean(errors), 0.22)
        self.assertLess(np.mean(velocity_errors), 0.65)
        self.assertLess(np.mean(velocity_errors), np.mean(raw_velocity_errors) / 5)
        self.assertAlmostEqual(result.heading_rad, math.atan2(4, 3), delta=0.1)

    def test_acceleration_and_braking_come_from_observed_positions(self):
        estimator = TargetEstimator(initial_heading_rad=0)
        states = {}
        for i in range(321):
            t = i / 20
            if t <= 2:
                north = 0
            elif t <= 6:
                north = 0.75 * (t - 2)**2
            elif t <= 8:
                north = 12 + 6 * (t - 6)
            elif t <= 12:
                north = 24 + 6 * (t - 8) - 0.75 * (t - 8)**2
            else:
                north = 36
            result = estimator.update(ns(t), north, 0)
            self.assertIsNotNone(result)
            states[round(t, 2)] = result
            self.assertLessEqual(math.hypot(result.vn_mps, result.ve_mps), 10 + 1e-12)
            self.assertLessEqual(math.hypot(result.an_mps2, result.ae_mps2), 4 + 1e-12)
        # Before the first position change, there is no anticipatory acceleration.
        self.assertEqual(states[2.0].an_mps2, 0)
        self.assertEqual(states[2.0].vn_mps, 0)
        self.assertAlmostEqual(states[5.0].vn_mps, 4.5, delta=0.25)
        self.assertAlmostEqual(states[5.0].an_mps2, 1.5, delta=0.25)
        self.assertAlmostEqual(states[11.0].vn_mps, 1.5, delta=0.25)
        self.assertAlmostEqual(states[11.0].an_mps2, -1.5, delta=0.25)
        self.assertLess(abs(result.vn_mps), 0.05)
        self.assertLess(abs(result.an_mps2), 0.05)

    def test_rejected_outlier_cannot_freshen_or_move_latest_estimate(self):
        estimator = TargetEstimator(initial_heading_rad=0)
        for i in range(41):
            estimator.update(ns(i / 20), i / 10, 0)
        before = estimator.latest
        self.assertIsNone(estimator.update(ns(2.05), 100, 100))
        self.assertEqual(estimator.last_rejection_reason, "innovation_outlier")
        self.assertIs(estimator.latest, before)
        self.assertIsNone(estimator.update(ns(2.05), 4.1, 0))
        result = estimator.update(ns(2.10), 4.2, 0)
        self.assertAlmostEqual(result.north_m, 4.2, delta=0.1)
        self.assertEqual(result.capture_mono_ns, ns(2.10))

    def test_duplicate_regressing_and_low_quality_frames_do_not_update(self):
        estimator = TargetEstimator(initial_heading_rad=0)
        before = estimator.update(ns(1), 1, 2)
        for timestamp, quality in ((ns(1), 1), (ns(0.9), 1), (ns(1.1), 0.1)):
            self.assertIsNone(estimator.update(timestamp, 100, 100, quality))
            self.assertIs(estimator.latest, before)
        self.assertEqual(estimator.latest.capture_mono_ns, ns(1))

    def test_long_gap_reacquisition_starts_with_zero_motion_and_new_warmup(self):
        estimator = TargetEstimator(initial_heading_rad=0)
        for i in range(41):
            before = estimator.update(ns(i / 20), i / 4, 0)
        self.assertTrue(before.ready)
        result = estimator.update(ns(4), 20, 1)
        self.assertTrue(result.reset)
        self.assertFalse(result.ready)
        self.assertEqual((result.vn_mps, result.ve_mps, result.an_mps2, result.ae_mps2), (0, 0, 0, 0))
        for i in range(1, 12):
            result = estimator.update(ns(4 + i / 20), 20, 1)
        self.assertTrue(result.ready)

    def test_heading_is_held_during_noisy_stop(self):
        rng = np.random.default_rng(9)
        estimator = TargetEstimator(initial_heading_rad=0)
        for i in range(301):
            t = i / 20
            if t < 5:
                north = 4 * t
            elif t < 7:
                north = 20 + 4 * (t - 5) - (t - 5)**2
            else:
                north = 24
            measurement = (north + rng.normal(0, 0.03), rng.normal(0, 0.03))
            result = estimator.update(ns(t), *measurement)
            if t == 10:
                stopped_heading = result.heading_rad
            if t > 10:
                self.assertEqual(result.heading_rad, stopped_heading)
        self.assertAlmostEqual(result.heading_rad, 0, delta=0.15)

    def test_a_future_measurement_cannot_change_an_earlier_returned_result(self):
        first, second = TargetEstimator(initial_heading_rad=0), TargetEstimator(initial_heading_rad=0)
        for i in range(31):
            a = first.update(ns(i / 20), i / 5, 0)
            b = second.update(ns(i / 20), i / 5, 0)
            self.assertEqual(a, b)
        saved = a
        for i in range(31, 61):
            first.update(ns(i / 20), i / 5, (i - 30) / 10)
        self.assertEqual(saved, b)
        self.assertEqual(saved.capture_mono_ns, ns(1.5))

    def test_invalid_values_raise_without_corrupting_latest(self):
        estimator = TargetEstimator(initial_heading_rad=0)
        before = estimator.update(0, 0, 0)
        for args in ((-1, 0, 0), (True, 0, 0), (1.2, 0, 0),
                     (1, math.nan, 0), (1, 0, math.inf), (1, 0, 0, 0),
                     (1, 0, 0, 1.1)):
            with self.assertRaises(ValueError):
                estimator.update(*args)
            self.assertIs(estimator.latest, before)
        for kwargs in ({"max_speed_mps": 0}, {"max_gap_s": math.inf},
                       {"min_observations": 1}, {"initial_heading_rad": math.nan}):
            with self.assertRaises(ValueError):
                TargetEstimator(**kwargs)


if __name__ == "__main__":
    unittest.main()
