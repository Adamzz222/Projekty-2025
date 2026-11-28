import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gazebo_path import demo_phase, demo_state


class GazeboManeuverTests(unittest.TestCase):
    def test_phase_schedule_repeats_in_both_directions(self):
        expected = ((0, "ROZPEDZANIE"), (4, "JAZDA"), (12, "HAMOWANIE"),
                    (14, "POSTOJ"), (17, "ZMIANA_KIERUNKU"))
        for offset in (0, 19, 38, 57):
            for t, label in expected:
                self.assertEqual(demo_phase(offset + t), label)

    def test_position_velocity_acceleration_continuous_at_every_join(self):
        fields = ("north_m", "east_m", "vn_mps", "ve_mps", "an_mps2", "ae_mps2")
        for t in (4, 12, 14, 17, 19, 23, 31, 33, 36, 38):
            before, after = demo_state(t - 1e-7), demo_state(t + 1e-7)
            for field in fields:
                self.assertAlmostEqual(getattr(before, field), getattr(after, field),
                                       delta=1e-6, msg=f"{field} discontinuity at {t}")
            # Circular headings wrap at 2*pi; compare directions, not raw angles.
            self.assertAlmostEqual(math.sin(before.heading_rad), math.sin(after.heading_rad), delta=1e-6)
            self.assertAlmostEqual(math.cos(before.heading_rad), math.cos(after.heading_rad), delta=1e-6)

    def test_velocity_and_acceleration_match_position_derivatives(self):
        dt = 1e-4
        for t in (0.5, 2, 5, 11, 12.5, 13.5, 18, 19.5, 22, 24, 31.5, 32.5, 36.5):
            before, state, after = (demo_state(t + x) for x in (-dt, 0, dt))
            for position, velocity, acceleration in (("north_m", "vn_mps", "an_mps2"),
                                                      ("east_m", "ve_mps", "ae_mps2")):
                self.assertAlmostEqual((getattr(after, position) - getattr(before, position)) / (2 * dt),
                                       getattr(state, velocity), delta=1e-6)
                self.assertAlmostEqual((getattr(after, velocity) - getattr(before, velocity)) / (2 * dt),
                                       getattr(state, acceleration), delta=1e-6)

    def test_speed_limit_and_road_geometry_over_multiple_cycles(self):
        for speed in (0.5, 1.5, 3.0):
            for i in range(1901):
                state = demo_state(i / 20, speed)
                self.assertLessEqual(math.hypot(state.vn_mps, state.ve_mps), speed + 1e-12)
                self.assertAlmostEqual(math.hypot(state.north_m - 2, state.east_m - 15), 15, places=10)
                if math.hypot(state.vn_mps, state.ve_mps) > 1e-8:
                    self.assertGreater(state.vn_mps * math.cos(state.heading_rad) +
                                       state.ve_mps * math.sin(state.heading_rad), 0)

    def test_hold_and_turn_have_no_translation(self):
        for stopped_at in (14, 33):
            stopped = demo_state(stopped_at)
            for offset in (0, 1, 2.9, 3, 4, 4.999):
                state = demo_state(stopped_at + offset)
                self.assertEqual((state.north_m, state.east_m), (stopped.north_m, stopped.east_m))
                self.assertEqual((state.vn_mps, state.ve_mps, state.an_mps2, state.ae_mps2), (0, 0, 0, 0))
            turning = demo_state(stopped_at + 4)
            self.assertAlmostEqual(math.cos(turning.heading_rad - stopped.heading_rad), 0, places=10)

    def test_reverse_retraces_arc_and_returns_to_start(self):
        far = demo_state(14)
        self.assertAlmostEqual(far.north_m, 2 + 15 * math.sin(33 / 15))
        self.assertAlmostEqual(far.east_m, 15 * (1 - math.cos(33 / 15)))
        reverse = demo_state(19)
        self.assertEqual((far.north_m, far.east_m), (reverse.north_m, reverse.east_m))
        self.assertAlmostEqual(math.cos(reverse.heading_rad - far.heading_rad), -1)
        start = demo_state(0)
        for t in (33, 38, 76):
            state = demo_state(t)
            self.assertAlmostEqual(state.north_m, start.north_m, places=12)
            self.assertAlmostEqual(state.east_m, start.east_m, places=12)
            self.assertEqual((state.vn_mps, state.ve_mps), (0, 0))

    def test_invalid_inputs_rejected(self):
        for t in (-1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                demo_phase(t)
            with self.assertRaises(ValueError):
                demo_state(t)
        for speed in (0, -1, 3.1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                demo_state(0, speed)


if __name__ == "__main__":
    unittest.main()
