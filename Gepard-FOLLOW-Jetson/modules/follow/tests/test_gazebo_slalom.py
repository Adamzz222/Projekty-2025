import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gazebo_path import (SLALOM_PERIOD_S, slalom_geometry, slalom_phase,
                         slalom_state)


class GazeboSlalomTests(unittest.TestCase):
    def test_starts_at_existing_spawn_facing_north(self):
        state = slalom_state(0)
        self.assertEqual((state.north_m, state.east_m), (2.0, 0.0))
        self.assertAlmostEqual(math.cos(state.heading_rad), 1.0)
        self.assertAlmostEqual(math.sin(state.heading_rad), 0.0)
        self.assertEqual((state.vn_mps, state.ve_mps, state.an_mps2, state.ae_mps2),
                         (0.0, 0.0, 0.0, 0.0))

    def test_phase_schedule_and_repeated_cycles(self):
        for cycle in range(4):
            for t, phase in ((0, "ROZPEDZANIE"), (4, "SLALOM"),
                             (36, "HAMOWANIE"), (40, "POSTOJ")):
                self.assertEqual(slalom_phase(cycle * SLALOM_PERIOD_S + t), phase)

    def test_no_position_velocity_acceleration_or_heading_jumps(self):
        fields = ("north_m", "east_m", "vn_mps", "ve_mps", "an_mps2", "ae_mps2")
        for cycle in range(4):
            for boundary in (4, 36, 40, 43):
                t = cycle * SLALOM_PERIOD_S + boundary
                before, after = slalom_state(t - 1e-7), slalom_state(t + 1e-7)
                for field in fields:
                    self.assertAlmostEqual(getattr(before, field), getattr(after, field),
                                           delta=1e-6, msg=f"{field} at t={t}")
                self.assertAlmostEqual(math.cos(before.heading_rad), math.cos(after.heading_rad), delta=1e-6)
                self.assertAlmostEqual(math.sin(before.heading_rad), math.sin(after.heading_rad), delta=1e-6)

    def test_reported_velocity_and_acceleration_match_motion(self):
        dt = 1e-4
        for speed in (3.0, 6.0, 10.0):
            for t in (0.5, 2, 5, 12, 20, 30, 36.5, 38, 40.5, 44, 60, 81, 129.5):
                before, state, after = (slalom_state(t + offset, speed) for offset in (-dt, 0, dt))
                for position, velocity, acceleration in (("north_m", "vn_mps", "an_mps2"),
                                                          ("east_m", "ve_mps", "ae_mps2")):
                    self.assertAlmostEqual((getattr(after, position) - getattr(before, position)) / (2 * dt),
                                           getattr(state, velocity), delta=1e-6)
                    self.assertAlmostEqual((getattr(after, velocity) - getattr(before, velocity)) / (2 * dt),
                                           getattr(state, acceleration), delta=1e-6)

    def test_stops_without_spinning_and_resumes_forward(self):
        for cycle in range(4):
            stop_t = cycle * SLALOM_PERIOD_S + 40
            stopped = slalom_state(stop_t)
            for offset in (0, 1, 2, 2.999):
                state = slalom_state(stop_t + offset)
                self.assertEqual(state, stopped)
            moving = slalom_state(stop_t + 3.2)
            self.assertGreater(moving.vn_mps * math.cos(stopped.heading_rad) +
                               moving.ve_mps * math.sin(stopped.heading_rad), 0)

    def test_ground_speed_and_heading_rate_are_bounded_in_both_bends(self):
        dt = 0.02
        rates = []
        for speed in (0.5, 1.5, 3.0, 6.0):
            previous = slalom_state(0, speed)
            for i in range(1, 15001):
                state = slalom_state(i * dt, speed)
                self.assertLessEqual(math.hypot(state.vn_mps, state.ve_mps), speed + 1e-12)
                delta = math.atan2(math.sin(state.heading_rad - previous.heading_rad),
                                   math.cos(state.heading_rad - previous.heading_rad))
                yaw_rate = delta / dt
                self.assertLess(abs(yaw_rate), 0.27 if speed > 3 else 0.2)
                self.assertLess(math.hypot(state.an_mps2, state.ae_mps2), 3.0 if speed > 3 else 1.3)
                if speed == 3:
                    rates.append(yaw_rate)
                if math.hypot(state.vn_mps, state.ve_mps) > 1e-8:
                    self.assertGreater(state.vn_mps * math.cos(state.heading_rad) +
                                       state.ve_mps * math.sin(state.heading_rad), 0)
                previous = state
        self.assertLess(min(rates), -0.05)
        self.assertGreater(max(rates), 0.05)

    def test_road_closes_smoothly_without_zero_tangent(self):
        for theta in (0, 0.3, 1, math.pi, 5):
            a, b = slalom_geometry(theta), slalom_geometry(theta + 2 * math.pi)
            for left, right in zip(a, b):
                self.assertAlmostEqual(left, right, places=10)
        for i in range(1001):
            n, e, dn, de, ddn, dde = slalom_geometry(i * 2 * math.pi / 1000)
            self.assertGreater(math.hypot(dn, de), 20)
            self.assertLess(math.hypot(n - 2, e), 50)

    def test_road_derivatives_match_geometry(self):
        dt = 1e-5
        for theta in (0, 0.5, 1, math.pi / 2, 4, 5.6):
            before, state, after = (slalom_geometry(theta + x) for x in (-dt, 0, dt))
            for coordinate in (0, 1):
                self.assertAlmostEqual((after[coordinate] - before[coordinate]) / (2 * dt),
                                       state[coordinate + 2], delta=1e-7)
                self.assertAlmostEqual((after[coordinate + 2] - before[coordinate + 2]) / (2 * dt),
                                       state[coordinate + 4], delta=1e-7)

    def test_invalid_inputs_rejected(self):
        for t in (-1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                slalom_phase(t)
            with self.assertRaises(ValueError):
                slalom_state(t)
        for speed in (0, -1, 10.1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                slalom_state(0, speed)
        for theta in (math.inf, math.nan):
            with self.assertRaises(ValueError):
                slalom_geometry(theta)


if __name__ == "__main__":
    unittest.main()
