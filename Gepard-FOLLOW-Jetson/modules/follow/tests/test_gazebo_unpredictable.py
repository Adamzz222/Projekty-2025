import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gazebo_unpredictable import RandomRoute


class GazeboUnpredictableTests(unittest.TestCase):
    def test_starts_at_rest_facing_north(self):
        for seed in (0, 17, 143, -5):
            state = RandomRoute(seed)(0)
            self.assertEqual((state.north_m, state.east_m, state.vn_mps, state.ve_mps,
                              state.an_mps2, state.ae_mps2, state.heading_rad),
                             (2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))

    def test_seed_replays_independently_of_query_order(self):
        first, second, other = RandomRoute(17), RandomRoute(17), RandomRoute(18)
        times = [0, 1, 20, 100, 400, 801.2]
        states = {t: first(t) for t in times}
        for t in reversed(times):
            self.assertEqual(second(t), states[t])
        self.assertGreater(math.hypot(first(80).north_m - other(80).north_m,
                                      first(80).east_m - other(80).east_m), 1)

    def test_analytic_pva_matches_actual_motion(self):
        route = RandomRoute(43)
        dt = 1e-4
        for speed in (0.5, 3.0, 6.0, 10.0, 100/9):
            for t in (0.2, 3.5, 8, 19, 22, 26, 31.5, 40, 61.2, 97, 300, 957):
                before, state, after = (route(t + d, speed) for d in (-dt, 0, dt))
                for p, v, a in (("north_m", "vn_mps", "an_mps2"), ("east_m", "ve_mps", "ae_mps2")):
                    self.assertAlmostEqual((getattr(after, p) - getattr(before, p)) / (2 * dt),
                                           getattr(state, v), delta=2e-7)
                    self.assertAlmostEqual((getattr(after, v) - getattr(before, v)) / (2 * dt),
                                           getattr(state, a), delta=2e-7)

    def test_all_schedule_boundaries_are_continuous(self):
        route = RandomRoute(17)
        route(1200)
        for boundary in route._starts[1:]:
            before, after = route(boundary - 1e-7, 10), route(boundary + 1e-7, 10)
            for name in ("north_m", "east_m", "vn_mps", "ve_mps", "an_mps2", "ae_mps2"):
                self.assertAlmostEqual(getattr(before, name), getattr(after, name), delta=3e-6)
            difference = math.atan2(math.sin(after.heading_rad - before.heading_rad),
                                    math.cos(after.heading_rad - before.heading_rad))
            self.assertLess(abs(difference), 1e-6)

    def test_stops_hold_position_heading_and_resume_in_either_gear(self):
        route = RandomRoute(17)
        route(300)
        stops = [s for s in route._segments if s.label == "POSTOJ"]
        self.assertGreater(len(stops), 2)
        self.assertLess(stops[0].start, 28)
        for segment in stops:
            state = route(segment.start)
            self.assertEqual(route(segment.start + segment.duration / 2), state)
            self.assertEqual((state.vn_mps, state.ve_mps, state.an_mps2, state.ae_mps2), (0, 0, 0, 0))
            moving = route(segment.start + segment.duration + 0.1)
            self.assertGreater(abs(moving.vn_mps * math.cos(state.heading_rad) +
                               moving.ve_mps * math.sin(state.heading_rad)), 0)

    def test_speed_extent_and_heading_rate_remain_bounded(self):
        for seed in range(8):
            route = RandomRoute(seed)
            for speed in (3, 6, 100/9):
                previous = route(0, speed)
                for index in range(1, 3601):
                    state = route(index * 0.1, speed)
                    self.assertLessEqual(math.hypot(state.vn_mps, state.ve_mps), speed + 1e-12)
                    self.assertTrue(-66 <= state.north_m <= 70)
                    self.assertTrue(0 <= state.east_m <= 136)
                    delta = math.atan2(math.sin(state.heading_rad - previous.heading_rad),
                                       math.cos(state.heading_rad - previous.heading_rad))
                    self.assertLess(abs(delta / 0.1), speed * 0.05)
                    # Leave acceleration reserve for the follower at 40 km/h.
                    self.assertLess(math.hypot(state.an_mps2, state.ae_mps2), 3.0)
                    if math.hypot(state.vn_mps, state.ve_mps) > 1e-8:
                        # Velocity follows the body axis in either gear.
                        self.assertAlmostEqual(abs(state.vn_mps * math.cos(state.heading_rad) +
                                           state.ve_mps * math.sin(state.heading_rad)),
                                           math.hypot(state.vn_mps, state.ve_mps), places=10)
                    previous = state

    def test_deviations_turn_both_ways_and_circuits_do_not_repeat(self):
        route = RandomRoute(17)
        rates = []
        previous = route(0)
        for index in range(1, 3601):
            state = route(index * 0.1)
            rates.append(math.atan2(math.sin(state.heading_rad - previous.heading_rad),
                                    math.cos(state.heading_rad - previous.heading_rad)) / 0.1)
            previous = state
        self.assertLess(min(rates), -0.01)
        self.assertGreater(max(rates), 0.1)
        first, second = route.geometry(1), route.geometry(1 + 2 * math.pi)
        self.assertGreater(math.hypot(first[0] - second[0], first[1] - second[1]), 0.5)
        durations = {round(s.duration, 4) for s in route._segments if s.label == "MANEWRY"}
        self.assertGreater(len(durations), 5)
        self.assertIn("WOLNA_JAZDA", {s.label for s in route._segments})

    def test_invalid_inputs(self):
        route = RandomRoute()
        for seed in (True, 1.5, "17", None):
            with self.assertRaises(ValueError):
                RandomRoute(seed)
        for t in (-1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                route(t)
            with self.assertRaises(ValueError):
                route.phase(t)
        for speed in (0, -1, 11.12, math.inf, math.nan):
            with self.assertRaises(ValueError):
                route(0, speed)

    def test_reverse_occurs_after_stop_without_body_heading_flip(self):
        route = RandomRoute(17)
        signed = []
        for i in range(601):
            state = route(i/10, 100/9)
            signed.append(state.vn_mps*math.cos(state.heading_rad)+state.ve_mps*math.sin(state.heading_rad))
        self.assertGreater(max(signed), 10)
        self.assertLess(min(signed), -9)
        first_reverse = next(i for i,v in enumerate(signed) if v < -.01)
        self.assertLess(first_reverse/10, 35)
        self.assertTrue(any(abs(v) < 1e-8 for v in signed[150:first_reverse]))


if __name__ == "__main__":
    unittest.main()
