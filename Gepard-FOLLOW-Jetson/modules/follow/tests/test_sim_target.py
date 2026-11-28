"""Synthetic trajectory and timestamp tests; no live network or aircraft."""

import importlib.util
import json
import math
from pathlib import Path
import sys
import unittest

from gepard_follow.target import TargetBuffer


_path = Path(__file__).resolve().parents[1] / "tools" / "sim_target.py"
_spec = importlib.util.spec_from_file_location("follow_sim_target", _path)
sim = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = sim
_spec.loader.exec_module(sim)


class SyntheticTargetTests(unittest.TestCase):
    def test_stationary_and_constant_profiles(self):
        stationary = sim.state_at(12.0, "stationary", 3)
        self.assertEqual((stationary.north_m, stationary.east_m, stationary.vn_mps), (0, 0, 0))
        moving = sim.state_at(12.0, "constant", 3)
        self.assertEqual((moving.north_m, moving.east_m, moving.vn_mps, moving.ve_mps), (36, 0, 3, 0))

    def test_braking_stops_at_analytical_distance_without_reversing(self):
        during = sim.state_at(5.5, "brake", 3)
        self.assertAlmostEqual(during.north_m, 16.125)
        self.assertEqual((during.vn_mps, during.an_mps2), (1.5, -3))
        for t in (6, 10, 100):
            state = sim.state_at(t, "brake", 3)
            self.assertAlmostEqual(state.north_m, 16.5)
            self.assertEqual((state.vn_mps, state.an_mps2), (0, 0))

    def test_acceleration_ramps_from_rest_then_holds_requested_speed(self):
        initial = sim.state_at(0, "accelerate", 3)
        self.assertEqual((initial.north_m, initial.vn_mps, initial.an_mps2), (0, 0, 2))
        ramp = sim.state_at(1, "accelerate", 3)
        self.assertEqual((ramp.north_m, ramp.vn_mps, ramp.an_mps2), (1, 2, 2))
        cruise = sim.state_at(2, "accelerate", 3)
        self.assertEqual((cruise.north_m, cruise.vn_mps, cruise.an_mps2), (3.75, 3, 0))
        self.assertEqual((cruise.east_m, cruise.ve_mps, cruise.ae_mps2, cruise.heading_rad),
                         (0, 0, 0, 0))

    def test_hard_brake_ramps_cruises_and_stops_at_analytical_distance(self):
        speed = 10.0
        onset = sim.hard_brake_event_s(speed)
        self.assertEqual(onset, 13.0)
        for t in (0, 2.5, 5, 12.9):
            self.assertEqual(sim.state_at(t, "hard_brake", speed),
                             sim.state_at(t, "accelerate", speed))
        brake = sim.state_at(onset + 0.5, "hard_brake", speed)
        self.assertEqual((brake.north_m, brake.vn_mps, brake.an_mps2), (109.25, 7, -6))
        expected_distance = speed * speed / (2 * 2) + speed * 8 + speed * speed / (2 * 6)
        for t in (onset + speed / 6, onset + speed / 6 + 10, 100):
            stopped = sim.state_at(t, "hard_brake", speed)
            self.assertAlmostEqual(stopped.north_m, expected_distance)
            self.assertEqual((stopped.vn_mps, stopped.an_mps2, stopped.heading_rad), (0, 0, 0))
        self.assertFalse(brake.drop)

    def test_hard_brake_onset_validates_speed_and_includes_full_cruise(self):
        self.assertEqual(sim.hard_brake_event_s(0), 8)
        self.assertEqual(sim.hard_brake_event_s(3), 9.5)
        self.assertEqual(sim.hard_brake_event_s(20), 18)
        for speed in (-1, True, "3", float("nan"), float("inf")):
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                sim.hard_brake_event_s(speed)

    def test_turn_headings_and_endpoints(self):
        radius = 3 / sim.TURN_RATE_RADPS
        ninety = sim.state_at(8, "turn90", 3)
        self.assertAlmostEqual(ninety.north_m, 15 + radius)
        self.assertAlmostEqual(ninety.east_m, radius)
        self.assertAlmostEqual(ninety.vn_mps, 0)
        self.assertAlmostEqual(ninety.ve_mps, 3)
        self.assertAlmostEqual(ninety.heading_rad, math.pi / 2)
        after = sim.state_at(10, "turn90", 3)
        self.assertAlmostEqual(after.east_m, radius + 6)
        uturn = sim.state_at(11, "uturn", 3)
        self.assertAlmostEqual(uturn.north_m, 15)
        self.assertAlmostEqual(uturn.east_m, 2 * radius)
        self.assertAlmostEqual(uturn.vn_mps, -3)
        self.assertAlmostEqual(uturn.ve_mps, 0)
        self.assertAlmostEqual(uturn.heading_rad, math.pi)
        self.assertAlmostEqual(sim.state_at(13, "uturn", 3).north_m, 9)

    def test_position_and_velocity_are_continuous_at_transitions(self):
        epsilon = 1e-7
        for scenario, times in (("brake", (5, 6)), ("accelerate", (1.5,)),
                                ("hard_brake", (1.5, 9.5, 10)),
                                ("turn90", (5, 8)), ("uturn", (5, 11))):
            for t in times:
                left = sim.state_at(t - epsilon, scenario, 3)
                right = sim.state_at(t + epsilon, scenario, 3)
                for field in ("north_m", "east_m", "vn_mps", "ve_mps"):
                    with self.subTest(scenario=scenario, t=t, field=field):
                        self.assertAlmostEqual(getattr(left, field), getattr(right, field), delta=1e-5)

    def test_derivatives_match_velocity_and_acceleration(self):
        epsilon = 1e-4
        for scenario, t in (("constant", 2), ("brake", 5.4), ("accelerate", 0.75),
                            ("accelerate", 2), ("hard_brake", 0.75), ("hard_brake", 5),
                            ("hard_brake", 9.75), ("hard_brake", 11),
                            ("turn90", 6.5), ("uturn", 9), ("uturn", 12)):
            center = sim.state_at(t, scenario, 3)
            before = sim.state_at(t - epsilon, scenario, 3)
            after = sim.state_at(t + epsilon, scenario, 3)
            for state_field, derivative in (("north_m", "vn_mps"), ("east_m", "ve_mps"),
                                             ("vn_mps", "an_mps2"), ("ve_mps", "ae_mps2")):
                calculated = (getattr(after, state_field) - getattr(before, state_field)) / (2 * epsilon)
                with self.subTest(scenario=scenario, derivative=derivative):
                    self.assertAlmostEqual(calculated, getattr(center, derivative), delta=1e-7)

    def test_loss_intervals_only_drop_observations(self):
        for scenario, end in (("loss100", 5.1), ("loss500", 5.5)):
            self.assertFalse(sim.state_at(4.999, scenario).drop)
            self.assertTrue(sim.state_at(5, scenario).drop)
            self.assertTrue(sim.state_at(end - 0.0001, scenario).drop)
            recovered = sim.state_at(end, scenario)
            self.assertFalse(recovered.drop)
            self.assertAlmostEqual(recovered.north_m, end * 3)
        self.assertFalse(sim.state_at(4.9, "disappear").drop)
        self.assertTrue(sim.state_at(5, "disappear").drop)
        self.assertTrue(sim.state_at(100, "disappear").drop)

    def test_zero_speed_and_invalid_inputs(self):
        for scenario in sim.SCENARIOS:
            state = sim.state_at(8, scenario, 0)
            self.assertEqual((state.north_m, state.east_m, state.vn_mps, state.ve_mps), (0, 0, 0, 0))
        for args in ((-1, "constant", 3), (1, "unknown", 3), (1, "constant", -3),
                     (float("nan"), "constant", 3), (1, "constant", float("inf"))):
            with self.subTest(args=args), self.assertRaises(ValueError):
                sim.state_at(*args)

    def test_packet_matches_v1_contract_and_preserves_capture(self):
        capture = 20_000_000_000
        state = sim.state_at(6.5, "turn90")
        raw = sim.sample_packet(state, session="test-run", seq=7, capture_mono_ns=capture)
        parsed = json.loads(json.dumps(raw, allow_nan=False))
        target = TargetBuffer("car-1").accept(parsed, capture + 100_000_000)
        self.assertEqual(target.capture_mono_ns, capture)
        self.assertEqual(target.seq, 7)
        self.assertEqual(target.velocity_ned_mps, (state.vn_mps, state.ve_mps, 0))
        self.assertEqual(target.alt_msl_m, 200)
        self.assertGreater(target.lat_deg, 50)
        self.assertGreater(target.lon_deg, 19)
        recovered_north = math.radians(target.lat_deg - 50) * sim.EARTH_RADIUS_M
        recovered_east = math.radians(target.lon_deg - 19) * sim.EARTH_RADIUS_M * math.cos(math.radians(50))
        self.assertAlmostEqual(recovered_north, state.north_m, places=7)
        self.assertAlmostEqual(recovered_east, state.east_m, places=7)

    def test_custom_origin_and_target(self):
        raw = sim.sample_packet(sim.state_at(0, "stationary"), session="test", seq=0,
                                capture_mono_ns=1, target_id="car-B", lat=-30, lon=110, alt=-5)
        self.assertEqual((raw["lat_deg"], raw["lon_deg"], raw["alt_msl_m"]), (-30, 110, -5))
        self.assertEqual(raw["target_id"], "car-B")

    def test_delay_holds_actual_old_samples_without_retimestamping(self):
        capture = 20_000_000_000
        first = sim.sample_packet(sim.state_at(0, "delayed"), session="test", seq=0, capture_mono_ns=capture)
        second = sim.sample_packet(sim.state_at(0.05, "delayed"), session="test", seq=1,
                                  capture_mono_ns=capture + 50_000_000)
        queue = sim.PacketDelayQueue()
        queue.push(first)
        queue.push(second)
        self.assertEqual(queue.pop_due(capture + 299_999_999), [])
        released = queue.pop_due(capture + 310_000_000)
        self.assertEqual(released, [first])
        self.assertEqual(released[0]["capture_mono_ns"], capture)
        with self.assertRaisesRegex(ValueError, "expired"):
            TargetBuffer("car-1").accept(released[0], capture + 310_000_000)
        self.assertEqual(queue.pop_due(capture + 350_000_000), [second])
        self.assertIsNone(queue.next_due_ns)

    def test_invalid_packet_origin_and_delay_are_rejected(self):
        for changes in ({"lat": 90}, {"lon": 181}, {"alt": float("nan")},
                        {"capture_mono_ns": True}, {"session": ""}):
            options = dict(session="test", seq=0, capture_mono_ns=1)
            options.update(changes)
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                sim.sample_packet(sim.state_at(0, "constant"), **options)
        with self.assertRaises(ValueError):
            sim.PacketDelayQueue(-0.1)


if __name__ == "__main__":
    unittest.main()
