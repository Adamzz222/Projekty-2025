"""Contract and freshness tests; no flight controller or third-party packages."""

from dataclasses import FrozenInstanceError
import math
import unittest

from gepard_follow.target import TargetBuffer


NOW = 20_000_000_000


def packet(**changes):
    value = {
        "schema_version": 1,
        "session": "sim-session-1",
        "seq": 0,
        "target_id": "car-1",
        "capture_mono_ns": NOW,
        "lat_deg": 52.0,
        "lon_deg": 21.0,
        "alt_msl_m": 120.0,
        "velocity_ned_mps": [3.0, 4.0, 0.0],
    }
    value.update(changes)
    return value


class TargetBufferTests(unittest.TestCase):
    def setUp(self):
        self.buffer = TargetBuffer("car-1")

    def test_valid_observation_preserves_axes_datum_and_capture_time(self):
        observation = self.buffer.accept(packet(
            acceleration_ned_mps=[0.5, -0.25, 0.0],
            heading_rad=math.pi / 2,
            position_covariance_m2=[1.0, 2.0, 3.0]), NOW + 100_000_000)
        self.assertEqual(observation.capture_mono_ns, NOW)
        self.assertEqual(observation.received_mono_ns, NOW + 100_000_000)
        self.assertEqual(observation.velocity_ned_mps, (3.0, 4.0, 0.0))
        self.assertEqual(observation.acceleration_ned_mps, (0.5, -0.25, 0.0))
        self.assertEqual(observation.alt_msl_m, 120.0)
        self.assertEqual(observation.position_covariance_m2, (1.0, 2.0, 3.0))
        self.assertIs(self.buffer.latest(NOW + 200_000_000), observation)

    def test_observation_is_immutable_and_detached_from_packet(self):
        raw = packet()
        observation = self.buffer.accept(raw, NOW)
        raw["velocity_ned_mps"][0] = 999.0
        self.assertEqual(observation.velocity_ned_mps[0], 3.0)
        with self.assertRaises(FrozenInstanceError):
            observation.seq = 1

    def test_expiration_uses_capture_not_receipt(self):
        self.buffer.accept(packet(), NOW + 299_000_000)
        self.assertIsNotNone(self.buffer.latest(NOW + 300_000_000))
        self.assertIsNone(self.buffer.latest(NOW + 300_000_001))
        self.assertIsNone(self.buffer.latest(NOW + 1_000_000_000))

    def test_replay_cannot_refresh_receipt_or_freshness(self):
        observation = self.buffer.accept(packet(), NOW)
        with self.assertRaisesRegex(ValueError, "seq"):
            self.buffer.accept(packet(), NOW + 200_000_000)
        self.assertEqual(observation.received_mono_ns, NOW)
        self.assertIsNone(self.buffer.latest(NOW + 300_000_001))

    def test_new_sequence_with_same_capture_does_not_refresh_age(self):
        self.buffer.accept(packet(), NOW)
        self.buffer.accept(packet(seq=1), NOW + 200_000_000)
        self.assertIsNone(self.buffer.latest(NOW + 300_000_001))

    def test_sequence_and_capture_must_not_go_backwards(self):
        self.buffer.accept(packet(seq=10), NOW)
        for raw in (packet(seq=9), packet(seq=11, capture_mono_ns=NOW - 1)):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                self.buffer.accept(raw, NOW + 1)
        accepted = self.buffer.accept(packet(seq=11, capture_mono_ns=NOW + 1), NOW + 1)
        self.assertEqual(accepted.seq, 11)

    def test_session_lock_survives_expiration_until_explicit_reset(self):
        self.buffer.accept(packet(), NOW)
        later = NOW + 1_000_000_000
        self.assertIsNone(self.buffer.latest(later))
        restarted = packet(session="restart", capture_mono_ns=later)
        with self.assertRaisesRegex(ValueError, "session"):
            self.buffer.accept(restarted, later)
        self.buffer.reset()
        self.assertIsNone(self.buffer.latest(later))
        self.assertEqual(self.buffer.accept(restarted, later).session, "restart")

    def test_selected_target_never_changes_even_after_reset(self):
        self.buffer.accept(packet(), NOW)
        for reset in (False, True):
            if reset:
                self.buffer.reset()
            with self.assertRaisesRegex(ValueError, "target_id"):
                self.buffer.accept(packet(target_id="car-2", seq=1), NOW)

    def test_invalid_packet_does_not_consume_sequence_or_change_lock(self):
        with self.assertRaises(ValueError):
            self.buffer.accept(packet(session="bad", lat_deg=float("nan")), NOW)
        first = self.buffer.accept(packet(), NOW)
        with self.assertRaises(ValueError):
            self.buffer.accept(packet(seq=1, velocity_ned_mps=[50, 0, 0]), NOW + 1)
        self.assertIs(self.buffer.latest(NOW + 1), first)
        self.assertEqual(self.buffer.accept(packet(seq=1), NOW + 1).seq, 1)

    def test_expired_and_future_packets_are_rejected_at_boundaries(self):
        with self.assertRaises(ValueError):
            self.buffer.accept(packet(capture_mono_ns=NOW - 300_000_001), NOW)
        with self.assertRaises(ValueError):
            self.buffer.accept(packet(capture_mono_ns=NOW + 50_000_001), NOW)
        target = self.buffer.accept(packet(capture_mono_ns=NOW + 50_000_000), NOW)
        self.assertIs(self.buffer.latest(NOW), target)

    def test_nonfinite_and_bool_numeric_fields_are_rejected(self):
        for field in ("lat_deg", "lon_deg", "alt_msl_m", "heading_rad"):
            for value in (float("nan"), float("inf"), -float("inf"), True, "1"):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    self.buffer.accept(packet(**{field: value}), NOW)
        for field in ("velocity_ned_mps", "acceleration_ned_mps", "position_covariance_m2"):
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.buffer.accept(packet(**{field: [0, float("nan"), 0]}), NOW)

    def test_schema_sequence_and_clock_require_nonnegative_real_integers(self):
        for field in ("schema_version", "seq", "capture_mono_ns"):
            for value in (True, 1.0, -1, "1", None):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    self.buffer.accept(packet(**{field: value}), NOW)
        for value in (True, -1, 2.0):
            with self.subTest(now=value), self.assertRaises(ValueError):
                self.buffer.accept(packet(), value)
        with self.assertRaises(ValueError):
            self.buffer.accept(packet(schema_version=2), NOW)

    def test_position_bounds_and_vector_magnitudes(self):
        invalid = (
            {"lat_deg": 90.001}, {"lon_deg": -180.001}, {"alt_msl_m": -10000.1},
            {"velocity_ned_mps": [30, 30, 0]},
            {"acceleration_ned_mps": [20, 20, 20]},
            {"position_covariance_m2": [0, -0.01, 0]},
        )
        for changes in invalid:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.buffer.accept(packet(**changes), NOW)
        accepted = self.buffer.accept(packet(
            lat_deg=90, lon_deg=-180, alt_msl_m=-10000,
            velocity_ned_mps=[40, 0, 0], acceleration_ned_mps=[0, 0, 30]), NOW)
        self.assertEqual(accepted.velocity_ned_mps, (40.0, 0.0, 0.0))

    def test_vector_lengths_missing_velocity_and_identifiers(self):
        for field in ("velocity_ned_mps", "acceleration_ned_mps", "position_covariance_m2"):
            for value in ([], [1, 2], [1, 2, 3, 4], "123"):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    self.buffer.accept(packet(**{field: value}), NOW)
        raw = packet()
        del raw["velocity_ned_mps"]
        with self.assertRaises(ValueError):
            self.buffer.accept(raw, NOW)
        for field in ("session", "target_id"):
            for value in ("", "  ", 1, None):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    self.buffer.accept(packet(**{field: value}), NOW)
        with self.assertRaises(ValueError):
            self.buffer.accept([], NOW)

    def test_receiver_clock_regression_fails_closed(self):
        self.buffer.accept(packet(), NOW + 100)
        self.assertIsNone(self.buffer.latest(NOW + 99))
        with self.assertRaisesRegex(ValueError, "receiver"):
            self.buffer.accept(packet(seq=1), NOW + 99)

    def test_invalid_config_is_rejected(self):
        invalid = (
            {"max_age_s": 0}, {"max_age_s": -1}, {"max_age_s": 1e-12},
            {"max_age_s": 1e308}, {"max_future_skew_s": -1},
            {"max_speed_mps": float("nan")}, {"max_acceleration_mps2": True},
            {"max_altitude_abs_m": 0}, {"target_id": ""},
        )
        for changes in invalid:
            options = {"target_id": "car-1"}
            options.update(changes)
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                TargetBuffer(**options)


if __name__ == "__main__":
    unittest.main()
