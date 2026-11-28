"""Terminal centring: measured geometry, dwell gates and FC-confirmed landing."""

import math
from types import SimpleNamespace
import unittest

from gepard_landing.rtl_policy import BRAKE, LAND, RTL, ModeRequest, RtlPolicyConfig
from gepard_landing.terminal import CenteringLandingPolicy, GUIDED, TerminalConfig


NOW = 10_000_000_000


class TerminalPolicyTests(unittest.TestCase):
    def setUp(self):
        self.policy = CenteringLandingPolicy(RtlPolicyConfig(enabled=True), TerminalConfig(enabled=True))
        self.time = 0.0
        self.fc_boot_offset = 0

    def tick(self, seconds=None, *, mode=GUIDED, height=1.5, xy=(0., 0.),
             velocity=(0., 0., 0.), roll=0., pitch=0., yaw=0., rates=(0., 0., 0.),
             bounds=(.4, .4, .6, .6), publish=True, armed=True, fc_fresh=True,
             heartbeat_ns=None, attitude_age=0., position_age=0., landed_age=0.,
             landed_state=2, parameters_ready=True, target_override=None, sample_time_ns=None,
             fc_boot_ms="automatic"):
        if seconds is None:
            seconds = self.time + .05
        self.time = seconds
        now = NOW + round(seconds * 1e9)
        status = SimpleNamespace(
            attitude=SimpleNamespace(roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw,
                                     angular_velocity_body_rps=rates),
            attitude_ns=now - round(attitude_age * 1e9),
            attitude_boot_ms=(self.fc_boot_offset + round(seconds * 1000)) % 2**32 if fc_boot_ms == "automatic" else fc_boot_ms,
            position=SimpleNamespace(velocity_ned_mps=velocity),
            position_ns=now - round(position_age * 1e9),
            landed_state=landed_state, landed_state_ns=now - round(landed_age * 1e9))
        target = SimpleNamespace(capture_mono_ns=now, position_body_m=(*xy, height - .15),
                                 image_bounds_norm=bounds, sample_time_ns=sample_time_ns) if publish else None
        if target_override is not None:
            target = target_override
        return self.policy.update(now, fc_fresh=fc_fresh, heartbeat_ns=now if heartbeat_ns is None else heartbeat_ns,
            armed=armed, mode=mode, parameters_ready=parameters_ready,
            published_capture_ns=now if publish else None, target=target, status=status)

    def align(self, height=1.5):
        self.assertEqual(self.tick(0, mode=RTL, height=3), ModeRequest(LAND, (RTL,)))
        self.assertEqual(self.tick(.1, mode=LAND, height=height), ModeRequest(GUIDED, (LAND,)))
        # Consecutive observations must be kinematically consistent; allow
        # the filter to settle after the deliberately fast test setup drop.
        self.tick(.2, mode=GUIDED, height=height)
        self.assertEqual(self.policy.state, "ALIGN")
        for _ in range(140):
            self.tick(height=height)

    def descend(self):
        self.align()
        self.assertEqual(self.policy.state, "DESCEND")

    def commit(self):
        self.descend()
        height = 1.5
        while height > .79:
            height = max(.79, height - .0125)
            request = self.tick(height=height, velocity=(0., 0., .25))
            if self.policy.state == "COMMIT_REQUESTED":
                self.assertEqual(request, ModeRequest(LAND, (GUIDED,)))
                break
        self.assertEqual(self.policy.state, "COMMIT_REQUESTED")
        self.tick(mode=LAND, height=height, velocity=(0., 0., .25))
        self.assertEqual(self.policy.state, "COMMIT")

    def test_config_rejects_nonfinite_unsafe_or_incoherent_values(self):
        for change in ({"enabled": 1}, {"entry_height_m": float("nan")}, {"descent_speed_mps": .6},
                       {"stable_duration_s": .1}, {"center_tolerance_norm": True},
                       {"telemetry_timeout_s": 1}, {"entry_height_m": 1.5},
                       {"max_horizontal_speed_mps": 1.5001},
                       {"commit_loss_timeout_s": 5.0001},
                       {"commit_loss_timeout_s": 4, "commit_max_duration_s": 3}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                TerminalConfig(**change)
        with self.assertRaises(ValueError):
            CenteringLandingPolicy(terminal=TerminalConfig(enabled=True))

    def test_disabled_preserves_existing_rtl_policy_without_terminal_telemetry(self):
        policy = CenteringLandingPolicy(RtlPolicyConfig(enabled=True))
        self.assertEqual(policy.update(NOW, fc_fresh=True, heartbeat_ns=NOW, armed=True,
            mode=RTL, parameters_ready=True, published_capture_ns=NOW), ModeRequest(LAND, (RTL,)))
        self.assertIsNone(policy.velocity_ned_mps)

    def test_absent_marker_leaves_ordinary_rtl_untouched(self):
        for seconds in (0, 10, 100):
            self.assertIsNone(self.tick(seconds, mode=RTL, publish=False, attitude_age=10))
            self.assertEqual(self.policy.state, "SEARCHING")
        self.assertIsNone(self.policy.velocity_ned_mps)

    def test_first_acquisition_still_requires_central_full_marker(self):
        self.tick(0, mode=RTL, publish=False)
        self.assertFalse(self.policy.can_publish(armed=True, mode=RTL, image_bounds_norm=(.1, .3, .3, .5)))
        self.assertTrue(self.policy.can_publish(armed=True, mode=RTL, image_bounds_norm=(.3, .3, .7, .7)))

    def test_guided_requires_new_heartbeat_and_no_velocity_before_confirmation(self):
        self.tick(0, mode=RTL)
        self.assertEqual(self.tick(.1, mode=LAND), ModeRequest(GUIDED, (LAND,)))
        self.assertEqual(self.policy.state, "ALIGN_REQUESTED")
        self.tick(.2, heartbeat_ns=NOW + 100_000_000)
        self.assertEqual(self.policy.state, "ALIGN_REQUESTED")
        self.assertIsNone(self.policy.velocity_ned_mps)
        self.tick(.3)
        self.assertEqual(self.policy.state, "ALIGN")
        self.assertIsNotNone(self.policy.velocity_ned_mps)

    def test_camera_offset_and_yaw_rotation_feed_measured_ned_geometry(self):
        self.tick(0, mode=RTL, xy=(.2, .1), height=2, yaw=math.pi / 2)
        self.assertAlmostEqual(self.policy.relative_ned_m[0], -.1)
        self.assertAlmostEqual(self.policy.relative_ned_m[1], .2)
        self.assertAlmostEqual(self.policy.height_m, 2)
        self.assertAlmostEqual(self.policy.camera_down_m, 1.85)

    def test_all_alignment_gates_and_complete_continuous_dwell_are_required(self):
        self.tick(0, mode=RTL)
        self.tick(.1, mode=LAND)
        self.tick(.2)
        for _ in range(38):
            self.tick()
        self.assertEqual(self.policy.state, "ALIGN")
        self.tick(roll=math.radians(5))
        self.assertEqual(self.policy.stable_for_s, 0)
        self.assertFalse(self.policy.stability_gates["attitude"])
        for _ in range(40):
            self.tick()
        self.assertEqual(self.policy.state, "ALIGN")
        self.tick()
        self.assertEqual(self.policy.state, "DESCEND")
        self.assertGreaterEqual(self.policy.stable_for_s, 2)
        self.assertEqual(self.policy.velocity_ned_mps[2], .25)

    def test_image_centre_and_angular_rates_each_block_descent(self):
        for options, gate in (({"bounds": (.55, .4, .75, .6)}, "center"),
                              ({"rates": (0., 0., math.radians(4))}, "rates")):
            with self.subTest(gate=gate):
                self.setUp()
                self.tick(0, mode=RTL)
                self.tick(.1, mode=LAND)
                self.tick(.2, **options)
                for _ in range(65):
                    self.tick(**options)
                self.assertEqual(self.policy.state, "ALIGN")
                self.assertFalse(self.policy.stability_gates[gate])
                self.assertLessEqual(self.policy.velocity_ned_mps[2], 0)

    def test_initial_height_adjustment_requires_stable_horizontal_gates(self):
        self.tick(0, mode=RTL, height=1.8, bounds=(.55, .4, .75, .6))
        self.tick(.1, mode=LAND, height=1.8, bounds=(.55, .4, .75, .6))
        self.tick(.2, height=1.8, bounds=(.55, .4, .75, .6))
        self.assertEqual(self.policy.state, "ALIGN")
        self.assertEqual(self.policy.velocity_ned_mps[2], 0)
        self.tick(height=1.8)
        self.assertGreater(self.policy.velocity_ned_mps[2], 0)
        self.assertFalse(self.policy.stable_alignment)

    def test_gate_loss_during_descent_freezes_current_height_and_restarts_dwell(self):
        self.descend()
        self.tick(height=1.1, roll=math.radians(5))
        self.assertEqual(self.policy.state, "ALIGN")
        # Body attitude makes the measured height slightly different from 1.1.
        self.assertAlmostEqual(self.policy.alignment_height_m, self.policy.height_m)
        self.assertLess(self.policy.alignment_height_m, 1.2)
        self.assertEqual(self.policy.velocity_ned_mps[2], 0)
        self.assertEqual(self.policy.stable_for_s, 0)

    def test_xy_velocity_uses_moving_platform_estimate_and_acceleration_limit(self):
        self.tick(0, mode=RTL, velocity=(1., 0., 0.))
        self.tick(.1, mode=LAND, velocity=(1., 0., 0.))
        self.tick(.2, velocity=(1., 0., 0.))
        self.assertAlmostEqual(self.policy.platform_velocity_ned_mps[0], 1)
        self.assertAlmostEqual(self.policy.velocity_ned_mps[0], 1)
        old = self.policy.velocity_ned_mps
        self.tick(velocity=(1., 0., 0.), xy=(.5, .5))
        new = self.policy.velocity_ned_mps
        self.assertLessEqual(math.hypot(new[0] - old[0], new[1] - old[1]), .4 * .05 + 1e-9)
        for _ in range(50):
            self.tick(velocity=(1., 0., 0.), xy=(.5, .5))
        self.assertLessEqual(math.hypot(*self.policy.velocity_ned_mps[:2]), 1.5 + 1e-9)

    def test_precommit_image_loss_latches_brake_and_returning_image_cannot_erase_gap(self):
        self.descend()
        request = self.tick(self.time + .500000001)
        self.assertEqual(request, ModeRequest(BRAKE, (GUIDED,)))
        self.assertEqual(self.policy.state, "HOLD_REQUESTED")
        self.assertIsNone(self.policy.velocity_ned_mps)
        self.tick(mode=BRAKE)
        self.assertEqual(self.policy.state, "HOLD")
        self.assertFalse(self.policy.can_publish(armed=True, mode=BRAKE, image_bounds_norm=(.3, .3, .7, .7)))

    def test_stale_image_stops_guided_commands_before_loss_latch(self):
        self.descend()
        self.tick(self.time + .3, publish=False)
        self.assertEqual(self.policy.state, "ALIGN")
        self.assertIsNone(self.policy.velocity_ned_mps)
        self.assertEqual(self.policy.stable_for_s, 0)
        self.tick()
        self.assertEqual(self.policy.state, "ALIGN")
        self.assertEqual(self.policy.velocity_ned_mps[2], 0)

    def test_stale_telemetry_each_aborts_and_invalid_landed_state_never_confirms(self):
        for options in ({"attitude_age": .251}, {"position_age": .251}, {"landed_age": .501}, {"landed_state": 0}):
            with self.subTest(options=options):
                self.setUp()
                self.descend()
                self.assertEqual(self.tick(**options), ModeRequest(BRAKE, (GUIDED,)))
                self.assertIsNone(self.policy.velocity_ned_mps)

    def test_mode_requests_retry_and_time_out_without_claiming_confirmation(self):
        self.tick(0, mode=RTL)
        self.tick(.1, mode=LAND)
        for i in range(1, 100):
            self.tick(.1 + i * .05, mode=LAND)
        self.assertEqual(self.policy.state, "ALIGN_REQUESTED")
        self.assertLessEqual(self.policy.attempts, 10)
        self.tick(5.1, mode=LAND)
        self.assertEqual(self.policy.state, "ERROR")
        self.assertIsNone(self.policy.velocity_ned_mps)

    def test_operator_mode_change_overrides_and_fresh_disarm_resets(self):
        self.descend()
        self.tick(mode=5)
        self.assertEqual(self.policy.state, "OVERRIDDEN")
        self.assertIsNone(self.policy.velocity_ned_mps)
        self.tick(mode=GUIDED)
        self.assertEqual(self.policy.state, "OVERRIDDEN")
        self.tick(armed=False, fc_fresh=False)
        self.assertEqual(self.policy.state, "OVERRIDDEN")
        self.tick(armed=False)
        self.assertEqual(self.policy.state, "IDLE")
        self.assertIsNone(self.policy.relative_ned_m)

    def test_terminal_commit_continues_after_clipping_without_synthetic_targets(self):
        self.commit()
        last = self.policy.last_capture_mono_ns
        self.tick(self.time + 1, mode=LAND, publish=False)
        self.assertEqual(self.policy.state, "COMMIT")
        self.assertEqual(self.policy.last_capture_mono_ns, last)
        self.assertIsNone(self.policy.velocity_ned_mps)
        self.assertTrue(self.policy.can_publish(armed=True, mode=LAND))
        self.tick(self.time + .1, mode=LAND, publish=False, landed_state=1)
        self.assertEqual(self.policy.state, "LANDED")
        self.assertFalse(self.policy.can_publish(armed=True, mode=LAND))

    def test_ground_confirmation_needs_prior_in_air_and_fresh_post_commit_message(self):
        self.commit()
        self.policy.observed_in_air = False
        self.tick(mode=LAND, publish=False, landed_state=1)
        self.assertEqual(self.policy.state, "COMMIT")
        self.tick(mode=LAND, publish=False, landed_state=2)
        self.tick(mode=LAND, publish=False, landed_state=1)
        self.assertEqual(self.policy.state, "LANDED")

    def test_commit_loss_and_duration_watchdogs_abort_instead_of_declaring_touchdown(self):
        self.commit()
        self.assertEqual(self.tick(self.time + 5.001, mode=LAND, publish=False), ModeRequest(BRAKE, (LAND,)))
        self.assertEqual(self.policy.state, "HOLD_REQUESTED")
        self.setUp()
        self.commit()
        start = self.time
        while self.time - start < 8.1:
            self.tick(mode=LAND, height=.79)
        self.assertEqual(self.policy.state, "HOLD_REQUESTED")
        self.assertIn("ground contact", self.policy.reason)

    def test_stale_heartbeat_withholds_velocity_and_cannot_confirm_guided(self):
        self.tick(0, mode=RTL)
        self.tick(.1, mode=LAND)
        self.tick(.2, fc_fresh=False)
        self.assertEqual(self.policy.state, "ALIGN_REQUESTED")
        self.assertIsNone(self.policy.velocity_ned_mps)
        self.tick(5.2, fc_fresh=False)
        self.assertEqual(self.policy.state, "ERROR")

    def test_slow_simulator_preserves_physical_commit_budget_until_fc_ground_confirmation(self):
        self.commit()
        capture = self.policy.last_capture_mono_ns
        boot = self.policy.last_visual_fc_boot_ms
        self.tick(self.time + 4, mode=LAND, publish=False, fc_boot_ms=boot+2000)
        self.assertEqual(self.policy.state, "COMMIT")
        self.assertEqual(self.policy.last_capture_mono_ns, capture)
        self.assertEqual(self.policy.last_visual_fc_boot_ms, boot)
        self.assertEqual(self.policy.commit_visual_age_s, 2.)
        self.tick(self.time + .1, mode=LAND, publish=False, fc_boot_ms=boot+2100, landed_state=1)
        self.assertEqual(self.policy.state, "LANDED")

    def test_commit_clock_wrap_and_expiry(self):
        self.fc_boot_offset = 2**32-10240
        self.commit()
        boot = self.policy.last_visual_fc_boot_ms
        self.assertGreater(boot, 2**32-1000)
        start = self.time
        self.tick(start+1, mode=LAND, publish=False)
        self.assertEqual(self.policy.state, "COMMIT")
        self.assertAlmostEqual(self.policy.commit_visual_age_s, 1.)
        self.assertEqual(self.tick(start+5.001, mode=LAND, publish=False), ModeRequest(BRAKE, (LAND,)))

    def test_contact_settling_waits_for_fc_ground_state_within_five_second_budget(self):
        self.commit()
        start = self.time
        capture = self.policy.last_capture_mono_ns
        self.tick(start+4.05, mode=LAND, publish=False, landed_state=4)
        self.assertEqual(self.policy.state, 'COMMIT')
        self.assertEqual(self.policy.last_capture_mono_ns, capture)
        self.tick(start+4.35, mode=LAND, publish=False, landed_state=1)
        self.assertEqual(self.policy.state, 'LANDED')

    def test_commit_still_has_host_deadline_when_fc_clock_moves_slowly(self):
        self.commit()
        boot = self.policy.last_visual_fc_boot_ms
        self.assertEqual(self.tick(self.time+8.001, mode=LAND, publish=False, fc_boot_ms=boot+100),
                         ModeRequest(BRAKE, (LAND,)))
        self.assertIn("ground contact", self.policy.reason)

    def test_commit_rejects_invalid_regressed_or_stale_fc_clock(self):
        for invalid in (None, True, -1, 2**32, "regressed", "stale"):
            with self.subTest(invalid=invalid):
                self.setUp()
                self.commit()
                boot = self.policy.last_visual_fc_boot_ms
                value = boot-1 if invalid == "regressed" else boot if invalid == "stale" else invalid
                self.assertEqual(self.tick(self.time+.3, mode=LAND, publish=False, fc_boot_ms=value,
                                           attitude_age=.3 if invalid == "stale" else 0),
                                 ModeRequest(BRAKE, (LAND,)))

    def test_sensor_clock_gives_identical_motion_estimate_at_different_simulation_rates(self):
        estimates = []
        for real_time_factor in (.5, 1., 2.):
            self.setUp()
            self.tick(0, mode=RTL, height=4, velocity=(.4, 0., 0.), sample_time_ns=0)
            for step in range(1, 31):
                sensor_seconds = step * .1
                self.tick(sensor_seconds / real_time_factor, mode=LAND, height=4,
                          velocity=(.4, 0., 0.), xy=(.6 * sensor_seconds, 0.),
                          sample_time_ns=round(sensor_seconds * 1e9))
            estimates.append(self.policy.platform_velocity_ned_mps)
            self.assertAlmostEqual(estimates[-1][0], 1. - .6 * (6 / 7) ** 30)
            self.assertEqual(self.policy.state, "TRACKING")
        for estimate in estimates[1:]:
            for actual, expected in zip(estimate, estimates[0]):
                self.assertAlmostEqual(actual, expected)

    def test_sensor_clock_fallback_matches_host_exposure_time(self):
        self.tick(0, mode=RTL, height=3, velocity=(.4, 0., 0.))
        self.tick(.1, mode=LAND, height=3, velocity=(.4, 0., 0.), xy=(.06, 0.))
        self.assertAlmostEqual(self.policy.platform_velocity_ned_mps[0], .4 + .6 / 7)

    def test_sensor_clock_cannot_regress_repeat_or_switch_domain(self):
        for invalid in (99, 100, True, -1, .5, None):
            with self.subTest(invalid=invalid):
                self.setUp()
                self.tick(0, mode=RTL, height=3, sample_time_ns=100)
                self.tick(.1, mode=LAND, height=3, xy=(.7, 0.), sample_time_ns=invalid)
                self.assertEqual(self.policy.relative_ned_m, (0., 0., 3.))
                self.assertEqual(self.policy._sample_time_ns, 100)
        self.setUp()
        self.tick(0, mode=RTL, height=3)
        self.tick(.1, mode=LAND, height=3, xy=(.7, 0.), sample_time_ns=200)
        self.assertEqual(self.policy.relative_ned_m, (0., 0., 3.))
        self.assertFalse(self.policy._uses_sample_clock)

    def test_sensor_time_never_replaces_host_freshness_or_loss_timeout(self):
        self.tick(0, mode=RTL, height=3, sample_time_ns=0)
        self.tick(.1, mode=LAND, height=3, sample_time_ns=10_000_000)
        # The sample clock advanced only 1 ms, but the camera was absent for
        # over half a real second. It must not erase the existing loss latch.
        request = self.tick(.600000001, mode=LAND, height=3, sample_time_ns=11_000_000)
        self.assertEqual(request, ModeRequest(BRAKE, (LAND,)))
        self.assertEqual(self.policy.state, "HOLD_REQUESTED")


if __name__ == "__main__":
    unittest.main()
