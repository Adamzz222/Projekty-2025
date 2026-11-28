"""RTL supervision boundaries: actual FC confirmation, loss latch and takeover."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from gepard_landing.bridge import (DEFAULT_PARAMETERS, LandingConfig, LandingPublisher,
                                   load_config, run, validate_parameters)
from gepard_landing.rtl_policy import (BRAKE, LAND, RTL, ModeRequest, RtlLandingPolicy,
                                      RtlPolicyConfig)
from test_landing_bridge import NOW, heartbeat, packet, publisher


def configured(**changes):
    return LandingConfig(expected_parameters={**DEFAULT_PARAMETERS, "PLND_STRICT": 0},
                         rtl_policy=RtlPolicyConfig(enabled=True), **changes)


class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.policy = RtlLandingPolicy(RtlPolicyConfig(enabled=True))

    def tick(self, seconds=0, **changes):
        now = NOW + round(seconds * 1e9)
        values = dict(fc_fresh=True, heartbeat_ns=now, armed=True, mode=RTL,
                      parameters_ready=True, published_capture_ns=None)
        values.update(changes)
        return self.policy.update(now, **values)

    def acquire(self):
        request = self.tick(published_capture_ns=NOW)
        self.assertEqual(request, ModeRequest(LAND, (RTL,)))
        self.assertTrue(self.policy.seen)
        self.assertEqual(self.policy.state, "LAND_REQUESTED")

    def confirm_land(self):
        self.acquire()
        self.tick(.1, mode=LAND)
        self.assertEqual(self.policy.state, "TRACKING")

    def test_never_seen_never_changes_mode_through_long_descent_and_disarm(self):
        for seconds in (0, 10, 100, 1000):
            self.assertIsNone(self.tick(seconds))
            self.assertFalse(self.policy.seen)
            self.assertEqual(self.policy.state, "SEARCHING")
        self.assertIsNone(self.tick(1001, armed=False))
        self.assertEqual(self.policy.state, "IDLE")

    def test_only_fresh_armed_rtl_activates_and_only_published_frame_acquires(self):
        for change in ({"fc_fresh": False}, {"armed": False}, {"mode": LAND},
                       {"mode": 4}, {"mode": BRAKE}):
            self.assertIsNone(self.tick(**change))
            self.assertEqual(self.policy.state, "IDLE")
        self.tick()
        for capture in (None, NOW + 1, NOW - 250_000_001, True):
            self.assertIsNone(self.tick(published_capture_ns=capture))
        self.assertEqual(self.policy.state, "SEARCHING")
        self.assertIsNone(self.tick(published_capture_ns=NOW, parameters_ready=False))
        self.acquire()

    def test_land_confirmation_requires_a_later_heartbeat_not_send_or_old_status(self):
        self.acquire()
        self.policy.record_request_result(True)
        self.tick(.1, mode=LAND, heartbeat_ns=NOW)
        self.assertEqual(self.policy.state, "LAND_REQUESTED")
        self.assertIsNone(self.policy.confirmed_mode)
        self.tick(.2, mode=LAND)
        self.assertEqual(self.policy.state, "TRACKING")
        self.assertEqual(self.policy.confirmed_mode, LAND)

    def test_loss_uses_capture_time_not_receipt_and_brake_requires_confirmation(self):
        self.tick(published_capture_ns=NOW - 200_000_000)
        self.tick(.1, mode=LAND)
        self.assertIsNone(self.tick(.3, mode=LAND))
        request = self.tick(.300000001, mode=LAND)
        self.assertEqual(request.mode, BRAKE)
        self.assertEqual(self.policy.state, "HOLD_REQUESTED")
        self.assertEqual(self.policy.confirmed_mode, LAND)
        self.tick(.4, mode=BRAKE)
        self.assertEqual(self.policy.state, "HOLD")
        self.assertEqual(self.policy.confirmed_mode, BRAKE)

    def test_hold_latches_despite_reappearance_until_fresh_disarm(self):
        self.confirm_land()
        self.tick(.6, mode=LAND)
        self.tick(.7, mode=BRAKE)
        for seconds in (1, 10, 100):
            self.assertIsNone(self.tick(seconds, mode=BRAKE,
                published_capture_ns=NOW + int(seconds * 1e9)))
            self.assertEqual(self.policy.state, "HOLD")
            self.assertFalse(self.policy.can_publish(armed=True, mode=BRAKE))
        self.tick(101, mode=BRAKE, armed=False, fc_fresh=False)
        self.assertEqual(self.policy.state, "HOLD")
        self.tick(102, mode=BRAKE, armed=False)
        self.assertEqual(self.policy.state, "IDLE")
        self.assertFalse(self.policy.seen)
        self.assertIsNone(self.policy.last_capture_mono_ns)
        self.tick(103)
        self.assertEqual(self.policy.state, "SEARCHING")

    def test_no_parameters_or_stale_fc_cannot_force_land_but_loss_hold_needs_no_params(self):
        self.confirm_land()
        self.assertIsNone(self.tick(.6, fc_fresh=False, mode=LAND))
        self.assertEqual(self.policy.state, "TRACKING")
        self.assertEqual(self.tick(.7, mode=LAND, parameters_ready=False).mode, BRAKE)

    def test_manual_takeover_is_latched_from_every_supervised_stage(self):
        for stage in ("SEARCHING", "LAND_REQUESTED", "TRACKING", "HOLD_REQUESTED", "HOLD"):
            with self.subTest(stage=stage):
                self.setUp()
                self.tick()
                if stage != "SEARCHING":
                    self.acquire()
                if stage in ("TRACKING", "HOLD_REQUESTED", "HOLD"):
                    self.tick(.1, mode=LAND)
                if stage in ("HOLD_REQUESTED", "HOLD"):
                    self.tick(.6, mode=LAND)
                if stage == "HOLD":
                    self.tick(.7, mode=BRAKE)
                self.assertIsNone(self.tick(1, mode=4))
                self.assertEqual(self.policy.state, "OVERRIDDEN")
                self.assertIsNone(self.tick(2, published_capture_ns=NOW + 2_000_000_000))
                self.assertEqual(self.policy.state, "OVERRIDDEN")
                self.assertFalse(self.policy.can_publish(armed=True, mode=RTL))

    def test_manual_rtl_after_confirmed_land_does_not_restart_cycle(self):
        self.confirm_land()
        self.assertIsNone(self.tick(.2))
        self.assertEqual(self.policy.state, "OVERRIDDEN")

    def test_retries_are_bounded_and_refused_mode_never_becomes_confirmed_hold(self):
        self.confirm_land()
        self.assertEqual(self.tick(.6, mode=LAND).mode, BRAKE)
        self.policy.record_request_result(False, "refused by transport")
        self.assertEqual(self.policy.last_request_error, "refused by transport")
        self.assertIsNone(self.tick(1.0, mode=LAND))
        self.assertEqual(self.tick(1.1, mode=LAND).mode, BRAKE)
        for seconds in (1.6, 2.1, 2.6, 3.1, 3.6, 4.1, 4.6, 5.1):
            self.assertEqual(self.tick(seconds, mode=LAND).mode, BRAKE)
        self.assertIsNone(self.tick(5.6, mode=LAND))
        self.assertEqual(self.policy.state, "ERROR")
        self.assertEqual(self.policy.attempts, 10)
        self.assertEqual(self.policy.confirmed_mode, LAND)
        self.assertIsNone(self.tick(6, mode=BRAKE))
        self.assertEqual(self.policy.state, "ERROR")

    def test_unconfirmed_land_with_continuing_vision_times_out(self):
        self.acquire()
        for step in range(1, 51):
            seconds = step / 10
            self.tick(seconds, published_capture_ns=NOW + round(seconds * 1e9))
        self.assertEqual(self.policy.state, "ERROR")
        self.assertIsNone(self.policy.confirmed_mode)

    def test_fc_disconnect_while_requesting_cannot_claim_confirmation(self):
        self.acquire()
        self.tick(5, fc_fresh=False)
        self.assertEqual(self.policy.state, "ERROR")
        self.assertIsNone(self.policy.confirmed_mode)

    def test_loss_before_land_confirmation_also_requests_brake(self):
        self.acquire()
        request = self.tick(.6)
        self.assertEqual(request, ModeRequest(BRAKE, (RTL, LAND)))
        self.tick(.7, mode=BRAKE)
        self.assertEqual(self.policy.state, "HOLD")

    def test_returning_exposure_cannot_erase_an_already_expired_loss_gap(self):
        self.confirm_land()
        self.assertEqual(self.tick(.6, mode=LAND,
            published_capture_ns=NOW + 600_000_000), ModeRequest(BRAKE, (LAND,)))
        self.assertEqual(self.policy.last_capture_mono_ns, NOW)
        self.assertEqual(self.policy.state, "HOLD_REQUESTED")

    def test_fc_return_after_outage_does_not_reset_loss_with_returning_target(self):
        self.confirm_land()
        self.tick(3, mode=LAND, fc_fresh=False,
                  published_capture_ns=NOW + 3_000_000_000)
        self.assertEqual(self.tick(3.1, mode=LAND,
            published_capture_ns=NOW + 3_100_000_000), ModeRequest(BRAKE, (LAND,)))
        self.assertEqual(self.policy.last_capture_mono_ns, NOW)

    def test_first_takeover_requires_central_bbox_then_margin_is_not_a_loss_gate(self):
        self.tick()
        edge = (.4, .97, .42, .99)
        for bounds in (None, edge, (.24, .4, .4, .6)):
            self.assertFalse(self.policy.can_publish(armed=True, mode=RTL, image_bounds_norm=bounds))
            self.assertFalse(self.policy.seen)
            self.assertIsNone(self.policy.last_capture_mono_ns)
        self.assertTrue(self.policy.can_publish(armed=True, mode=RTL,
            image_bounds_norm=(.25, .25, .75, .75)))
        self.acquire()
        self.assertTrue(self.policy.can_publish(armed=True, mode=RTL, image_bounds_norm=edge))
        self.tick(.1, mode=LAND)
        self.assertTrue(self.policy.can_publish(armed=True, mode=LAND, image_bounds_norm=edge))
        self.tick(.2, mode=LAND, published_capture_ns=NOW + 200_000_000)
        self.assertEqual(self.policy.state, "TRACKING")
        self.tick(.3, armed=False, mode=LAND)
        self.tick(.4)
        self.assertFalse(self.policy.can_publish(armed=True, mode=RTL, image_bounds_norm=edge))
        self.assertFalse(self.policy.seen)
        self.assertIsNone(self.policy.last_capture_mono_ns)

    def test_acquisition_region_is_explicitly_configurable_and_passive_ignores_it(self):
        policy = RtlLandingPolicy(RtlPolicyConfig(enabled=True, acquisition_frame_fraction=.8))
        self.assertTrue(policy.acquisition_qualified((.11, .11, .89, .89)))
        self.assertFalse(policy.acquisition_qualified((.09, .11, .89, .89)))
        self.assertTrue(RtlLandingPolicy().can_publish(armed=False, mode=4))


class PolicyTransportTests(unittest.TestCase):
    def active_publisher(self):
        link = publisher()
        link.config = configured()
        link.transport.parameters["PLND_STRICT"] = 0
        link.transport._connection.messages.append(heartbeat(custom_mode=RTL))
        link.transport.poll(NOW)
        return link

    def test_default_passive_publisher_cannot_request_modes(self):
        link = publisher()
        self.assertFalse(link.request_policy_mode(ModeRequest(LAND, (RTL,)), NOW))
        self.assertEqual(link.transport._connection.mav.calls, [])

    def test_mode_wire_fields_and_no_arm_or_parameter_write(self):
        link = self.active_publisher()
        self.assertTrue(link.request_policy_mode(ModeRequest(LAND, (RTL,)), NOW))
        self.assertEqual(link.transport._connection.mav.calls,
            [("command_long_send", (1, 1, 176, 0, 1, LAND, 0, 0, 0, 0, 0))])
        self.assertEqual(link.transport.status.mode, RTL)

    def test_recheck_drains_queued_manual_mode_change_before_send(self):
        link = self.active_publisher()
        link.transport._connection.messages.append(heartbeat(custom_mode=4))
        self.assertFalse(link.request_policy_mode(ModeRequest(LAND, (RTL,)), NOW))
        self.assertEqual(link.transport._connection.mav.calls, [])

    def test_stale_backlogged_incompatible_and_disarmed_fc_withhold_commands(self):
        for condition in ("stale", "backlog", "incompatible", "disarmed"):
            with self.subTest(condition=condition):
                link = self.active_publisher()
                now = NOW
                if condition == "stale":
                    now += 2_500_000_001
                if condition == "backlog":
                    link.transport._connection.messages.extend(heartbeat(custom_mode=RTL) for _ in range(100))
                if condition == "incompatible":
                    link.transport._connection.messages.append(heartbeat(custom_mode=RTL, autopilot=12))
                if condition == "disarmed":
                    link.transport._connection.messages.append(heartbeat(custom_mode=RTL, base_mode=1))
                self.assertFalse(link.request_policy_mode(ModeRequest(LAND, (RTL,)), now))
                self.assertEqual(link.transport._connection.mav.calls, [])

    def test_land_requires_parameters_but_brake_does_not(self):
        link = self.active_publisher()
        link.transport.parameters.clear()
        self.assertFalse(link.request_policy_mode(ModeRequest(LAND, (RTL,)), NOW))
        self.assertTrue(link.request_policy_mode(ModeRequest(BRAKE, (RTL, LAND)), NOW))
        self.assertEqual(link.transport._connection.mav.calls[-1][1][5], BRAKE)


class PolicyConfigAndRunTests(unittest.TestCase):
    def test_run_withholds_edge_before_acquisition_but_sends_it_after_center_takeover(self):
        with TemporaryDirectory() as directory:
            config = configured(log_dir=directory)
            clock = SimpleNamespace(now=10.)
            link = publisher()
            link.config = config
            link.transport.parameters["PLND_STRICT"] = 0
            connection = link.transport._connection
            def make_source(_config, buffer):
                source = SimpleNamespace(drained=True, accepted=0, rejected=0,
                                         last_error=None, close=lambda: None)
                def poll(now_ns):
                    elapsed = (now_ns - NOW) / 1e9
                    connection.messages.append(heartbeat(custom_mode=RTL if elapsed < .45 else LAND))
                    source.accepted += 1
                    bounds = None if elapsed < .1 else [.4, .4, .6, .6] if .3 <= elapsed < .4 else [.4, .97, .42, .99]
                    buffer.accept(packet(seq=source.accepted, capture_mono_ns=now_ns,
                        image_bounds_norm=bounds), now_ns)
                source.poll = poll
                return source
            with patch("gepard_landing.bridge.LandingUdpSource", side_effect=make_source), \
                 patch.object(LandingPublisher, "connect", return_value=link), \
                 patch("gepard_landing.bridge.time.monotonic", side_effect=lambda: clock.now), \
                 patch("gepard_landing.bridge.time.monotonic_ns", side_effect=lambda: round(clock.now * 1e9)), \
                 patch("gepard_landing.bridge.time.sleep", side_effect=lambda d: setattr(clock, "now", clock.now + d)):
                self.assertEqual(run(config, duration=1), 0)
            commands = [args[5] for name, args in connection.mav.calls if name == "command_long_send"]
            self.assertEqual(commands, [LAND])
            targets = [args for name, args in connection.mav.calls if name == "landing_target_send"]
            self.assertGreaterEqual(min(args[0] for args in targets), (NOW + 300_000_000) // 1000)
            self.assertGreater(max(args[0] for args in targets), (NOW + 800_000_000) // 1000)
            rows = [json.loads(line) for line in next(Path(directory).glob("*.jsonl")).read_text().splitlines()]
            sent = [row for row in rows if row.get("command") == "LANDING_TARGET"]
            self.assertTrue(sent[0]["acquisition_qualified"])
            self.assertFalse(sent[-1]["acquisition_qualified"])
            self.assertEqual(rows[-1]["state"], "TRACKING")
            self.assertTrue(all(not row["rtl_policy"]["seen"] for row in rows
                                if row["monotonic_ns"] < NOW + 300_000_000))

    def test_run_preserves_acquisition_through_land_then_stops_publishing_after_loss(self):
        # Exercise actual run(), LandingPublisher and fake MAVLink packets, not
        # just policy transitions. Returning images remain in the UDP buffer
        # after BRAKE, and must not be sent or restart descent.
        for delayed_loop in (False, True):
            with self.subTest(delayed_loop=delayed_loop), TemporaryDirectory() as directory:
                config = configured(log_dir=directory)
                clock = SimpleNamespace(now=10., jumped=False)
                link = publisher()
                link.config = config
                link.transport.parameters["PLND_STRICT"] = 0
                connection = link.transport._connection
                def make_source(_config, buffer):
                    source = SimpleNamespace(drained=True, accepted=0, rejected=0,
                                             last_error=None, close=lambda: None)
                    def poll(now_ns):
                        elapsed = (now_ns - NOW) / 1e9
                        mode = RTL if elapsed < .15 else LAND if elapsed < 1 else BRAKE
                        connection.messages.append(heartbeat(custom_mode=mode))
                        if elapsed <= .3 or elapsed >= .9:
                            source.accepted += 1
                            buffer.accept(packet(seq=source.accepted, capture_mono_ns=now_ns,
                                image_bounds_norm=[.4, .4, .6, .6]), now_ns)
                    source.poll = poll
                    return source
                def sleep(delta):
                    if delayed_loop and not clock.jumped and clock.now >= 10.3:
                        clock.jumped = True
                        clock.now = 10.91
                    else:
                        clock.now += delta
                with patch("gepard_landing.bridge.LandingUdpSource", side_effect=make_source), \
                     patch.object(LandingPublisher, "connect", return_value=link), \
                     patch("gepard_landing.bridge.time.monotonic", side_effect=lambda: clock.now), \
                     patch("gepard_landing.bridge.time.monotonic_ns", side_effect=lambda: round(clock.now * 1e9)), \
                     patch("gepard_landing.bridge.time.sleep", side_effect=sleep):
                    self.assertEqual(run(config, duration=2), 0)
                commands = [args[5] for name, args in connection.mav.calls if name == "command_long_send"]
                self.assertEqual(commands, [LAND, BRAKE])
                targets = [args for name, args in connection.mav.calls if name == "landing_target_send"]
                self.assertGreater(len(targets), 10)
                self.assertLessEqual(max(args[0] for args in targets), (NOW + 300_000_000) // 1000)
                journal = next(Path(directory).glob("*.jsonl"))
                rows = [json.loads(line) for line in journal.read_text().splitlines()]
                self.assertTrue({"LAND_REQUESTED", "TRACKING", "HOLD_REQUESTED", "HOLD"}
                                <= {row["state"] for row in rows})
                self.assertTrue(all(row["rtl_policy"]["seen"] for row in rows))
                self.assertEqual(rows[-1]["rtl_policy"]["confirmed_mode"], BRAKE)
                self.assertEqual(rows[-1]["state"], "HOLD")

    def test_run_never_acquires_a_detection_if_publication_fails(self):
        with TemporaryDirectory() as directory:
            config = configured(log_dir=directory)
            clock = SimpleNamespace(now=10.)
            link = publisher()
            link.config = config
            link.transport.parameters["PLND_STRICT"] = 0
            connection = link.transport._connection
            def make_source(_config, buffer):
                source = SimpleNamespace(drained=True, accepted=0, rejected=0,
                                         last_error=None, close=lambda: None)
                def poll(now_ns):
                    connection.messages.append(heartbeat(custom_mode=RTL))
                    source.accepted += 1
                    buffer.accept(packet(seq=source.accepted, capture_mono_ns=now_ns,
                        image_bounds_norm=[.4, .4, .6, .6]), now_ns)
                source.poll = poll
                return source
            with patch("gepard_landing.bridge.LandingUdpSource", side_effect=make_source), \
                 patch.object(LandingPublisher, "connect", return_value=link), \
                 patch.object(link, "publish", return_value=False) as publish, \
                 patch("gepard_landing.bridge.time.monotonic", side_effect=lambda: clock.now), \
                 patch("gepard_landing.bridge.time.monotonic_ns", side_effect=lambda: round(clock.now * 1e9)), \
                 patch("gepard_landing.bridge.time.sleep", side_effect=lambda d: setattr(clock, "now", clock.now + d)):
                self.assertEqual(run(config, duration=1), 0)
            self.assertGreater(publish.call_count, 10)
            self.assertFalse(any(name == "command_long_send" for name, _ in connection.mav.calls))
            rows = [json.loads(line) for line in next(Path(directory).glob("*.jsonl")).read_text().splitlines()]
            self.assertEqual({row["state"] for row in rows}, {"SEARCHING"})
            self.assertTrue(all(not row["rtl_policy"]["seen"] for row in rows))

    def test_strict_zero_is_only_accepted_with_explicit_policy(self):
        for enabled, strict in ((False, 0), (True, 2)):
            with self.assertRaises(ValueError):
                validate_parameters({**DEFAULT_PARAMETERS, "PLND_STRICT": strict}, rtl_policy_enabled=enabled)
        config_path = Path(__file__).resolve().parents[1] / "tests" / "fixtures"
        self.assertFalse(load_config(config_path / "landing.toml").rtl_policy.enabled)
        active = load_config(config_path / "rtl-landing.toml")
        self.assertTrue(active.rtl_policy.enabled)
        self.assertEqual(active.expected_parameters["PLND_STRICT"], 0)
        self.assertEqual(active.rtl_policy.acquisition_frame_fraction, .5)
        for changes in ({"enabled": 1}, {"target_loss_timeout_s": 0},
                        {"mode_retry_interval_s": float("nan")}, {"mode_confirmation_timeout_s": 0},
                        {"acquisition_frame_fraction": True}, {"acquisition_frame_fraction": float("nan")},
                        {"acquisition_frame_fraction": 0}, {"acquisition_frame_fraction": 1.01}):
            with self.assertRaises(ValueError):
                RtlPolicyConfig(**changes)

    def test_ready_fc_without_any_target_survives_startup_timeout(self):
        with TemporaryDirectory() as directory:
            config = configured(startup_timeout_s=1.0, log_dir=directory)
            clock = SimpleNamespace(now=10.)
            def tick(delta):
                clock.now += delta
            link = publisher()
            link.config = config
            link.transport.parameters["PLND_STRICT"] = 0
            link.transport._connection.messages.append(heartbeat(custom_mode=RTL))
            connection = link.transport._connection
            source = SimpleNamespace(poll=lambda _: None, drained=True, accepted=0,
                                     rejected=0, last_error=None, close=lambda: None)
            with patch("gepard_landing.bridge.LandingUdpSource", return_value=source), \
                 patch.object(LandingPublisher, "connect", return_value=link), \
                 patch("gepard_landing.bridge.time.monotonic", side_effect=lambda: clock.now), \
                 patch("gepard_landing.bridge.time.monotonic_ns", side_effect=lambda: int(clock.now * 1e9)), \
                 patch("gepard_landing.bridge.time.sleep", side_effect=tick):
                self.assertEqual(run(config, duration=2), 0)
            self.assertFalse(any(name == "command_long_send" for name, _ in connection.mav.calls))

    def test_dry_run_active_profile_never_connects_or_requests_a_mode(self):
        with TemporaryDirectory() as directory:
            config = configured(startup_timeout_s=1.0, log_dir=directory)
            clock = SimpleNamespace(now=10.)
            source = SimpleNamespace(poll=lambda _: None, drained=True, accepted=0,
                                     rejected=0, last_error=None, close=lambda: None)
            with patch("gepard_landing.bridge.LandingUdpSource", return_value=source), \
                 patch.object(LandingPublisher, "connect") as connect, \
                 patch("gepard_landing.bridge.time.monotonic", side_effect=lambda: clock.now), \
                 patch("gepard_landing.bridge.time.monotonic_ns", side_effect=lambda: int(clock.now * 1e9)), \
                 patch("gepard_landing.bridge.time.sleep", side_effect=lambda d: setattr(clock, "now", clock.now + d)):
                self.assertEqual(run(config, dry_run=True, duration=2), 0)
            connect.assert_not_called()


if __name__ == "__main__":
    unittest.main()
