"""Terminal transport/config boundaries; fake telemetry, no vehicle connection."""

from collections import deque
from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace
import tomllib
import unittest
from unittest.mock import patch

from gepard_follow.mavlink_link import FcAttitude, FcPosition, FcStatus, MavlinkLink
from gepard_landing.bridge import LandingBuffer, LandingPublisher, load_config, validate_parameters
from gepard_landing.rtl_policy import ModeRequest


NOW = 10_000_000_000
MODULE_ROOT = Path(__file__).resolve().parents[1]


class Message(SimpleNamespace):
    def get_type(self):
        return self.kind

    def get_srcSystem(self):
        return getattr(self, "system", 1)

    def get_srcComponent(self):
        return getattr(self, "component", 1)


class Wire:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        if not name.endswith("_send"):
            raise AttributeError(name)
        return lambda *args: self.calls.append((name, args))


class Connection:
    WIRE_PROTOCOL_VERSION = "2.0"

    def __init__(self):
        self.mav = Wire()
        self.messages = deque()
        self.closed = False

    def recv_match(self, blocking=False):
        return self.messages.popleft() if self.messages else None

    def close(self):
        self.closed = True


def heartbeat(**changes):
    fields = dict(kind="HEARTBEAT", base_mode=129, custom_mode=4, autopilot=3, type=2)
    fields.update(changes)
    return Message(**fields)


def publisher(profile="centered-landing", **status_changes):
    config = load_config(MODULE_ROOT / "tests" / "fixtures" / f"{profile}.toml")
    transport = MavlinkLink(config.endpoint, source_system=config.source_system)
    transport._connection = Connection()
    transport.parameters = dict(config.expected_parameters)
    transport.parameter_received_ns = {name: NOW for name in config.expected_parameters}
    status = FcStatus(heartbeat_ns=NOW, mode=4, armed=True, autopilot=3, vehicle_type=2,
                      position=FcPosition(50.0, 19.0, 201.5, 1.5, (0.0, 0.0, 0.0), 0.0),
                      position_ns=NOW, attitude=FcAttitude(0.0, 0.0, 0.0, (0.0, 0.0, 0.0)),
                      attitude_ns=NOW, attitude_boot_ms=10000, landed_state=2, landed_state_ns=NOW)
    transport.status = replace(status, **status_changes)
    return LandingPublisher(config, transport)


class CenteredVelocityBoundaryTests(unittest.TestCase):
    def assertWithheld(self, link, velocity=(.1, -.2, .05), now=NOW):
        self.assertFalse(link.send_velocity(velocity, now))
        self.assertEqual(link.transport._connection.mav.calls, [])

    def test_velocity_only_message_has_exact_frame_mask_units_and_address(self):
        link = publisher()
        link.config = replace(link.config, fc_system=7, fc_component=3)
        self.assertTrue(link.send_velocity((1.2, -.9, .4), NOW))
        self.assertEqual(link.transport._connection.mav.calls, [
            ("set_position_target_local_ned_send",
             (10000, 7, 3, 1, 3527, 0, 0, 0, 1.2, -.9, .4, 0, 0, 0, 0, 0)),
        ])
        # NED down is positive. No absolute position, force, acceleration or yaw
        # is enabled, and no mode/arm/parameter commands accompany the setpoint.
        mask = link.transport._connection.mav.calls[0][1][4]
        self.assertEqual(mask & 0b111, 0b111)
        self.assertEqual(mask & (0b111 << 3), 0)
        self.assertEqual(mask & (0b111 << 6), 0b111 << 6)
        self.assertEqual(mask & (1 << 9), 0)
        self.assertEqual(mask & (0b11 << 10), 0b11 << 10)

    def test_velocity_limits_use_horizontal_norm_and_reject_malformed_values(self):
        for invalid in ((1.5, .01, 0), (1.5001, 0, 0), (0, 0, .4001), (0, 0, -.4001),
                        (math.nan, 0, 0), (0, math.inf, 0), (0, 0, -math.inf),
                        (True, 0, 0), (".1", 0, 0), (0, 0, None), (0, 0, 10**1000),
                        (0, 0), (0, 0, 0, 0), None, "000"):
            with self.subTest(velocity=invalid):
                self.assertWithheld(publisher(), invalid)
        for valid in ((1.5, 0, 0), (-1.5, 0, 0), (.9, 1.2, -.4), (0, 0, .4)):
            with self.subTest(velocity=valid):
                self.assertTrue(publisher().send_velocity(valid, NOW))

    def test_velocity_is_unavailable_to_passive_and_previous_rtl_profiles(self):
        for profile in ("landing", "rtl-landing"):
            with self.subTest(profile=profile):
                self.assertWithheld(publisher(profile))

    def test_stale_or_future_telemetry_never_produces_velocity(self):
        for field, age_ns in (("heartbeat_ns", 2_500_000_000),
                              ("attitude_ns", 250_000_000),
                              ("position_ns", 250_000_000),
                              ("landed_state_ns", 500_000_000)):
            for invalid in (None, NOW + 1, NOW - age_ns - 1):
                with self.subTest(field=field, value=invalid):
                    self.assertWithheld(publisher(**{field: invalid}))
            self.assertTrue(publisher(**{field: NOW - age_ns}).send_velocity((0, 0, 0), NOW))

    def test_fresh_timestamps_without_required_telemetry_do_not_authorize_velocity(self):
        for changes in ({"attitude": None}, {"position": None}, {"landed_state": None},
                        {"landed_state": 0}, {"landed_state": 5}, {"attitude_boot_ms": None},
                        {"attitude_boot_ms": True}, {"attitude_boot_ms": -1}, {"attitude_boot_ms": 2**32}):
            with self.subTest(changes=changes):
                self.assertWithheld(publisher(**changes))

    def test_only_fresh_armed_compatible_guided_fc_authorizes_velocity(self):
        for changes in ({"armed": False}, {"mode": 6}, {"mode": 9}, {"mode": 17},
                        {"autopilot": 12}, {"vehicle_type": 1}):
            with self.subTest(changes=changes):
                self.assertWithheld(publisher(**changes))
        for name in ("GUID_TIMEOUT", "LAND_SPD_MS", "PLND_STRICT"):
            with self.subTest(parameter=name):
                link = publisher()
                link.transport.parameters[name] += .1
                self.assertWithheld(link)
                link = publisher()
                link.transport.parameter_received_ns[name] = NOW - 15_000_000_001
                self.assertWithheld(link)

    def test_queued_pilot_takeover_disarm_and_backlog_block_setpoints(self):
        for message in (heartbeat(custom_mode=5), heartbeat(base_mode=1),
                        heartbeat(custom_mode=17), heartbeat(autopilot=12)):
            with self.subTest(message=vars(message)):
                link = publisher()
                link.transport._connection.messages.append(message)
                self.assertWithheld(link)
        link = publisher()
        link.transport._connection.messages.extend(heartbeat() for _ in range(101))
        self.assertWithheld(link)
        self.assertTrue(link.send_velocity((0, 0, 0), NOW))
        link = publisher()
        link.transport._connection.messages.append(heartbeat(custom_mode=5, system=99))
        self.assertTrue(link.send_velocity((0, 0, 0), NOW))

    def test_rate_limit_is_twenty_hertz_and_rejection_does_not_consume_slot(self):
        link = publisher()
        self.assertFalse(link.send_velocity((2, 0, 0), NOW))
        self.assertTrue(link.send_velocity((.1, 0, 0), NOW))
        self.assertFalse(link.send_velocity((.2, 0, 0), NOW + 49_999_999))
        self.assertTrue(link.send_velocity((.3, 0, 0), NOW + 50_000_000))
        self.assertEqual(len(link.transport._connection.mav.calls), 2)
        self.assertEqual(link.transport._connection.mav.calls[-1][1][8], .3)


class CenteredModeBoundaryTests(unittest.TestCase):
    def test_allowed_mode_transitions_are_addressed_requests_not_confirmation(self):
        for previous, desired in ((6, 9), (9, 4), (4, 9), (6, 17), (9, 17), (4, 17)):
            with self.subTest(previous=previous, desired=desired):
                link = publisher(mode=previous)
                self.assertTrue(link.request_policy_mode(ModeRequest(desired, (previous,)), NOW))
                self.assertEqual(link.transport.status.mode, previous)
                self.assertEqual(link.transport._connection.mav.calls, [
                    ("command_long_send", (1, 1, 176, 0, 1, desired, 0, 0, 0, 0, 0)),
                ])

    def test_modes_and_predecessors_outside_explicit_profile_are_rejected(self):
        cases = [("landing", 6, 9), ("landing", 9, 17), ("rtl-landing", 9, 4),
                 ("rtl-landing", 4, 9), ("rtl-landing", 4, 17),
                 ("centered-landing", 6, 4), ("centered-landing", 4, 4),
                 ("centered-landing", 9, 9), ("centered-landing", 5, 9),
                 ("centered-landing", 5, 17), ("centered-landing", 6, 6),
                 ("centered-landing", 9, 0)]
        for profile, previous, desired in cases:
            with self.subTest(profile=profile, previous=previous, desired=desired):
                link = publisher(profile, mode=previous)
                self.assertFalse(link.request_policy_mode(ModeRequest(desired, (previous,)), NOW))
                self.assertEqual(link.transport._connection.mav.calls, [])
        for predecessors in ((), (6, 5), (9, 4)):
            link = publisher(mode=6)
            self.assertFalse(link.request_policy_mode(ModeRequest(9, predecessors), NOW))
            self.assertEqual(link.transport._connection.mav.calls, [])

    def test_mode_requests_recheck_pilot_takeover_disarm_and_freshness(self):
        for message in (heartbeat(custom_mode=5), heartbeat(custom_mode=9, base_mode=1)):
            link = publisher(mode=9)
            link.transport._connection.messages.append(message)
            self.assertFalse(link.request_policy_mode(ModeRequest(4, (9,)), NOW))
            self.assertEqual(link.transport._connection.mav.calls, [])
        for changes in ({"heartbeat_ns": NOW - 2_500_000_001}, {"heartbeat_ns": NOW + 1},
                        {"armed": False}, {"autopilot": 12}, {"vehicle_type": 1}):
            link = publisher(mode=9, **changes)
            self.assertFalse(link.request_policy_mode(ModeRequest(4, (9,)), NOW))
            self.assertEqual(link.transport._connection.mav.calls, [])

    def test_brake_remains_available_when_parameter_replies_expire(self):
        for desired in (4, 17):
            link = publisher(mode=9)
            link.transport.parameter_received_ns = {}
            self.assertEqual(link.request_policy_mode(ModeRequest(desired, (9,)), NOW), desired == 17)
            self.assertEqual(len(link.transport._connection.mav.calls), int(desired == 17))


class CenteredConfigTests(unittest.TestCase):
    def test_centered_contract_and_camera_mount_match_without_changing_follow(self):
        config = load_config(MODULE_ROOT / "tests" / "fixtures" / "centered-landing.toml")
        with (MODULE_ROOT / "tests" / "fixtures" / "centered-landing-vision.toml").open("rb") as stream:
            vision = tomllib.load(stream)
        self.assertTrue(config.terminal.enabled)
        self.assertTrue(config.rtl_policy.enabled)
        self.assertEqual(config.expected_parameters["PLND_OPTIONS"], 5)
        self.assertEqual(config.expected_parameters["PLND_STRICT"], 0)
        self.assertEqual(config.expected_parameters["LAND_SPD_MS"], .4)
        self.assertEqual(config.expected_parameters["GUID_TIMEOUT"], .5)
        self.assertEqual(config.expected_parameters["PSC_ANGLE_MAX"], 12)
        self.assertEqual(vision["camera"]["pitch_down_rad"], math.pi / 2)
        self.assertEqual(vision["camera"]["offset_frd_m"], [0.0, 0.0, .15])
        self.assertEqual([config.expected_parameters[f"PLND_CAM_POS_{axis}"] for axis in "XYZ"],
                         vision["camera"]["offset_frd_m"])
        self.assertEqual(config.expected_parameters["PLND_LAND_OFS_X"], 0)
        self.assertEqual(config.expected_parameters["PLND_LAND_OFS_Y"], 0)
        with (MODULE_ROOT / "tests" / "fixtures" / "vision-sim.toml").open("rb") as stream:
            follow_vision = tomllib.load(stream)
        self.assertNotEqual(follow_vision["camera"]["pitch_down_rad"], math.pi / 2)

    def test_terminal_parameter_contract_rejects_missing_mismatched_or_unrelated_settings(self):
        config = load_config(MODULE_ROOT / "tests" / "fixtures" / "centered-landing.toml")
        for change in ({"PLND_OPTIONS": 1}, {"PLND_STRICT": 2}, {"LAND_SPD_MS": .3},
                       {"GUID_TIMEOUT": 3}, {"PSC_ANGLE_MAX": 0}, {"PSC_ANGLE_MAX": 15},
                       {"PSC_ANGLE_MAX": 20}, {"PLND_CAM_POS_X": .2, "PLND_LAND_OFS_X": 20},
                       {"PLND_CAM_POS_Y": .1, "PLND_LAND_OFS_Y": 10},
                       {"PLND_LAND_OFS_X": 1}, {"PLND_LAND_OFS_Y": 1}, {"ARMING_CHECK": 0}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_parameters({**config.expected_parameters, **change},
                                    rtl_policy_enabled=True, terminal_enabled=True)
        for name in ("LAND_SPD_MS", "GUID_TIMEOUT", "PSC_ANGLE_MAX", "PLND_CAM_POS_Z"):
            params = {key: value for key, value in config.expected_parameters.items() if key != name}
            with self.subTest(missing=name), self.assertRaises(ValueError):
                validate_parameters(params, rtl_policy_enabled=True, terminal_enabled=True)
        with self.assertRaises(ValueError):
            validate_parameters(config.expected_parameters, terminal_enabled=True)
        with self.assertRaises(ValueError):
            validate_parameters(config.expected_parameters, rtl_policy_enabled=True)

    def test_terminal_stream_requests_wait_until_the_udp_peer_is_identified(self):
        for profile, expected_count in (("landing", 0), ("rtl-landing", 0), ("centered-landing", 3)):
            connection = Connection()
            fake = SimpleNamespace(set_dialect=lambda name: None,
                                   mavlink_connection=lambda *a, **kw: connection)
            config = load_config(MODULE_ROOT / "tests" / "fixtures" / f"{profile}.toml")
            with patch.dict("sys.modules", {"pymavlink": SimpleNamespace(mavutil=fake)}), patch.dict("os.environ", {}):
                link = LandingPublisher(config).connect()
                self.assertFalse(link.request_inputs(NOW))
                self.assertEqual(connection.mav.calls, [])
                connection.messages.append(heartbeat())
                link.transport.poll(NOW)
                self.assertTrue(link.request_inputs(NOW))
                commands = [args for name, args in connection.mav.calls if name == "command_long_send"]
                self.assertEqual(len(commands), expected_count)
                if expected_count:
                    self.assertEqual([args[4:6] for args in commands],
                                     [(30, 50000), (33, 50000), (245, 200000)])
                    self.assertEqual({args[2] for args in commands}, {511})
                link.transport.close()

    def test_centered_publisher_preserves_camera_vector_without_double_offset(self):
        link = publisher()
        value = LandingBuffer().accept(dict(schema_version=1, session="camera", seq=1,
            target_id="landing-pad", capture_mono_ns=NOW, frame="BODY_FRD",
            position_body_m=[.02, -.03, 1.35], reprojection_error_px=.1,
            image_bounds_norm=[.3, .3, .7, .7]), NOW)
        self.assertTrue(link.publish(value, NOW))
        name, args = link.transport._connection.mav.calls[-1]
        self.assertEqual(name, "landing_target_send")
        self.assertEqual(args[8:11], (.02, -.03, 1.35))
        self.assertAlmostEqual(args[5], math.sqrt(.02**2 + .03**2 + 1.35**2))


if __name__ == "__main__":
    unittest.main()
