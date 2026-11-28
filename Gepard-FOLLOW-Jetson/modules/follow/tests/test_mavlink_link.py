"""Transport contract tests: fake wire only, never a vehicle connection."""

from collections import deque
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from gepard_follow.mavlink_link import FcAttitude, MavlinkLink


NOW = 10_000_000_000
PARAMETERS = {
    "FOLL_ENABLE": 1, "FOLL_SYSID": 42, "FOLL_OFS_TYPE": 1,
    "FOLL_OFS_X": -15, "FOLL_OFS_Y": 0, "FOLL_OFS_Z": -10,
    "FOLL_ALT_TYPE": 0, "FOLL_TIMEOUT": 0.5,
}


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
        def send(*args):
            self.calls.append((name, args))
        return send


class Connection:
    def __init__(self):
        self.mav = Wire()
        self.messages = deque()
        self.closed = False

    def recv_match(self, blocking=False):
        assert blocking is False
        return self.messages.popleft() if self.messages else None

    def close(self):
        self.closed = True


def heartbeat(**changes):
    fields = dict(kind="HEARTBEAT", base_mode=129, custom_mode=23, autopilot=3, type=2)
    fields.update(changes)
    return Message(**fields)


def attitude(**changes):
    fields = dict(kind="ATTITUDE", time_boot_ms=1000,
                  roll=0.1, pitch=-0.2, yaw=0.3,
                  rollspeed=0.01, pitchspeed=-0.02, yawspeed=0.03)
    fields.update(changes)
    return Message(**fields)


def target(**changes):
    fields = dict(capture_mono_ns=NOW - 123_000_000, lat_deg=52.1234567,
                  lon_deg=21.7654321, alt_msl_m=132.5,
                  velocity_ned_mps=(1.2, -2.3, 0.4), acceleration_ned_mps=None,
                  heading_rad=None, position_covariance_m2=None)
    fields.update(changes)
    return SimpleNamespace(**fields)


def make_link(ready=True):
    link = MavlinkLink("udpout:127.0.0.1:14550")
    link._connection = Connection()
    if ready:
        link.require_parameters(PARAMETERS)
        link._connection.messages.append(heartbeat())
        link._connection.messages.extend(
            Message(kind="PARAM_VALUE", param_id=name, param_value=value)
            for name, value in PARAMETERS.items()
        )
        link.poll(NOW)
    return link


class MavlinkLinkTests(unittest.TestCase):
    def test_connect_is_lazy_and_does_not_arm_or_enter_follow(self):
        connection = Connection()
        opened = []
        def connect(*args, **kwargs):
            opened.append((args, kwargs))
            return connection
        with patch.dict("sys.modules", {"pymavlink": SimpleNamespace(
                mavutil=SimpleNamespace(mavlink_connection=connect))}):
            link = MavlinkLink("tcp:127.0.0.1:5760")
            self.assertIsNone(link._connection)
            self.assertIs(link.connect(), link)
            self.assertEqual(opened, [(("tcp:127.0.0.1:5760",), {
                "baud": 115200, "source_system": 42, "source_component": 191,
                "dialect": "ardupilotmega", "autoreconnect": False,
            })])
            self.assertEqual(connection.mav.calls, [])
            with self.assertRaises(RuntimeError):
                link.connect()
            link.close()
            self.assertTrue(connection.closed)

    def test_distinct_source_id_is_mandatory(self):
        with self.assertRaises(ValueError):
            MavlinkLink("tcp:localhost:5760", source_system=1)
        for value in (0, 256, True):
            with self.assertRaises(ValueError):
                MavlinkLink("tcp:localhost:5760", source_system=value)

    def test_exact_fc_source_for_all_received_state(self):
        link = make_link(False)
        for source in ({"system": 42}, {"component": 191}, {"system": 255}):
            link._connection.messages.append(heartbeat(**source))
            link._connection.messages.append(Message(
                kind="PARAM_VALUE", param_id="FOLL_ENABLE", param_value=1, **source))
        link.poll(NOW)
        self.assertIsNone(link.status.heartbeat_ns)
        self.assertEqual(link.parameters, {})

    def test_partial_telemetry_does_not_refresh_heartbeat(self):
        link = make_link()
        link._connection.messages.extend((
            Message(kind="HEARTBEAT", base_mode=129),
            Message(kind="GLOBAL_POSITION_INT", lat=521000000),
            Message(kind="PARAM_VALUE", param_id="FOLL_ENABLE", param_value=float("nan")),
        ))
        link.poll(NOW + 3_000_000_000)
        self.assertEqual(link.status.heartbeat_ns, NOW)
        self.assertFalse(link.heartbeat_fresh(NOW + 3_000_000_000))
        self.assertIsNone(link.status.position)
        self.assertEqual(link.parameter_received_ns["FOLL_ENABLE"], NOW)

    def test_decode_position_units_and_optional_version(self):
        link = make_link(False)
        link._connection.messages.extend((
            Message(kind="GLOBAL_POSITION_INT", lat=521234567, lon=217654321,
                    alt=132500, relative_alt=15000, vx=120, vy=-230, vz=40, hdg=9000),
            Message(kind="AUTOPILOT_VERSION", flight_sw_version=0x040603FF),
        ))
        status = link.poll(NOW)
        self.assertEqual(status.position.velocity_ned_mps, (1.2, -2.3, 0.4))
        self.assertEqual(status.position.alt_msl_m, 132.5)
        self.assertEqual(status.position.relative_alt_m, 15)
        self.assertAlmostEqual(status.position.heading_rad, math.pi / 2)
        self.assertEqual(status.position_ns, NOW)
        self.assertEqual(status.flight_sw_version, 0x040603FF)
        self.assertIsNone(status.heartbeat_ns)

    def test_unknown_heading_is_not_zero(self):
        link = make_link(False)
        link._connection.messages.append(Message(
            kind="GLOBAL_POSITION_INT", lat=521234567, lon=217654321,
            alt=132500, relative_alt=15000, vx=0, vy=0, vz=0, hdg=65535))
        self.assertIsNone(link.poll(NOW).position.heading_rad)

    def test_landing_attitude_and_state_keep_independent_receive_times(self):
        link = make_link(False)
        link._connection.messages.append(attitude())
        status = link.poll(NOW)
        self.assertEqual(status.attitude, FcAttitude(0.1, -0.2, 0.3, (0.01, -0.02, 0.03)))
        self.assertEqual(status.attitude_ns, NOW)
        self.assertEqual(status.attitude_boot_ms, 1000)
        self.assertIsNone(status.landed_state)
        link._connection.messages.append(Message(kind="EXTENDED_SYS_STATE", landed_state=2))
        status = link.poll(NOW + 200_000_000)
        self.assertEqual(status.landed_state, 2)
        self.assertEqual(status.landed_state_ns, NOW + 200_000_000)
        self.assertEqual(status.attitude_ns, NOW)
        self.assertEqual(status.attitude_boot_ms, 1000)
        # Neither a new heartbeat nor an empty poll refreshes either sample.
        link._connection.messages.append(heartbeat())
        status = link.poll(NOW + 1_000_000_000)
        self.assertEqual(status.heartbeat_ns, NOW + 1_000_000_000)
        self.assertEqual(status.attitude_ns, NOW)
        self.assertEqual(status.attitude_boot_ms, 1000)
        self.assertEqual(status.landed_state_ns, NOW + 200_000_000)
        self.assertEqual(link.poll(NOW + 2_000_000_000), status)

    def test_landing_telemetry_requires_exact_fc_source(self):
        link = make_link(False)
        for source in ({"system": 42}, {"component": 191}, {"system": 255}):
            link._connection.messages.extend((
                attitude(**source),
                Message(kind="EXTENDED_SYS_STATE", landed_state=1, **source),
            ))
        status = link.poll(NOW)
        self.assertIsNone(status.attitude)
        self.assertIsNone(status.attitude_ns)
        self.assertIsNone(status.attitude_boot_ms)
        self.assertIsNone(status.landed_state)
        self.assertIsNone(status.landed_state_ns)
        # A wrong source must not consume the source timestamp either.
        link._connection.messages.append(attitude())
        self.assertIsNotNone(link.poll(NOW + 1).attitude)

    def test_bad_attitude_does_not_refresh_or_consume_boot_timestamp(self):
        numeric_fields = ("roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed")
        invalid_messages = [attitude(**{field: value}, time_boot_ms=1100)
                            for field in numeric_fields
                            for value in (float("nan"), float("inf"), 1e100, True, None)]
        for field in (*numeric_fields, "time_boot_ms"):
            partial = vars(attitude(time_boot_ms=1100)).copy()
            del partial[field]
            invalid_messages.append(Message(**partial))
        invalid_messages.extend(attitude(time_boot_ms=value)
                                for value in (-1, 2**32, True, 1100.0, "1100", None))
        for message in invalid_messages:
            with self.subTest(message=vars(message)):
                link = make_link(False)
                link._connection.messages.append(attitude())
                initial = link.poll(NOW)
                self.assertEqual(initial.attitude_boot_ms, 1000)
                link._connection.messages.append(message)
                self.assertEqual(link.poll(NOW + 1_000_000_000), initial)
                link._connection.messages.append(attitude(time_boot_ms=1100, roll=0.4))
                status = link.poll(NOW + 1_100_000_000)
                self.assertEqual(status.attitude_ns, NOW + 1_100_000_000)
                self.assertEqual(status.attitude_boot_ms, 1100)
                self.assertEqual(status.attitude.roll_rad, 0.4)

    def test_replayed_or_out_of_order_attitude_does_not_refresh(self):
        link = make_link(False)
        link._connection.messages.append(attitude(time_boot_ms=1000))
        initial = link.poll(NOW)
        self.assertEqual(initial.attitude_boot_ms, 1000)
        for boot_ms in (1000, 999, 0, 1000 + 2**31):
            link._connection.messages.append(attitude(time_boot_ms=boot_ms, roll=0.9))
            self.assertEqual(link.poll(NOW + 1_000_000_000), initial)
        link._connection.messages.append(attitude(time_boot_ms=1001, roll=0.4))
        status = link.poll(NOW + 1_100_000_000)
        self.assertEqual(status.attitude_ns, NOW + 1_100_000_000)
        self.assertEqual(status.attitude_boot_ms, 1001)
        self.assertEqual(status.attitude.roll_rad, 0.4)

    def test_attitude_boot_timestamp_accepts_zero_and_uint32_wrap(self):
        for first, next_value in ((0, 1), (0xFFFFFFF0, 10)):
            with self.subTest(first=first):
                link = make_link(False)
                link._connection.messages.append(attitude(time_boot_ms=first))
                status = link.poll(NOW)
                self.assertEqual(status.attitude_ns, NOW)
                self.assertEqual(status.attitude_boot_ms, first)
                link._connection.messages.append(attitude(time_boot_ms=next_value))
                status = link.poll(NOW + 100_000_000)
                self.assertEqual(status.attitude_ns, NOW + 100_000_000)
                self.assertEqual(status.attitude_boot_ms, next_value)
                link._connection.messages.append(attitude(time_boot_ms=first, roll=0.8))
                self.assertEqual(link.poll(NOW + 200_000_000), status)

    def test_landed_state_rejects_partial_or_invalid_enum_without_refresh(self):
        link = make_link(False)
        link._connection.messages.append(Message(kind="EXTENDED_SYS_STATE", landed_state=2))
        initial = link.poll(NOW)
        invalid = [Message(kind="EXTENDED_SYS_STATE")]
        invalid.extend(Message(kind="EXTENDED_SYS_STATE", landed_state=value)
                       for value in (-1, 5, 255, True, 1.0, "1", None, float("nan")))
        for message in invalid:
            with self.subTest(message=vars(message)):
                link._connection.messages.append(message)
                self.assertEqual(link.poll(NOW + 1_000_000_000), initial)
        for value in range(5):
            link._connection.messages.append(Message(kind="EXTENDED_SYS_STATE", landed_state=value))
            status = link.poll(NOW + 2_000_000_000 + value)
            self.assertEqual(status.landed_state, value)
            self.assertEqual(status.landed_state_ns, NOW + 2_000_000_000 + value)

    def test_close_and_reconnect_clear_landing_telemetry_and_replay_watermark(self):
        link = make_link(False)
        link._connection.messages.extend((attitude(time_boot_ms=100000),
                                         Message(kind="EXTENDED_SYS_STATE", landed_state=2)))
        link.poll(NOW)
        link.close()
        self.assertIsNone(link.status.attitude)
        self.assertIsNone(link.status.attitude_ns)
        self.assertIsNone(link.status.attitude_boot_ms)
        self.assertIsNone(link.status.landed_state)
        self.assertIsNone(link.status.landed_state_ns)
        self.assertEqual(link._last_boot_ms, {})
        # Deliberately seed stale state to verify connect independently resets it.
        link._last_boot_ms["ATTITUDE"] = 100000
        connection = Connection()
        with patch.dict("sys.modules", {"pymavlink": SimpleNamespace(
                mavutil=SimpleNamespace(mavlink_connection=lambda *a, **k: connection))}):
            link.connect()
        connection.messages.append(attitude(time_boot_ms=0))
        status = link.poll(NOW + 1_000_000_000)
        self.assertEqual(status.attitude_ns, NOW + 1_000_000_000)
        self.assertEqual(status.attitude_boot_ms, 0)

    def test_parameter_contract_requires_offsets_and_altitude(self):
        link = make_link(False)
        with self.assertRaises(ValueError):
            link.require_parameters({"FOLL_ENABLE": 1, "FOLL_SYSID": 42})
        with self.assertRaises(ValueError):
            link.require_parameters(dict(PARAMETERS, FOLL_SYSID=1))
        self.assertFalse(link.parameters_match())

    def test_parameter_requests_are_reads_only_and_addressed(self):
        link = make_link()
        link.request_parameters()
        for name, args in link._connection.mav.calls:
            self.assertEqual(name, "param_request_read_send")
            self.assertEqual(args[:2], (1, 1))
            self.assertEqual(args[-1], -1)
        self.assertEqual(len(link._connection.mav.calls), len(PARAMETERS))

    def test_follow_timeout_is_required_and_bounded(self):
        link = make_link(False)
        missing_timeout = {k: v for k, v in PARAMETERS.items() if k != "FOLL_TIMEOUT"}
        with self.assertRaises(ValueError):
            link.require_parameters(missing_timeout)
        for invalid in (0, -1, 1.001, float("nan"), float("inf"), True):
            with self.subTest(timeout=invalid), self.assertRaises(ValueError):
                link.require_parameters(dict(PARAMETERS, FOLL_TIMEOUT=invalid))
        for valid in (0.2, 0.5, 1.0):
            link.require_parameters(dict(PARAMETERS, FOLL_TIMEOUT=valid))

    def test_missing_or_changed_fc_timeout_blocks_publication(self):
        link = make_link()
        del link.parameters["FOLL_TIMEOUT"]
        self.assertFalse(link.send_target(target(), NOW))
        link.parameters["FOLL_TIMEOUT"] = 3.0
        self.assertFalse(link.send_target(target(), NOW))
        self.assertEqual(link._connection.mav.calls, [])

    def test_parameters_missing_wrong_or_stale_block_publication(self):
        link = make_link()
        del link.parameters["FOLL_OFS_Z"]
        self.assertFalse(link.send_target(target(), NOW))
        link.parameters["FOLL_OFS_Z"] = -9
        self.assertFalse(link.send_target(target(), NOW))
        link.parameters["FOLL_OFS_Z"] = -10
        self.assertTrue(link.parameters_match())
        later = NOW + 16_000_000_000
        link._connection.messages.append(heartbeat())
        link.poll(later)
        self.assertFalse(link.send_target(target(capture_mono_ns=later), later))
        self.assertEqual(link._connection.mav.calls, [])

    def test_parameter_id_bytes_are_normalized(self):
        link = make_link(False)
        link._connection.messages.append(Message(
            kind="PARAM_VALUE", param_id=b"FOLL_ENABLE\x00\x00", param_value=1))
        link.poll(NOW)
        self.assertEqual(link.parameters["FOLL_ENABLE"], 1)

    def test_changed_contract_requires_new_replies(self):
        link = make_link()
        link.require_parameters(dict(PARAMETERS, FOLL_OFS_X=-20))
        self.assertFalse(link.parameters_match())
        self.assertEqual(link.parameters, {})

    def test_follow_target_preserves_capture_timestamp_and_ned(self):
        link = make_link()
        captured = target()
        self.assertTrue(link.send_target(captured, NOW))
        self.assertTrue(link.send_target(captured, NOW + 100_000_000))
        name, args = link._connection.mav.calls[0]
        self.assertEqual(name, "follow_target_send")
        self.assertEqual(args[0], captured.capture_mono_ns // 1_000_000)
        self.assertEqual(args[1:5], (3, 521234567, 217654321, 132.5))
        self.assertEqual(args[5], (1.2, -2.3, 0.4))
        self.assertEqual(args[6], (0, 0, 0))
        self.assertEqual(args[7], (0, 0, 0, 0))
        self.assertEqual(args[9], (0, 0, 0))
        self.assertEqual(link._connection.mav.calls[0], link._connection.mav.calls[1])

    def test_optional_capabilities_and_unit_heading_quaternion(self):
        link = make_link()
        self.assertTrue(link.send_target(target(
            acceleration_ned_mps=(0.2, -0.1, 0), heading_rad=math.pi / 2,
            position_covariance_m2=(1, 2, 3)), NOW))
        _, args = link._connection.mav.calls[-1]
        self.assertEqual(args[1], 15)
        self.assertEqual(args[6], (0.2, -0.1, 0))
        self.assertAlmostEqual(sum(v*v for v in args[7]), 1)
        self.assertAlmostEqual(args[7][0], math.sqrt(0.5))
        self.assertAlmostEqual(args[7][3], math.sqrt(0.5))
        self.assertEqual(args[9], (1, 2, 3))

    def test_invalid_target_is_never_sent(self):
        bad = (
            {"lat_deg": float("nan")}, {"lat_deg": 91}, {"lon_deg": 181},
            {"lat_deg": 0, "lon_deg": 0}, {"alt_msl_m": float("inf")},
            {"velocity_ned_mps": (1, 2)}, {"acceleration_ned_mps": (0, 1e100, 0)},
            {"heading_rad": float("nan")}, {"position_covariance_m2": (1, -1, 1)},
            {"capture_mono_ns": NOW + 1}, {"capture_mono_ns": -1},
        )
        for change in bad:
            with self.subTest(change=change):
                link = make_link()
                self.assertFalse(link.send_target(target(**change), NOW))
                self.assertEqual(link._connection.mav.calls, [])

    def test_non_copter_or_non_ardupilot_cannot_receive_target_or_hold(self):
        for change in ({"type": 1}, {"autopilot": 12}):
            link = make_link()
            link._connection.messages.append(heartbeat(**change))
            link.poll(NOW)
            self.assertFalse(link.send_target(target(), NOW))
            self.assertFalse(link.request_hold(NOW))
            self.assertEqual(link._connection.mav.calls, [])

    def test_hold_is_addressed_loiter_request_only(self):
        link = make_link()
        self.assertTrue(link.request_hold(NOW))
        self.assertEqual(link._connection.mav.calls, [(
            "command_long_send", (1, 1, 176, 0, 1, 5, 0, 0, 0, 0, 0))])
        # Sending the request is not treated as FC acknowledgment.
        self.assertEqual(link.status.mode, 23)

    def test_hold_does_not_overwrite_queued_pilot_mode_change(self):
        link = make_link()
        link._connection.messages.append(heartbeat(custom_mode=0))
        self.assertFalse(link.request_hold(NOW + 100_000_000))
        self.assertEqual(link._connection.mav.calls, [])

    def test_stale_or_missing_mode_blocks_hold(self):
        link = make_link()
        self.assertFalse(link.request_hold(NOW + 3_000_000_000))
        link._connection.messages.append(heartbeat(base_mode=128))
        link.poll(NOW + 3_000_000_000)
        self.assertFalse(link.request_hold(NOW + 3_000_000_000))
        self.assertEqual(link._connection.mav.calls, [])

    def test_queued_disarm_blocks_hold_even_if_mode_still_follow(self):
        link = make_link()
        link._connection.messages.append(heartbeat(base_mode=1))
        self.assertFalse(link.request_hold(NOW + 100_000_000))
        self.assertEqual(link._connection.mav.calls, [])

    def test_bounded_queue_drain_blocks_actions_until_drained(self):
        link = make_link()
        link._connection.messages.extend(heartbeat() for _ in range(3))
        link.poll(NOW, max_messages=2)
        self.assertEqual(len(link._connection.messages), 1)
        self.assertFalse(link.send_target(target(), NOW))
        link.poll(NOW, max_messages=2)
        self.assertTrue(link.send_target(target(), NOW))

    def test_heartbeat_is_onboard_controller_at_one_hertz(self):
        link = make_link(False)
        self.assertTrue(link.heartbeat(NOW))
        self.assertFalse(link.heartbeat(NOW + 999_999_999))
        self.assertTrue(link.heartbeat(NOW + 1_000_000_000))
        self.assertEqual(link._connection.mav.calls, [
            ("heartbeat_send", (18, 8, 0, 0, 4)), ("heartbeat_send", (18, 8, 0, 0, 4)),
        ])

    def test_status_requests_only_request_telemetry(self):
        link = make_link(False)
        link.request_status()
        self.assertEqual([args[2] for _, args in link._connection.mav.calls], [511, 512])
        self.assertEqual(link._connection.mav.calls[0][1][4:6], (33, 100000))
        self.assertEqual(link._connection.mav.calls[1][1][4], 148)

    def test_landing_status_requests_exact_rates_and_selected_fc(self):
        link = MavlinkLink("udpout:127.0.0.1:14550", fc_system=7, fc_component=3)
        link._connection = Connection()
        link.request_landing_status()
        self.assertEqual(link._connection.mav.calls, [
            ("command_long_send", (7, 3, 511, 0, 30, 50000, 0, 0, 0, 0, 0)),
            ("command_long_send", (7, 3, 511, 0, 33, 50000, 0, 0, 0, 0, 0)),
            ("command_long_send", (7, 3, 511, 0, 245, 200000, 0, 0, 0, 0, 0)),
        ])

    def test_close_forgets_prior_flight_controller_and_parameters(self):
        link = make_link()
        link.close()
        self.assertFalse(link.heartbeat_fresh(NOW))
        self.assertFalse(link.parameters_match())
        self.assertFalse(link.request_hold(NOW))
        self.assertFalse(link.send_target(target(), NOW))


if __name__ == "__main__":
    unittest.main()
