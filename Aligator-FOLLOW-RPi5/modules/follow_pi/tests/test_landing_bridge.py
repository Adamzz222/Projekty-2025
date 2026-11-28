"""Camera IPC and MAVLink boundary checks; never connect to a real vehicle."""

from collections import deque
from dataclasses import replace
import json
import math
from pathlib import Path
import socket
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from gepard_follow.mavlink_link import MavlinkLink
from gepard_landing.bridge import (DEFAULT_PARAMETERS, LandingBuffer, LandingConfig,
    LandingPublisher, LandingUdpSource, load_config, validate_parameters)


NOW = 10_000_000_000


def packet(**changes):
    result = dict(schema_version=1, session="camera-A", seq=1, target_id="landing-pad",
        capture_mono_ns=NOW - 50_000_000, frame="BODY_FRD", position_body_m=[2.0, -1.0, 10.0],
        reprojection_error_px=0.2)
    result.update(changes)
    return result


class Message(SimpleNamespace):
    def get_type(self):
        return self.kind

    def get_srcSystem(self):
        return getattr(self, "system", 1)

    def get_srcComponent(self):
        return getattr(self, "component", 1)


class Wire:
    WIRE_PROTOCOL_VERSION = "2.0"

    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        if not name.endswith("_send"):
            raise AttributeError(name)
        return lambda *args: self.calls.append((name, args))


class Connection:
    def __init__(self):
        self.mav = Wire()
        self.messages = deque()
        self.closed = False

    def recv_match(self, blocking=False):
        return self.messages.popleft() if self.messages else None

    def close(self):
        self.closed = True


def heartbeat(**changes):
    result = dict(kind="HEARTBEAT", base_mode=129, custom_mode=9, autopilot=3, type=2)
    result.update(changes)
    return Message(**result)


def publisher(ready=True):
    config = LandingConfig()
    transport = MavlinkLink(config.endpoint, source_system=config.source_system)
    transport._connection = Connection()
    if ready:
        transport._connection.messages.append(heartbeat())
        transport._connection.messages.extend(Message(kind="PARAM_VALUE", param_id=name, param_value=value)
            for name, value in config.expected_parameters.items())
        transport.poll(NOW)
    return LandingPublisher(config, transport)


def observation(**changes):
    return LandingBuffer().accept(packet(**changes), NOW)


class LandingBufferTests(unittest.TestCase):
    def test_sensor_clock_is_optional_monotonic_and_does_not_extend_freshness(self):
        self.assertIsNone(LandingBuffer().accept(packet(), NOW).sample_time_ns)
        buffer = LandingBuffer()
        first = buffer.accept(packet(sample_time_ns=0), NOW)
        for sample in (None, 0, -1, True, 1.5, 2**64):
            with self.subTest(sample=sample), self.assertRaises(ValueError):
                buffer.accept(packet(seq=2, capture_mono_ns=NOW, sample_time_ns=sample), NOW)
            self.assertIs(buffer.latest_measurement, first)
        second = buffer.accept(packet(seq=2, capture_mono_ns=NOW, sample_time_ns=20_000_000), NOW)
        self.assertEqual(second.sample_time_ns, 20_000_000)
        with self.assertRaises(ValueError):
            buffer.accept(packet(seq=3, capture_mono_ns=NOW+1, sample_time_ns=30_000_000), NOW+300_000_000)
        legacy = LandingBuffer()
        legacy.accept(packet(), NOW)
        with self.assertRaises(ValueError):
            legacy.accept(packet(seq=2, capture_mono_ns=NOW, sample_time_ns=1), NOW)

    def test_optional_image_bounds_are_validated_without_breaking_passive_packets(self):
        self.assertIsNone(LandingBuffer().accept(packet(), NOW).image_bounds_norm)
        self.assertIsNone(LandingBuffer().accept(packet(image_bounds_norm=None), NOW).image_bounds_norm)
        bounds = [0.25, 0.25, 0.75, 0.75]
        value = LandingBuffer().accept(packet(image_bounds_norm=bounds), NOW)
        self.assertEqual(value.image_bounds_norm, tuple(bounds))
        for invalid in (True, [0, 0, 1], [False, 0, 1, 1], [0, math.nan, 1, 1],
                        [0, 0, math.inf, 1], [.8, .2, .3, .4], [.2, .8, .4, .3],
                        [.2, .2, .2, .4], [-.1, 0, 1, 1], [0, 0, 1.1, 1]):
            with self.subTest(bounds=invalid), self.assertRaises(ValueError):
                LandingBuffer().accept(packet(image_bounds_norm=invalid), NOW)

    def test_capture_age_boundaries_no_future_or_retimming(self):
        buffer = LandingBuffer()
        value = buffer.accept(packet(capture_mono_ns=NOW - 250_000_000), NOW)
        self.assertIs(buffer.latest(NOW), value)
        self.assertIsNone(buffer.latest(NOW + 1))
        for stamp in (NOW - 250_000_001, NOW + 1):
            with self.assertRaises(ValueError):
                LandingBuffer().accept(packet(capture_mono_ns=stamp), NOW)
        self.assertEqual(value.capture_mono_ns, NOW - 250_000_000)

    def test_session_lock_survives_loss_and_rejects_replayed_exposures(self):
        buffer = LandingBuffer()
        first = buffer.accept(packet(), NOW)
        self.assertIsNone(buffer.latest(NOW + 500_000_000))
        for change in ({"session": "camera-B", "seq": 2, "capture_mono_ns": NOW},
                       {"seq": 0, "capture_mono_ns": NOW},
                       {"seq": 2},
                       {"seq": 2, "capture_mono_ns": NOW - 60_000_000}):
            with self.assertRaises(ValueError):
                buffer.accept(packet(**change), NOW)
            self.assertIs(buffer.latest_measurement, first)
        self.assertEqual(buffer.accept(packet(seq=2, capture_mono_ns=NOW), NOW).seq, 2)

    def test_wrong_identity_frame_geometry_and_quality_are_rejected(self):
        changes = [{"target_id": "another-pad"}, {"frame": "LOCAL_NED"}, {"schema_version": 2},
            {"session": ""}, {"seq": True}, {"capture_mono_ns": 2.5},
            {"position_body_m": [0, 0, 0]}, {"position_body_m": [0, 0, -10]},
            {"position_body_m": [0, 0, 80.01]}, {"position_body_m": [True, 0, 10]},
            {"position_body_m": [0, 0, math.nan]}, {"position_body_m": [0, math.inf, 10]},
            {"position_body_m": [0, 10]}, {"position_body_m": [0, 0, 10**1000]},
            {"reprojection_error_px": -0.1}, {"reprojection_error_px": 2.5001},
            {"reprojection_error_px": math.nan}, {"reprojection_error_px": "0.2"}]
        for change in changes:
            with self.subTest(change=change), self.assertRaises(ValueError):
                LandingBuffer().accept(packet(**change), NOW)

    def test_camera_origin_vector_is_preserved_without_gps(self):
        value = LandingBuffer().accept(packet(position_body_m=[0.3, -0.2, 5.0],
            gps_bias_m=[7, 0], lat_deg=0, lon_deg=0), NOW)
        self.assertEqual(value.position_body_m, (0.3, -0.2, 5.0))
        self.assertAlmostEqual(value.distance_m, math.sqrt(25.13))
        self.assertIsNone(LandingBuffer().latest(NOW))


class LandingPublisherTests(unittest.TestCase):
    def test_exact_fields_units_camera_origin_and_capture_timestamp(self):
        link = publisher()
        value = observation()
        self.assertTrue(link.publish(value, NOW))
        name, args = link.transport._connection.mav.calls[-1]
        self.assertEqual(name, "landing_target_send")
        self.assertEqual(args[0], value.capture_mono_ns // 1000)
        self.assertEqual(args[1:3], (0, 12))
        self.assertAlmostEqual(args[5], math.sqrt(105))
        self.assertEqual(args[8:11], (2.0, -1.0, 10.0))
        self.assertEqual(args[11:], ((0.0, 0.0, 0.0, 0.0), 2, 1))
        self.assertEqual(link.published, 1)

    def test_capture_is_published_once_and_no_source_switch(self):
        link = publisher()
        value = observation()
        self.assertTrue(link.publish(value, NOW))
        self.assertFalse(link.publish(value, NOW + 1))
        self.assertFalse(link.publish(replace(value, session="other", seq=2, capture_mono_ns=NOW), NOW))
        self.assertFalse(link.publish(replace(value, seq=2), NOW))
        self.assertTrue(link.publish(replace(value, seq=2, capture_mono_ns=NOW), NOW))
        self.assertEqual(link.published, 2)

    def test_fresh_fc_does_not_make_stale_observation_fresh(self):
        link = publisher()
        stale = replace(observation(), capture_mono_ns=NOW - 250_000_001)
        self.assertFalse(link.publish(stale, NOW))
        self.assertEqual(link.transport._connection.mav.calls, [])
        self.assertIn("expired", link.last_rejection)

    def test_source_identity_and_fc_type_must_match(self):
        for change in ({"system": 2}, {"component": 191}, {"autopilot": 12}, {"type": 1}):
            with self.subTest(change=change):
                link = publisher(False)
                conn = link.transport._connection
                conn.messages.append(heartbeat(**change))
                conn.messages.extend(Message(kind="PARAM_VALUE", param_id=name, param_value=value)
                    for name, value in DEFAULT_PARAMETERS.items())
                link.transport.poll(NOW)
                self.assertFalse(link.publish(observation(), NOW))
                self.assertEqual(conn.mav.calls, [])

    def test_wrong_fc_parameter_messages_cannot_verify_contract(self):
        link = publisher(False)
        link.transport._connection.messages.append(heartbeat())
        link.transport._connection.messages.extend(Message(kind="PARAM_VALUE", system=2,
            param_id=name, param_value=value) for name, value in DEFAULT_PARAMETERS.items())
        link.transport.poll(NOW)
        self.assertFalse(link.publish(observation(), NOW))
        self.assertEqual(link.transport.parameters, {})

    def test_stale_heartbeat_and_backlogged_rx_withhold_publication(self):
        link = publisher()
        later = NOW + 2_500_000_001
        self.assertFalse(link.publish(replace(observation(), capture_mono_ns=later), later))
        link.transport._connection.messages.extend(heartbeat() for _ in range(2))
        link.transport.poll(later, max_messages=1)
        self.assertFalse(link.publish(replace(observation(), capture_mono_ns=later), later))
        link.transport.poll(later)
        self.assertTrue(link.publish(replace(observation(), capture_mono_ns=later), later))

    def test_every_required_parameter_must_match_and_be_fresh(self):
        for name in DEFAULT_PARAMETERS:
            with self.subTest(name=name):
                link = publisher()
                link.transport.parameters[name] += 0.1
                self.assertFalse(link.publish(observation(), NOW))
                link = publisher()
                link.transport.parameter_received_ns[name] = NOW - 15_000_000_001
                self.assertFalse(link.publish(observation(), NOW))

    def test_disarmed_preview_is_supported_without_any_mode_or_arm_commands(self):
        link = publisher()
        link.transport._connection.messages.append(heartbeat(base_mode=1, custom_mode=0))
        link.transport.poll(NOW)
        link.transport.heartbeat(NOW)
        link.transport.request_parameters(DEFAULT_PARAMETERS)
        self.assertTrue(link.publish(observation(), NOW))
        methods = {name for name, args in link.transport._connection.mav.calls}
        self.assertEqual(methods, {"heartbeat_send", "param_request_read_send", "landing_target_send"})

    def test_mavlink2_is_selected_before_connection_without_mutations(self):
        connection = Connection()
        connection.WIRE_PROTOCOL_VERSION = '2.0'
        selections = []
        fake = SimpleNamespace(set_dialect=lambda name: selections.append(name),
                               mavlink_connection=lambda *a, **kw: connection)
        with patch.dict("sys.modules", {"pymavlink": SimpleNamespace(mavutil=fake)}), patch.dict("os.environ", {}):
            link = LandingPublisher(LandingConfig()).connect()
            self.assertEqual(selections, ["ardupilotmega"])
            self.assertEqual(connection.mav.calls, [])
            link.transport.close()
            self.assertTrue(connection.closed)
        connection.WIRE_PROTOCOL_VERSION = "1.0"
        with patch.dict("sys.modules", {"pymavlink": SimpleNamespace(mavutil=fake)}), patch.dict("os.environ", {}):
            with self.assertRaises(RuntimeError):
                LandingPublisher(LandingConfig()).connect()

    def test_real_pymavlink_connection_and_wire_extensions(self):
        # A local port-zero socket has no peer; no vehicle is contacted. This
        # catches dialect/version mistakes that a fake transport can conceal.
        from pymavlink import mavutil
        previous_dialect = mavutil.mavlink
        link = None
        try:
            with patch.dict('os.environ', {}):
                link = LandingPublisher(LandingConfig(endpoint='udpin:127.0.0.1:0')).connect()
                mav = link.transport._mav()
                message = mav.landing_target_encode(123456, 0, 12, 0., 0., 5., 0., 0.,
                                                   3., 0., 4., (0.,0.,0.,0.), 2, 1)
                encoded = message.pack(mav)
                self.assertEqual(encoded[0], 253)
                decoded = mavutil.mavlink.MAVLink(None).parse_char(encoded)
                self.assertEqual((decoded.x,decoded.y,decoded.z,decoded.position_valid), (3.,0.,4.,1))
        finally:
            if link: link.transport.close()
            mavutil.mavlink = previous_dialect


class LandingConfigTests(unittest.TestCase):
    def test_shipped_config_requires_strict_moving_target_support(self):
        path = Path(__file__).resolve().parents[1] / "tests" / "fixtures" / "landing.toml"
        config = load_config(path)
        self.assertEqual(config.expected_parameters["PLND_OPTIONS"], 1)
        self.assertEqual(config.expected_parameters["PLND_STRICT"], 2)
        self.assertEqual(config.expected_parameters["PLND_LAND_OFS_X"], 20)
        self.assertEqual(config.expected_parameters["PLND_CAM_POS_X"], 0.2)

    def test_unsafe_contract_cannot_be_silently_used(self):
        for change in ({"PLND_ENABLED": 0}, {"PLND_TYPE": 4}, {"PLND_EST_TYPE": 0},
                       {"PLND_OPTIONS": 3}, {"PLND_STRICT": 0}, {"PLND_YAW_ALIGN": 90},
                       {"PLND_ALT_MIN": 0.2}, {"PLND_ALT_MAX": 30}, {"PLND_RET_MAX": 4},
                       {"PLND_TIMEOUT": 10}, {"PLND_XY_DIST_MAX": 0},
                       {"PLND_LAND_OFS_X": 0}, {"PLND_LAG": 0}, {"FOLL_ENABLE": 1}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_parameters({**DEFAULT_PARAMETERS, **change})
        with self.assertRaises(ValueError):
            validate_parameters({"PLND_ENABLED": 1})

    def test_invalid_runtime_and_remote_ipc_configs_fail_closed(self):
        for changes in ({"bind_host": "0.0.0.0"}, {"max_age_s": 1}, {"source_system": 1},
                        {"bind_port": 0}, {"max_distance_m": math.inf}, {"poll_hz": True}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                LandingConfig(**changes)


class LandingUdpTests(unittest.TestCase):
    def test_local_json_replay_corruption_and_queue_gate(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        config = LandingConfig(bind_port=port)
        buffer = LandingBuffer()
        source = LandingUdpSource(config, buffer)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sender.sendto(json.dumps(packet()).encode(), ("127.0.0.1", port))
            deadline = time.monotonic() + 2.0
            while source.accepted == 0 and time.monotonic() < deadline:
                source.poll(NOW, max_packets=1)
                if source.accepted == 0:
                    time.sleep(0.001)
            self.assertFalse(source.drained)
            for payload in (json.dumps(packet()).encode(), b'{"seq":1,"seq":2}',
                            b'{"seq":NaN}', b"x" * 8193):
                sender.sendto(payload, ("127.0.0.1", port))
            while source.rejected < 4 and time.monotonic() < deadline:
                source.poll(NOW)
                if source.rejected < 4:
                    time.sleep(0.001)
            self.assertTrue(source.drained)
            self.assertEqual((source.accepted, source.rejected), (1, 4))
            self.assertEqual(buffer.latest(NOW).seq, 1)
            self.assertIsNone(buffer.latest(NOW + 300_000_000))
        finally:
            sender.close()
            source.close()


if __name__ == "__main__":
    unittest.main()
