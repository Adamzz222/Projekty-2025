"""Configuration/CLI checks and real loopback UDP input; no aircraft connection."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import select
import socket
import tempfile
import unittest
from unittest.mock import patch

from gepard_follow.app import main
from gepard_follow.config import load_config
from gepard_follow.target import TargetBuffer
from gepard_follow.udp_source import UdpSource
from tools.sitl_link_proxy import SITLProxy


PARAMETERS = """[fc_parameters]
FOLL_ENABLE = 1
FOLL_SYSID = 42
FOLL_OFS_TYPE = 1
FOLL_OFS_X = -15
FOLL_OFS_Y = 0
FOLL_OFS_Z = -10
FOLL_ALT_TYPE = 0
FOLL_TIMEOUT = 0.5
"""
NOW = 10_000_000_000


def packet(**changes):
    value = dict(schema_version=1, session="test-session", seq=1, target_id="car-1",
                 capture_mono_ns=NOW, lat_deg=52.0, lon_deg=21.0, alt_msl_m=120.0,
                 velocity_ned_mps=[2.0, 0.0, 0.0], heading_rad=0.0)
    value.update(changes)
    return value


class ConfigTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / "follow.toml"

    def config(self, extra="", parameters=PARAMETERS):
        self.path.write_text(parameters + "\n" + extra, encoding="utf-8")
        return load_config(self.path)

    def test_defaults_and_explicit_fc_contract(self):
        cfg = self.config()
        self.assertEqual(cfg.source_system, 42)
        self.assertEqual(cfg.bind_host, "127.0.0.1")
        self.assertEqual(cfg.expected_params["FOLL_OFS_Z"], -10)
        self.assertEqual(cfg.expected_params["FOLL_ALT_TYPE"], 0)
        self.assertEqual(cfg.expected_params["FOLL_TIMEOUT"], 0.5)

    def test_unknown_sections_keys_and_invalid_tables_are_rejected(self):
        for text in (
            '[unsupported]\nflag = 1', '[source]\nmax_gae_s = 0.2',
            '[safety]\nignore_failures = true', '[runtime]\narm = true',
            '[mavlink]\npassword = "not-supported"',
        ):
            with self.subTest(text=text), self.assertRaises(ValueError):
                self.config(text)
        with self.assertRaises(ValueError):
            self.config(parameters='source = "invalid"\n' + PARAMETERS)

    def test_numeric_safety_values_reject_nan_inf_zero_negative_bool_and_string(self):
        for section, name in (("source", "max_age_s"), ("source", "max_speed_mps"),
                              ("source", "max_acceleration_mps2"),
                              ("safety", "heartbeat_timeout_s"), ("safety", "hold_retry_s"),
                              ("runtime", "publish_hz"), ("runtime", "control_hz")):
            for value in ("nan", "inf", "-inf", "0", "-1", "true", '"1"'):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    self.config(f"[{section}]\n{name} = {value}")

    def test_port_ids_and_baud_require_integer_ranges(self):
        for section, key, value in (
            ("mavlink", "source_system", "true"), ("mavlink", "source_system", "42.0"),
            ("mavlink", "source_system", "256"), ("mavlink", "fc_component", "0"),
            ("mavlink", "baud", "-1"), ("source", "bind_port", "65536"),
            ("source", "bind_port", '"15151"'), ("source", "bind_port", "0"),
        ):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                self.config(f"[{section}]\n{key} = {value}")

    def test_follow_contract_requires_all_offsets_and_matching_source(self):
        for old, new in (("FOLL_OFS_Z = -10\n", ""), ("FOLL_ENABLE = 1", "FOLL_ENABLE = 0"),
                         ("FOLL_SYSID = 42", "FOLL_SYSID = 1"),
                         ("FOLL_ALT_TYPE = 0", "FOLL_ALT_TYPE = 1"),
                         ("FOLL_OFS_TYPE = 1", "FOLL_OFS_TYPE = 2"),
                         ("FOLL_OFS_X = -15", "FOLL_OFS_X = nan"),
                         ("FOLL_OFS_Y = 0", "FOLL_OFS_Y = false")):
            with self.subTest(old=old, new=new), self.assertRaises(ValueError):
                self.config(parameters=PARAMETERS.replace(old, new))

    def test_future_skew_and_loop_rates_are_consistent(self):
        for text in ('[source]\nmax_future_skew_s = 0.4',
                     '[source]\nmax_future_skew_s = nan',
                     '[source]\nmax_future_skew_s = -0.1',
                     '[runtime]\npublish_hz = 51',
                     '[runtime]\npublish_hz = 20\ncontrol_hz = 10',
                     '[runtime]\ncontrol_hz = 201'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                self.config(text)

    def test_follow_timeout_is_required_and_matches_publish_rate(self):
        with self.assertRaises(ValueError):
            self.config(parameters=PARAMETERS.replace("FOLL_TIMEOUT = 0.5\n", ""))
        for value in ("0", "-1", "0.1", "1.01", "nan", "inf", "true"):
            with self.subTest(timeout=value), self.assertRaises(ValueError):
                self.config(parameters=PARAMETERS.replace("FOLL_TIMEOUT = 0.5", f"FOLL_TIMEOUT = {value}"))
        for value in ("0.2", "1.0"):
            self.config(parameters=PARAMETERS.replace("FOLL_TIMEOUT = 0.5", f"FOLL_TIMEOUT = {value}"))
        with self.assertRaises(ValueError):
            self.config('[runtime]\npublish_hz = 2')

    def test_nonlocal_target_source_is_rejected(self):
        for host in ("0.0.0.0", "192.168.1.10", "8.8.8.8"):
            with self.subTest(host=host), self.assertRaises(ValueError):
                self.config(f'[source]\nbind_host = "{host}"')

    def test_source_host_must_be_string_supported_by_udp_source(self):
        # AF_INET input cannot bind IPv6; integer IP representations are not
        # socket host strings even though ipaddress.ip_address accepts them.
        for value in ('"::1"', "2130706433"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.config(f"[source]\nbind_host = {value}")

    def test_check_never_enters_runtime(self):
        self.config()
        with patch("gepard_follow.app.run") as run, redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--config", str(self.path), "--check"]), 0)
            run.assert_not_called()

    def test_invalid_duration_never_enters_runtime(self):
        self.config()
        for duration in ("0", "-1", "nan", "inf", "-inf"):
            with self.subTest(duration=duration):
                with patch("gepard_follow.app.run") as run, redirect_stdout(io.StringIO()):
                    self.assertEqual(main(["--config", str(self.path), f"--duration={duration}"]), 1)
                    run.assert_not_called()


class UdpSourceTests(unittest.TestCase):
    def setUp(self):
        self.source = UdpSource("127.0.0.1", 0, TargetBuffer("car-1", max_age_s=0.3))
        self.addCleanup(self.source.close)
        self.sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.sender.close)
        self.address = self.source.sock.getsockname()

    def send(self, value):
        raw = value if isinstance(value, bytes) else json.dumps(value).encode("utf-8")
        self.sender.sendto(raw, self.address)
        readable, _, _ = select.select([self.source.sock], [], [], 0.5)
        self.assertTrue(readable, "loopback packet was not received")

    def test_ephemeral_loopback_receives_actual_target(self):
        self.assertGreater(self.address[1], 0)
        self.send(packet())
        target = self.source.poll(NOW)
        self.assertEqual(target.target_id, "car-1")
        self.assertEqual(target.velocity_ned_mps, (2.0, 0.0, 0.0))
        self.assertEqual(target.capture_mono_ns, NOW)
        self.assertEqual(self.source.rejected, 0)

    def test_invalid_packets_do_not_refresh_sample_or_extend_expiry(self):
        self.send(packet())
        original = self.source.poll(NOW)
        for invalid in (b"{broken", b"\xff", b"[]", b"x" * 4097,
                        packet(seq=2, velocity_ned_mps=[float("nan"), 0, 0]),
                        packet(seq=2, target_id="other-car")):
            self.send(invalid)
            self.assertIs(self.source.poll(NOW + 100_000_000), original)
        self.assertEqual(self.source.rejected, 6)
        self.assertTrue(self.source.last_error)
        self.assertIsNone(self.source.poll(NOW + 300_000_001))

    def test_replay_cannot_replace_latest_even_with_new_arrival_time(self):
        self.send(packet(seq=2))
        original = self.source.poll(NOW)
        self.send(packet(seq=1, capture_mono_ns=NOW + 10_000_000))
        self.assertIs(self.source.poll(NOW + 10_000_000), original)
        self.assertEqual(self.source.rejected, 1)

    def test_burst_retains_latest_sequence_in_same_session(self):
        for seq in range(1, 5):
            self.send(packet(seq=seq, capture_mono_ns=NOW + seq * 1_000_000))
        latest = self.source.poll(NOW + 4_000_000)
        self.assertEqual(latest.seq, 4)
        self.assertEqual(latest.capture_mono_ns, NOW + 4_000_000)
        self.assertEqual(self.source.rejected, 0)


class SITLProxyTests(unittest.TestCase):
    def test_forwards_both_directions_then_cuts_both_connections(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.addCleanup(listener.close)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        listener.settimeout(1.0)
        with SITLProxy(listener.getsockname()[1]) as proxy:
            client = socket.create_connection(("127.0.0.1", proxy.port), timeout=1.0)
            self.addCleanup(client.close)
            upstream, address = listener.accept()
            self.addCleanup(upstream.close)
            upstream.settimeout(1.0)
            self.assertEqual(address[0], "127.0.0.1")
            self.assertTrue(proxy.connected.wait(1.0))
            client.sendall(b"to-sitl\x00\xff")
            self.assertEqual(upstream.recv(1024), b"to-sitl\x00\xff")
            upstream.sendall(b"from-sitl\xfe\x00")
            self.assertEqual(client.recv(1024), b"from-sitl\xfe\x00")
            proxy.cut()
            self.assertFalse(proxy._thread.is_alive())
            self.assertIsNone(proxy.error)
            for endpoint in (client, upstream):
                try:
                    self.assertEqual(endpoint.recv(1), b"")
                except ConnectionResetError:
                    pass  # Windows may report reset instead of EOF on shutdown.
        proxy.close()  # Idempotent after cut and context exit.

    def test_idle_proxy_closes_without_waiting_for_a_client(self):
        proxy = SITLProxy(5760).start()
        self.addCleanup(proxy.close)
        port = proxy.port
        proxy.cut()
        self.assertFalse(proxy._thread.is_alive())
        with self.assertRaises(OSError):
            socket.create_connection(("127.0.0.1", port), timeout=0.2)
        with self.assertRaises(RuntimeError):
            proxy.start()


if __name__ == "__main__":
    unittest.main()
