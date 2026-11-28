"""Actual C++ -> UDP -> Python contract tests; no FC, MAVLink or flight commands.

Linux/WSL only. Install g++ and nlohmann-json3-dev to enable these tests. The
producer is built in a temporary directory and uses a fresh loopback UDP port.
"""

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

from gepard_follow.target import TargetBuffer
from gepard_follow.udp_source import UdpSource


@unittest.skipUnless(sys.platform.startswith("linux"), "C++ sink uses Linux/POSIX")
class CppUdpIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("g++")
        if compiler is None:
            raise unittest.SkipTest("g++ is required for the C++ UDP roundtrip")
        probe = subprocess.run(
            [compiler, "-std=c++17", "-x", "c++", "-E", "-"],
            input="#include <nlohmann/json.hpp>\n", text=True,
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, check=False)
        if probe.returncode:
            raise unittest.SkipTest("nlohmann-json3-dev is required for the C++ UDP roundtrip")
        cls.temp = tempfile.TemporaryDirectory(prefix="gepard-follow-udp-test-")
        cls.addClassCleanup(cls.temp.cleanup)
        module = Path(__file__).resolve().parents[1]
        cls.producer = Path(cls.temp.name) / "udp_target_sender"
        subprocess.run(
            [compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
             "-I", str(module / "integration"),
             str(module / "tests" / "fixtures" / "udp_target_sender.cpp"),
             "-o", str(cls.producer)],
            capture_output=True, text=True, check=True, timeout=60)

    def setUp(self):
        self.buffer = TargetBuffer("car-1")
        self.source = UdpSource("127.0.0.1", 0, self.buffer)
        self.addCleanup(self.source.close)
        self.port = self.source.sock.getsockname()[1]

    def send(self, mode="full"):
        result = subprocess.run(
            [str(self.producer), str(self.port), mode],
            capture_output=True, text=True, check=True, timeout=5)
        return int(result.stdout) if result.stdout.strip() else None

    def test_full_observation_crosses_language_boundary_without_axis_or_time_changes(self):
        before = time.monotonic_ns()
        capture = self.send()
        now = time.monotonic_ns()
        target = self.source.poll(now)
        self.assertIsNotNone(target)
        self.assertEqual(self.source.rejected, 0)
        self.assertEqual(target.capture_mono_ns, capture)
        self.assertLessEqual(before, capture)
        self.assertLessEqual(capture, now)
        self.assertEqual(target.received_mono_ns, now)
        self.assertEqual(target.session, "cpp-roundtrip-session")
        self.assertEqual(target.seq, 7)
        self.assertEqual(target.target_id, "car-1")
        self.assertEqual((target.lat_deg, target.lon_deg, target.alt_msl_m),
                         (50.1234567, 19.2345678, 213.25))
        self.assertEqual(target.velocity_ned_mps, (3.0, -2.0, 0.5))
        self.assertEqual(target.acceleration_ned_mps, (0.5, -0.25, 0.125))
        self.assertEqual(target.heading_rad, 1.25)
        self.assertEqual(target.position_covariance_m2, (1.0, 2.0, 3.0))

    def test_optional_estimates_are_absent_when_sender_has_none(self):
        self.send("minimal")
        target = self.source.poll(time.monotonic_ns())
        self.assertIsNotNone(target)
        self.assertIsNone(target.acceleration_ned_mps)
        self.assertIsNone(target.heading_rad)
        self.assertIsNone(target.position_covariance_m2)

    def test_duplicate_datagram_does_not_refresh_measurement(self):
        capture = self.send("duplicate")
        target = self.source.poll(time.monotonic_ns())
        self.assertIsNotNone(target)
        self.assertEqual(target.capture_mono_ns, capture)
        self.assertEqual(target.seq, 7)
        self.assertEqual(self.source.rejected, 1)
        self.assertIn("seq must strictly increase", self.source.last_error)
        self.assertIsNone(self.buffer.latest(capture + 300_000_001))

    def test_expired_capture_is_not_restamped_by_cpp_sink(self):
        capture = self.send("expired")
        now = time.monotonic_ns()
        self.assertGreater(now - capture, 300_000_000)
        self.assertIsNone(self.source.poll(now))
        self.assertEqual(self.source.rejected, 1)
        self.assertIn("expired", self.source.last_error)

    def test_invalid_cpp_observation_is_rejected_before_sending(self):
        self.send("invalid")
        self.assertIsNone(self.source.poll(time.monotonic_ns()))
        self.assertEqual(self.source.rejected, 0)

    def test_cpp_sink_rejects_alternative_loopback_host(self):
        self.send("invalid_host")
        self.assertIsNone(self.source.poll(time.monotonic_ns()))
        self.assertEqual(self.source.rejected, 0)


if __name__ == "__main__":
    unittest.main()
