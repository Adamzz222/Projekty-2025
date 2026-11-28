import contextlib
import io
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import bridge
from follow_camera import FollowObservations, offset_ne, rotate_body_to_ned
from gepard_follow.config import load_config
from gepard_follow.geofence import WorkAreaConfig, WorkAreaGuard
from gepard_follow.target import TargetBuffer
from pi_telemetry import AircraftPose, PoseHistory, _quaternion


ROOT = Path(__file__).resolve().parents[1]


class Message(SimpleNamespace):
    def get_type(self):
        return self.name


class PoseTests(unittest.TestCase):
    def setUp(self):
        self.hist = PoseHistory()
        self.base = 5_000_000_000
        self.offset = 100_000_000_000
        self.sync()

    def sync(self):
        for i in range(3):
            fc_stamp = self.base - (3 - i) * 50_000_000
            host_stamp = fc_stamp + self.offset
            self.hist.pending_request = host_stamp - 5_000_000
            timesync = Message(name="TIMESYNC", ts1=self.hist.pending_request, tc1=fc_stamp)
            self.hist.ingest(timesync, host_stamp + 5_000_000)
        self.hist.ingest(Message(name="HEARTBEAT", autopilot=3, type=2), self.base + self.offset)

    def sample(self, ms, kind, *, yaw=0, lon=19):
        fc = self.base + ms * 1_000_000
        msg = Message(name=kind, time_boot_ms=(fc // 1_000_000) % 2**32, lat=500000000,
                      lon=round(lon * 1e7), roll=0, pitch=0, yaw=yaw)
        self.hist.ingest(msg, fc + self.offset + 5_000_000)

    def test_brackets_separate_streams_wrap_yaw_and_date_line(self):
        self.sample(0, "ATTITUDE", yaw=math.radians(179))
        self.sample(50, "ATTITUDE", yaw=math.radians(-179))
        self.sample(5, "GLOBAL_POSITION_INT", lon=179.999)
        self.sample(45, "GLOBAL_POSITION_INT", lon=-179.999)
        capture = self.base + self.offset + 25_000_000
        pose = self.hist.at(capture, capture + 45_000_000)
        self.assertAlmostEqual(abs(pose.lon_deg), 180.0)
        self.assertAlmostEqual(rotate_body_to_ned((1, 0, 0), pose.quaternion_frd_to_ned)[0], -1)

    def test_missing_bracket_gap_and_stale_frame(self):
        for kind in ("ATTITUDE", "GLOBAL_POSITION_INT"):
            self.sample(0, kind)
        capture = self.base + self.offset + 25_000_000
        self.assertIsNone(self.hist.at(capture, capture + 10_000_000))
        self.sample(50, "ATTITUDE")
        self.sample(160, "GLOBAL_POSITION_INT")
        self.assertIsNone(self.hist.at(capture, capture + 150_000_000))
        self.assertIsNone(self.hist.at(capture, capture + 250_000_001))

    def test_uint32_boot_rollover(self):
        self.hist = PoseHistory()
        self.base = (2**32 - 10) * 1_000_000
        self.sync()
        for kind in ("GLOBAL_POSITION_INT", "ATTITUDE"):
            self.sample(0, kind)
            self.sample(20, kind)
        capture = self.base + self.offset + 10_000_000
        self.assertIsNotNone(self.hist.at(capture, capture + 20_000_000))

    def test_reboot_clears_both_histories_and_resynchronizes(self):
        for kind in ("ATTITUDE", "GLOBAL_POSITION_INT"):
            self.sample(0, kind)
        self.hist.pending_request = self.base + self.offset + 10_000_000
        self.hist.ingest(Message(name="TIMESYNC", ts1=self.hist.pending_request, tc1=10000),
                         self.hist.pending_request + 4_000_000)
        self.assertFalse(self.hist.attitudes)
        self.assertFalse(self.hist.positions)
        self.assertEqual(len(self.hist.offsets), 1)

    def test_unmatched_or_slow_clock_replies_and_duplicate_pose_do_not_refresh(self):
        count = len(self.hist.offsets)
        self.hist.pending_request = self.base
        for target, sent, rtt in ((255, self.base, 1), (0, self.base - 3, 10), (0, self.base, 30_000_001)):
            self.hist.ingest(Message(name="TIMESYNC", tc1=1234, ts1=sent, target_system=target),
                             self.base + rtt)
        self.assertEqual(len(self.hist.offsets), count)
        self.sample(0, "ATTITUDE")
        self.sample(0, "ATTITUDE", yaw=1)
        self.sample(-10, "ATTITUDE", yaw=1)
        self.assertEqual(len(self.hist.attitudes), 1)

    def test_wrong_heartbeat_and_expired_clock(self):
        for kind in ("ATTITUDE", "GLOBAL_POSITION_INT"):
            self.sample(0, kind)
        now = self.base + self.offset
        self.assertIsNotNone(self.hist.at(now, now))
        self.hist.ingest(Message(name="HEARTBEAT", autopilot=3, type=1), now)
        self.assertIsNone(self.hist.at(now, now))
        self.assertIsNone(self.hist._offset(now + 3_000_000_000))


class FollowCameraTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(ROOT / "config/follow.toml")
        self.source = FollowObservations(self.cfg, 180.25)
        # The drone points east. Body-right is south, body-forward is east.
        self.pose = AircraftPose(50.0, 19.0, _quaternion(0.0, 0.0, math.pi / 2))

    def test_visual_target_and_reverse_preserve_nose_heading_and_field_altitude(self):
        buf = TargetBuffer(self.cfg.target_id, .25, 0, 13.0, 4.0)
        for i in range(61):
            capture = 1_000_000_000 + i * 50_000_000
            # Measured board moves backwards at 2 m/s, nose points body forward.
            packet = self.source.packet(capture, capture + 10_000_000, self.pose,
                                        (8 - i * .1, 2, 30), (1, 0, 0))
            if packet is not None:
                target = buf.accept(packet, capture + 10_000_000)
        self.assertEqual(target.alt_msl_m, 180.25)
        self.assertAlmostEqual(target.heading_rad, math.pi / 2, places=5)
        self.assertLess(target.velocity_ned_mps[1], -1.5)
        guard = WorkAreaGuard(WorkAreaConfig(origin_lat_deg=50.0, origin_lon_deg=19.0))
        n, e = guard.local_ne(target.lat_deg, target.lon_deg)
        self.assertAlmostEqual(n, -2, delta=.1)
        self.assertAlmostEqual(e, 2, delta=.2)
        self.assertEqual(target.capture_mono_ns, capture)

    def test_geodesic_inverse_on_date_line(self):
        lat, lon = 50.0, 179.9999
        result = offset_ne(lat, lon, 5.0, 50.0)
        self.assertLess(result[1], 0)
        guard = WorkAreaGuard(WorkAreaConfig(origin_lat_deg=lat, origin_lon_deg=lon))
        n, e = guard.local_ne(*result)
        self.assertAlmostEqual(n, 5.0)
        self.assertAlmostEqual(e, 50.0)

    def test_stale_missing_pose_no_horizontal_heading_and_above_horizon(self):
        cases = [(250_000_001, self.pose, (0, 0, 1), (1, 0, 0)),
                 (0, None, (0, 0, 1), (1, 0, 0)),
                 (0, self.pose, (0, 0, -1), (1, 0, 0)),
                 (0, self.pose, (0, 0, 30), (0, 0, 1))]
        for age, pose, board, nose in cases:
            self.assertIsNone(self.source.packet(1, 1 + age, pose, board, nose))
        self.assertEqual(self.source.seq, 0)


class DispatchTests(unittest.TestCase):
    def test_both_profiles_default_to_dry_run(self):
        for name, module in (("follow", bridge.follow), ("landing", bridge.landing)):
            with patch.object(module, "run", return_value=0) as run:
                self.assertEqual(bridge.main([name, "--duration", ".1"]), 0)
                self.assertEqual(run.call_args.kwargs, {"dry_run": True, "duration": .1})

    def test_check_and_unconfigured_work_area_do_not_connect(self):
        with contextlib.redirect_stdout(io.StringIO()), patch.object(bridge.follow, "run") as run:
            self.assertEqual(bridge.main(["follow", "--check"]), 0)
            self.assertEqual(bridge.main(["follow", "--live"]), 1)
            run.assert_not_called()

    def test_landing_live_opt_in_uses_existing_controller(self):
        with patch.object(bridge.landing, "run", return_value=0) as run:
            self.assertEqual(bridge.main(["landing", "--live"]), 0)
            self.assertFalse(run.call_args.kwargs["dry_run"])


if __name__ == "__main__":
    unittest.main()
