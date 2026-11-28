"""Regression for a tolerated observation timestamp that has not arrived yet."""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from gepard_follow import app


class RuntimeTests(unittest.TestCase):
    def test_future_capture_waits_one_control_tick_without_latching_stop(self):
        cfg = app.load_config(Path(__file__).resolve().parents[1] / "tests" / "fixtures" / "sim.toml")
        self.assertEqual(cfg.control_hz, 50)
        clock = [10.0]
        def sleep(seconds):
            clock[0] = round(clock[0] + seconds, 9)
        fake_time = SimpleNamespace(monotonic=lambda: clock[0], sleep=sleep,
                                    monotonic_ns=lambda: round(clock[0] * 1e9))
        packet = dict(schema_version=1, session="future", seq=1, target_id=cfg.target_id,
                      capture_mono_ns=10_010_000_000, lat_deg=52, lon_deg=21,
                      alt_msl_m=120, velocity_ned_mps=[0, 0, 0], heading_rad=0)
        def source_factory(host, port, buffer):
            source = Mock(rejected=0, last_error="")
            source.poll.side_effect = lambda now: (buffer.accept(packet, now)
                if source.poll.call_count == 1 else buffer.latest(now))
            return source
        link, journal, supervisor = Mock(), Mock(path="mock.csv"), app.Supervisor()
        link.poll.side_effect = lambda now: SimpleNamespace(position_ns=now, mode=5, armed=True)
        link.parameters_match.return_value = link.heartbeat_fresh.return_value = True
        link.send_target.return_value = True
        with patch.object(app, "time", fake_time), patch.object(app, "Journal", return_value=journal), \
             patch.object(app, "UdpSource", side_effect=source_factory), \
             patch.object(app, "Supervisor", return_value=supervisor), \
             patch("gepard_follow.mavlink_link.MavlinkLink", return_value=link), patch("builtins.print"):
            self.assertEqual(app.run(cfg, duration=0.06), 0)
        link.send_target.assert_called_once()
        self.assertEqual(link.send_target.call_args.args[1], 10_020_000_000)
        self.assertEqual([call.args[5] for call in journal.write.call_args_list],
                         ["WAIT_CAPTURE_TIME", "FOLLOW_TARGET"])
        self.assertEqual(supervisor.stop_reason, "")
        link.request_hold.assert_not_called()
