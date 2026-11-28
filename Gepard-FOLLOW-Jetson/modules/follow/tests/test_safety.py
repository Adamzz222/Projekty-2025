import unittest
from gepard_follow.safety import Supervisor


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.s = Supervisor()
        self.inputs = dict(target_ok=True, heartbeat_ok=True, telemetry_ok=True,
                           parameters_ok=True, mode=5, armed=True)

    def tick(self, **kw):
        self.inputs.update(kw)
        return self.s.step(**self.inputs)

    def start(self):
        self.assertEqual(self.tick().state, "READY")
        self.assertEqual(self.tick(mode=23).state, "FOLLOWING")

    def test_missing_source_never_starts(self):
        d = self.tick(target_ok=False)
        self.assertFalse(d.publish)
        self.assertFalse(d.request_hold)

    def test_loss_stops_and_cannot_reacquire_without_restart(self):
        self.start()
        d = self.tick(target_ok=False)
        self.assertTrue(d.request_hold)
        self.assertFalse(d.publish)
        self.assertFalse(self.tick(target_ok=True).publish)
        self.assertEqual(self.tick(mode=5).state, "HOLD")
        self.assertFalse(self.tick(mode=23).publish)

    def test_fc_link_loss_then_recovery_requests_stop(self):
        self.start()
        d = self.tick(heartbeat_ok=False)
        self.assertEqual(d.state, "FAILSAFE")
        self.assertFalse(d.request_hold)
        self.assertTrue(self.tick(heartbeat_ok=True).request_hold)

    def test_stale_position_with_live_heartbeat_requests_hold(self):
        self.start()
        self.assertTrue(self.tick(telemetry_ok=False).request_hold)

    def test_manual_takeover_is_latched(self):
        self.start()
        self.assertEqual(self.tick(mode=2).state, "MANUAL")
        self.assertFalse(self.tick(mode=23).publish)
        self.assertFalse(self.tick(target_ok=False).request_hold)

    def test_manual_takeover_after_target_loss_is_latched(self):
        self.start()
        self.assertTrue(self.tick(target_ok=False).request_hold)
        self.assertEqual(self.tick(mode=2).state, "MANUAL")
        self.assertTrue(self.s.pilot_takeover)
        decision = self.tick(mode=23, target_ok=True)
        self.assertEqual(decision.state, "MANUAL")
        self.assertFalse(decision.publish)
        self.assertFalse(decision.request_hold)

    def test_disarm_after_target_loss_is_latched(self):
        self.start()
        self.assertTrue(self.tick(target_ok=False).request_hold)
        self.assertEqual(self.tick(armed=False).state, "MANUAL")
        self.assertTrue(self.s.pilot_takeover)
        decision = self.tick(mode=23, armed=True, target_ok=True)
        self.assertEqual(decision.state, "MANUAL")
        self.assertFalse(decision.publish)
        self.assertFalse(decision.request_hold)

    def test_loiter_after_stop_acknowledges_hold_without_pilot_takeover(self):
        self.start()
        self.assertTrue(self.tick(target_ok=False).request_hold)
        self.assertEqual(self.tick(mode=5).state, "HOLD")
        self.assertFalse(self.s.pilot_takeover)
        decision = self.tick(mode=23, target_ok=True)
        self.assertFalse(decision.publish)
        self.assertTrue(decision.request_hold)

    def test_parameter_change_is_stop_condition(self):
        self.start()
        self.assertTrue(self.tick(parameters_ok=False).request_hold)

    def test_ready_then_follow_with_missing_source_stops(self):
        self.tick()
        self.assertTrue(self.tick(mode=23, target_ok=False).request_hold)

    def test_disarmed_never_gets_hold_command(self):
        self.start()
        self.assertFalse(self.tick(armed=False).request_hold)
