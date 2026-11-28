import math
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

from gepard_follow.config import load_config
from gepard_follow.geofence import WorkAreaConfig, WorkAreaGuard
from gepard_follow.safety import Supervisor

ROOT = Path(__file__).resolve().parents[1]
PARAMS = {'FOLL_OFS_TYPE': 1, 'FOLL_OFS_X': -6., 'FOLL_OFS_Y': 0.}


def point(north, east, velocity=(0., 0., 0.), heading=0.):
    distance, bearing = math.hypot(north, east), math.atan2(east, north)
    angular = distance / 6378100.
    latitude = math.asin(math.sin(angular) * math.cos(bearing))
    longitude = math.atan2(math.sin(bearing) * math.sin(angular), math.cos(angular))
    return SimpleNamespace(lat_deg=math.degrees(latitude), lon_deg=math.degrees(longitude),
                           velocity_ned_mps=velocity, heading_rad=heading)


class WorkAreaTests(unittest.TestCase):
    def setUp(self):
        self.guard = WorkAreaGuard(WorkAreaConfig(enabled=True, north_min_m=-50,
            north_max_m=50, east_min_m=-50, east_max_m=50))

    def test_disabled_profile_needs_no_telemetry(self):
        self.assertTrue(WorkAreaGuard(WorkAreaConfig()).evaluate(None, None, {}).allowed)
        self.assertFalse(self.guard.evaluate(None, None, PARAMS).allowed)
        self.assertFalse(load_config(ROOT/'tests/fixtures/sim.toml').work_area.enabled)
        self.assertTrue(load_config(ROOT/'tests/fixtures/sim-topdown.toml').work_area.enabled)

    def test_brakes_before_outward_boundary_with_diagonal_speed(self):
        outward = self.guard.evaluate(point(39, 0, (4., 3., 0.)), point(20, 0), PARAMS)
        self.assertFalse(outward.allowed)
        self.assertEqual(outward.boundary, 'north')
        self.assertAlmostEqual(outward.clearance_m, 11, places=6)
        self.assertAlmostEqual(outward.required_clearance_m, 5+4*(.7+5/3), places=6)
        self.assertIn('braking reserve', outward.reason)

    def test_inward_and_tangential_motion_remain_permitted(self):
        for velocity in ((-4., 0., 0.), (0., 4., 0.)):
            with self.subTest(velocity=velocity):
                self.assertTrue(self.guard.evaluate(point(39, 0, velocity), point(20, 0), PARAMS).allowed)

    def test_telemetry_age_increases_stopping_reserve(self):
        own, target = point(36, 0, (4., 0., 0.)), point(20, 0)
        self.assertTrue(self.guard.evaluate(own, target, PARAMS).allowed)
        old = self.guard.evaluate(own, target, PARAMS, position_age_s=.8)
        self.assertFalse(old.allowed)
        self.assertIn('braking reserve', old.reason)

    def test_own_position_outside_even_when_moving_inward(self):
        decision = self.guard.evaluate(point(51, 0, (-4., 0., 0.)), point(20, 0), PARAMS)
        self.assertFalse(decision.allowed)
        self.assertIn('drone outside', decision.reason)

    def test_target_and_rotated_follow_point_must_remain_inside(self):
        decision = self.guard.evaluate(point(0, 0), point(46, 0), PARAMS)
        self.assertFalse(decision.allowed)
        self.assertIn('target outside', decision.reason)
        decision = self.guard.evaluate(point(0, 0), point(0, -42, heading=math.pi/2), PARAMS)
        self.assertFalse(decision.allowed)
        self.assertIn('FOLLOW point', decision.reason)
        self.assertAlmostEqual(decision.desired_east_m, -48)

    def test_invalid_input_cannot_bypass_guard(self):
        for own in (point(float('nan'), 0), point(0, 0, (float('inf'), 0., 0.))):
            self.assertFalse(self.guard.evaluate(own, point(0, 0), PARAMS).allowed)
        self.assertFalse(self.guard.evaluate(point(0, 0), point(0, 0, heading=None), PARAMS).allowed)

    def test_strict_config_rejects_ambiguous_or_impossible_area(self):
        for kwargs in ({'enabled': 1}, {'margin_m': 0}, {'braking_deceleration_mps2': 0},
                       {'north_min_m': 2, 'north_max_m': 3}, {'east_max_m': float('nan')},
                       {'origin_lat_deg': 90}, {'reaction_time_s': True}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                WorkAreaConfig(**kwargs)
        text = (ROOT/'tests/fixtures/sim-topdown.toml').read_text()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'test.toml'
            for invalid in (text.replace('margin_m = 5.0', 'margin_typo = 5.0'),
                            text.replace('origin_lat_deg = 50.0\n', '')):
                path.write_text(invalid)
                with self.assertRaises(ValueError):
                    load_config(path)

    def test_first_follow_transition_honors_area_latch_and_never_auto_resumes(self):
        supervisor = Supervisor()
        healthy = dict(target_ok=True, heartbeat_ok=True, telemetry_ok=True, parameters_ok=True, armed=True)
        self.assertEqual(supervisor.step(mode=4, **healthy).state, 'READY')
        supervisor.stop('work area: braking reserve at north boundary')
        self.assertTrue(supervisor.step(mode=23, **healthy).request_hold)
        self.assertEqual(supervisor.step(mode=5, **healthy).state, 'HOLD')
        self.assertTrue(supervisor.step(mode=23, **healthy).request_hold)


if __name__ == '__main__':
    unittest.main()
