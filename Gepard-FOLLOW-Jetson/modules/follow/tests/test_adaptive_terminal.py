"""Regression cases from the clean 45-degree and worn-marker flight failures.

The projected corners come from the actual single-code size and nominal camera
intrinsics. No simulated target coordinates enter the controller under test.
"""
import math
import unittest

import test_terminal_landing as helpers
from gepard_landing.rtl_policy import LAND, RTL, ModeRequest, RtlPolicyConfig
from gepard_landing.terminal import CenteringLandingPolicy, GUIDED, TerminalConfig


def projected_bounds(camera_height_m, rotation_deg=0):
    """64 cm planar square, 1920x1200 sensor, fx=fy=960, centred nadir view."""
    angle = math.radians(rotation_deg)
    points = []
    for x, y in ((-.32, -.32), (.32, -.32), (.32, .32), (-.32, .32)):
        right = x*math.cos(angle)-y*math.sin(angle)
        down = x*math.sin(angle)+y*math.cos(angle)
        points.append((.5+960*right/camera_height_m/1920,
                       .5+960*down/camera_height_m/1200))
    return min(p[0] for p in points), min(p[1] for p in points), \
        max(p[0] for p in points), max(p[1] for p in points)


class AdaptiveTerminalTests(unittest.TestCase):
    # Reuse only setup/timing helpers, avoiding inheritance of the old test set.
    setUp = helpers.TerminalPolicyTests.setUp
    tick = helpers.TerminalPolicyTests.tick
    align = helpers.TerminalPolicyTests.align
    descend = helpers.TerminalPolicyTests.descend

    def projected_descent(self, rotation_deg):
        self.descend()
        height = 1.5
        while height > .70:
            height -= .0125
            bounds = projected_bounds(height-.15, rotation_deg)
            request = self.tick(height=height, bounds=bounds, velocity=(0., 0., .25))
            if self.policy.state == 'COMMIT_REQUESTED':
                self.assertEqual(request, ModeRequest(LAND, (GUIDED,)))
                return height-.15, bounds
            self.assertEqual(self.policy.state, 'DESCEND')
        self.fail('No terminal LAND request before the complete code leaves the frame')

    def test_guided_handoff_at_three_metres_still_aligns_at_one_and_half(self):
        self.assertEqual(self.tick(0, mode=RTL, height=4.), ModeRequest(LAND, (RTL,)))
        self.assertIsNone(self.tick(.1, mode=LAND, height=3.01))
        self.assertEqual(self.policy.state, 'TRACKING')
        self.assertEqual(self.tick(.2, mode=LAND, height=3.), ModeRequest(GUIDED, (LAND,)))
        self.assertIsNone(self.policy.velocity_ned_mps)
        self.tick(.3, mode=GUIDED, height=3.)
        self.assertEqual(self.policy.state, 'ALIGN')
        self.assertEqual(self.policy.alignment_height_m, 1.5)
        self.assertLessEqual(self.policy.velocity_ned_mps[2], .15)
        self.assertFalse(self.policy.stability_gates['height'])
        self.assertEqual(self.policy.stable_for_s, 0.)

    def test_early_guided_entry_does_not_descend_with_target_off_centre(self):
        bounds = (.51, .35, .77, .65)
        self.tick(0, mode=RTL, height=4.)
        self.tick(.1, mode=LAND, height=3., bounds=bounds)
        for index in range(65):
            self.tick(.2+index*.05, height=3., bounds=bounds)
            self.assertEqual(self.policy.state, 'ALIGN')
            self.assertFalse(self.policy.stability_gates['center'])
            self.assertLessEqual(self.policy.velocity_ned_mps[2], 0.)
        self.assertEqual(self.policy.stable_for_s, 0.)

    def test_rotated_square_commits_while_all_corners_remain_in_frame(self):
        aligned_height, aligned_bounds = self.projected_descent(0.)
        self.setUp()
        rotated_height, rotated_bounds = self.projected_descent(45.)
        self.assertTrue(.63 <= aligned_height <= .66)
        self.assertTrue(.83 <= rotated_height <= .88)
        self.assertGreater(rotated_height, aligned_height+.15)
        for bounds in (aligned_bounds, rotated_bounds):
            margin = min(bounds[0], bounds[1], 1-bounds[2], 1-bounds[3])
            self.assertGreater(margin, .065)
        # The failure this prevents: at the old .65 m threshold the diagonal
        # is already outside the sensor, despite perfect XY centring.
        old_bounds = projected_bounds(.65, 45.)
        self.assertLess(old_bounds[1], 0.)
        self.assertGreater(old_bounds[3], 1.)

    def test_large_centre_bounds_cannot_authorize_commit_above_absolute_cap(self):
        self.descend()
        for _ in range(16):
            request = self.tick(height=1.35, bounds=(.01, .01, .99, .99), velocity=(0., 0., .25))
            self.assertIsNone(request)
            self.assertEqual(self.policy.state, 'DESCEND')
        self.assertGreater(self.policy.camera_down_m, .9)

    def test_margin_trigger_never_bypasses_horizontal_stability(self):
        self.descend()
        # A very low marker with little margin still needs actual centring.
        request = self.tick(height=.99, bounds=(.19, .11, .99, .91), velocity=(0., 0., .25))
        self.assertIsNone(request)
        self.assertEqual(self.policy.state, 'ALIGN')
        self.assertFalse(self.policy.stability_gates['center'])
        self.assertEqual(self.policy.stable_for_s, 0.)
        self.assertLessEqual(self.policy.velocity_ned_mps[2], 0.)

    def test_bad_or_clipped_bounds_cannot_create_a_final_land_request(self):
        bad_bounds = (None, (float('nan'), .2, .8, .8), (.7, .2, .3, .8),
                      (-.01, .2, .8, .8), (.2, .2, 1.01, .8))
        for bounds in bad_bounds:
            with self.subTest(bounds=bounds):
                self.setUp()
                self.descend()
                before = self.policy.last_visual_fc_boot_ms
                request = self.tick(height=.75, bounds=bounds, velocity=(0., 0., .25))
                self.assertIsNone(request)
                self.assertEqual(self.policy.state, 'DESCEND')
                self.assertEqual(self.policy.last_visual_fc_boot_ms, before)
                self.assertGreater(self.policy.camera_down_m, .9)
        for bounds in ((0., .1, 1., .9), (.1, 0., .9, 1.)):
            with self.subTest(clipped=bounds):
                self.setUp()
                self.descend()
                for _ in range(14):
                    request = self.tick(height=.75, bounds=bounds, velocity=(0., 0., .25))
                    self.assertIsNone(request)
                    self.assertNotEqual(self.policy.state, 'COMMIT_REQUESTED')

    def test_adaptive_configuration_requires_bounded_coherent_geometry(self):
        self.assertEqual(TerminalConfig().entry_height_m, 3.)
        self.assertEqual(TerminalConfig().alignment_height_m, 1.5)
        invalid = ({'entry_height_m': 3.0001}, {'commit_max_camera_down_m': .6499},
                   {'commit_max_camera_down_m': .9001}, {'commit_max_camera_down_m': True},
                   {'commit_max_camera_down_m': float('nan')},
                   {'commit_frame_margin_norm': .0399}, {'commit_frame_margin_norm': .1201},
                   {'commit_frame_margin_norm': float('inf')}, {'commit_frame_margin_norm': True},
                   {'commit_camera_down_m': .75, 'commit_max_camera_down_m': .70},
                   {'alignment_height_m': 1., 'height_tolerance_m': .15, 'commit_max_camera_down_m': .9})
        for values in invalid:
            with self.subTest(values=values), self.assertRaises(ValueError):
                TerminalConfig(**values)


if __name__ == '__main__':
    unittest.main()
