import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from centered_landing_metrics import evaluate_centered_landing
import test_rtl_landing_metrics


class CenteredLandingEvidenceTests(unittest.TestCase):
    def flight(self, speed=0., scenario='visible'):
        def capture(t):
            return 10_000_000_000 + round(t*1e9)
        def height(t):
            if t < 5:
                return 10.-1.5*t
            if t < 7:
                return 2.5
            if t < 13:
                return 2.5-(t-7)*.7/6
            return 1.195+max(0., 15.-t)*.3025
        rows, camera, events = [], [], []
        for i in range(401):
            t = round(i*.05, 6)
            mode = 6 if t < 1 else 9 if t < 5 or t >= 13 else 4
            rows.append(dict(t=t, drone_t=t, pad_t=t, mode=mode,
                drone_n=7.03, drone_e=speed*t, drone_z=height(t),
                pad_n=7., pad_e=speed*t, pad_z=0., armed=t < 16.,
                fc_n=14.03, fc_e=speed*t, gps_age_s=.1,
                gps_error_n_m=7., gps_error_e_m=0.,
                drone_pose_age_s=.01, pad_pose_age_s=.01,
                contact_count=max(0, round((t-15)*100))))
            published = 1 <= t <= 13.1
            camera.append(dict(sim_time_s=100.+t, published=str(published),
                image_masked=str(scenario == 'late' and t < 1),
                marker_id='0' if published else '', capture_mono_ns=str(capture(t)),
                image_bounds_norm='[0.3, 0.28, 0.72, 0.7]' if published else ''))
            if t < 1:
                state = 'SEARCHING'
            elif t == 1:
                state = 'LAND_REQUESTED'
            elif t < 5:
                state = 'TRACKING'
            elif t < 7:
                state = 'ALIGN'
            elif t < 13:
                state = 'DESCEND'
            elif t == 13:
                state = 'COMMIT_REQUESTED'
            elif t < 15.2:
                state = 'COMMIT'
            elif t < 16:
                state = 'LANDED'
            else:
                state = 'IDLE'
            control = state in ('ALIGN', 'DESCEND')
            velocity = [0., speed, .25 if state == 'DESCEND' else 0.] if control else None
            descending = 7 < t <= 13
            h = height(t)-1
            gates = dict(center=True, xy=True, speed=True, attitude=True, rates=True,
                         vertical=not descending, height=abs(h-1.5) <= .08)
            policy = dict(state=state, seen=state not in ('IDLE', 'SEARCHING'),
                requested_mode=4 if control else 9 if t >= 1 else None,
                confirmed_mode=4 if control or state == 'COMMIT_REQUESTED' else 9 if t > 1 else None,
                last_capture_mono_ns=capture(min(t, 13.1)) if t >= 1 else None,
                terminal_enabled=True, height_m=h, camera_down_m=h-.15,
                relative_ned_m=[.03, 0., h], image_center_error_norm=[.01, -.01],
                relative_speed_mps=.01, tilt_deg=1., angular_rate_deg_s=.2,
                vertical_speed_mps=.7/6 if descending else 0., alignment_height_m=1.5,
                stable_horizontal=True, stable_alignment=all(gates.values()),
                stable_for_s=max(0., min(t-5, 2.)), commit_stable_for_s=max(0., t-7),
                stability_gates=gates, velocity_ned_mps=velocity,
                observed_in_air=t >= 1)
            events.append(dict(monotonic_ns=capture(t)+20_000_000,
                fc_mode=4 if state == 'COMMIT_REQUESTED' else mode, armed=t < 16.,
                command='LANDING_TARGET' if published else None,
                observation={'capture_mono_ns': capture(t)} if published else None,
                mode_command={'requested_mode': 9, 'sent': True} if state in
                    ('LAND_REQUESTED', 'COMMIT_REQUESTED') else None,
                velocity_command={'sent': True, 'velocity_ned_mps': velocity} if control else None,
                rtl_policy=policy))
        contact = dict(sim_time_s=115., collision_pairs=[[
            'follow_car::deck::landing_deck', 'iris::base_link::front_left_leg_collision']])
        return rows, dict(scenario=scenario, vision_rows=camera, bridge_events=events,
            ground_contact=None, deck_contact=contact, last_contact_sim_s=120.,
            autodisarmed=True, final_armed=False, start_sim_s=100., platform_speed_mps=speed)

    def check_fails(self, name, rows, options):
        result = evaluate_centered_landing(rows, **options)
        self.assertFalse(result['passed'], result)
        self.assertIn(name, result['failed_checks'], result)

    def test_static_moving_and_late_physical_touchdowns_pass(self):
        for speed, scenario in ((0., 'visible'), (1., 'visible'), (0., 'late')):
            with self.subTest(speed=speed, scenario=scenario):
                rows, options = self.flight(speed, scenario)
                result = evaluate_centered_landing(rows, **options)
                self.assertTrue(result['passed'], result)
                self.assertAlmostEqual(result['touchdown_error_m'], .03)
                self.assertAlmostEqual(result['last_used_image_to_touchdown_s'], 1.9)
                self.assertEqual(result['mode_sequence'], [6, 9, 4, 9])

    def test_absent_and_high_loss_keep_original_criteria(self):
        for scenario in ('absent', 'lost'):
            rows, options = test_rtl_landing_metrics.RtlLandingEvidenceTests().flight(scenario)
            options.update(last_contact_sim_s=None, platform_speed_mps=0.)
            self.assertTrue(evaluate_centered_landing(rows, **options)['passed'])

    def test_hover_or_disarm_without_contact_cannot_pass_normal_landing(self):
        rows, options = self.flight()
        options['deck_contact'] = None
        self.check_fails('physical_deck_contact', rows, options)
        options['final_armed'] = True
        self.check_fails('fc_autodisarmed', rows, options)

    def test_same_physical_touchdown_position_and_speed_limits_apply(self):
        rows, options = self.flight(1.)
        for row in rows:
            row['drone_e'] += .25
            row['fc_e'] += .25
        self.check_fails('touchdown_position_certified', rows, options)
        rows, options = self.flight(1.)
        for row in rows:
            if row['t'] < 15:
                row['drone_e'] += .8*(row['t']-15)
                row['fc_e'] = row['drone_e']
        self.check_fails('touchdown_relative_speed_certified', rows, options)

    def test_requested_guided_without_fc_confirmation_cannot_pass(self):
        rows, options = self.flight()
        for row in rows:
            if row['mode'] == 4:
                row['mode'] = 9
        self.check_fails('fc_mode_sequence_rtl_land_guided_land', rows, options)
        rows, options = self.flight()
        for event in options['bridge_events']:
            if event['rtl_policy']['state'] == 'ALIGN':
                event['fc_mode'] = 9
        self.check_fails('terminal_modes_confirmed_by_fc', rows, options)

    def test_forged_stable_flags_do_not_replace_measured_center_and_motion(self):
        for key, value in [('image_center_error_norm', [.1, 0.]),
                           ('relative_ned_m', [.2, 0., 1.5]),
                           ('relative_speed_mps', .2), ('tilt_deg', 7.),
                           ('angular_rate_deg_s', 8.), ('vertical_speed_mps', .2)]:
            rows, options = self.flight()
            options['bridge_events'][120]['rtl_policy'][key] = value
            self.check_fails('stability_flags_match_measurements', rows, options)
            self.check_fails('continuous_stable_alignment_for_2s', rows, options)

    def test_descent_with_unstable_horizontal_measurement_is_rejected(self):
        rows, options = self.flight()
        event = options['bridge_events'][180]
        event['rtl_policy'].update(tilt_deg=7., stable_horizontal=False, stable_alignment=False)
        event['rtl_policy']['stability_gates']['attitude'] = False
        self.check_fails('unstable_horizontal_prevents_descent', rows, options)

    def paused_expired_frame(self, index=120):
        rows, options = self.flight()
        event = options['bridge_events'][index]
        policy = event['rtl_policy']
        policy.update(state='ALIGN', last_capture_mono_ns=policy['last_capture_mono_ns']-300_000_000,
                      stable_horizontal=False, stable_alignment=False,
                      stable_for_s=0., commit_stable_for_s=0., velocity_ned_mps=None)
        event['velocity_command'] = None
        return rows, options, event

    def test_expired_frame_pause_is_not_a_false_stability_failure(self):
        for index in (120, 180):
            with self.subTest(index=index):
                rows, options, event = self.paused_expired_frame(index)
                if index == 180:
                    # The actual controller resets its hold height when leaving
                    # DESCEND; old height-gate diagnostics remain on that row.
                    policy = event['rtl_policy']
                    policy['alignment_height_m'] = policy['height_m']
                    self.assertFalse(policy['stability_gates']['height'])
                result = evaluate_centered_landing(rows, **options)
                self.assertTrue(result['checks']['stability_flags_match_measurements'])
                self.assertTrue(result['checks']['stale_observation_pauses_control'])
                # A pause must still interrupt the independent 2 s dwell proof.
                self.assertFalse(result['checks']['continuous_stable_alignment_for_2s'])

    def test_expired_frame_cannot_authorize_commands_dwell_or_descent(self):
        for defect in ('velocity', 'sent', 'sent_vector', 'dwell', 'commit_dwell', 'stable', 'descending',
                       'past_loss_deadline', 'unknown_exposure'):
            with self.subTest(defect=defect):
                rows, options, event = self.paused_expired_frame()
                policy = event['rtl_policy']
                if defect == 'velocity':
                    policy['velocity_ned_mps'] = [0., 0., .15]
                elif defect == 'sent':
                    event['velocity_command'] = {'sent': True, 'velocity_ned_mps': [0., 0., .15]}
                elif defect == 'sent_vector':
                    event['velocity_command_ned_mps'] = [0., 0., .15]
                elif defect == 'dwell':
                    policy['stable_for_s'] = 2.
                elif defect == 'commit_dwell':
                    policy['commit_stable_for_s'] = .5
                elif defect == 'stable':
                    policy['stable_horizontal'] = True
                elif defect == 'descending':
                    policy['state'] = 'DESCEND'
                elif defect == 'past_loss_deadline':
                    policy['last_capture_mono_ns'] -= 200_000_000
                else:
                    policy['last_capture_mono_ns'] += 1
                self.check_fails('stale_observation_pauses_control', rows, options)

    def test_alignment_may_correct_height_only_when_horizontal_is_stable(self):
        rows, options = self.flight()
        event = options['bridge_events'][100]
        event['rtl_policy'].update(height_m=1.7, camera_down_m=1.55,
            relative_ned_m=[.03, 0., 1.7], stable_alignment=False,
            velocity_ned_mps=[0., 0., .14])
        event['rtl_policy']['stability_gates']['height'] = False
        event['velocity_command']['velocity_ned_mps'] = [0., 0., .14]
        result = evaluate_centered_landing(rows, **options)
        self.assertTrue(result['checks']['unstable_horizontal_prevents_descent'])
        self.assertTrue(result['checks']['stability_flags_match_measurements'])

    def test_dwell_requires_continuous_distinct_camera_exposures(self):
        for defect in ('short', 'frozen', 'gap', 'nan_timer'):
            rows, options = self.flight()
            if defect == 'short':
                for event in options['bridge_events'][100:104]:
                    event['rtl_policy'].update(tilt_deg=7., stable_horizontal=False, stable_alignment=False)
                    event['rtl_policy']['stability_gates']['attitude'] = False
            elif defect == 'frozen':
                for event in options['bridge_events'][100:141]:
                    event['rtl_policy']['last_capture_mono_ns'] = 15_000_000_000
            elif defect == 'gap':
                del options['bridge_events'][110:117]
            else:
                options['bridge_events'][140]['rtl_policy']['stable_for_s'] = float('nan')
            self.check_fails('continuous_stable_alignment_for_2s', rows, options)

    def test_early_dwell_at_ten_metres_cannot_substitute_for_terminal_alignment(self):
        rows, options = self.flight()
        for event in options['bridge_events'][100:141]:
            event['rtl_policy'].update(height_m=10., alignment_height_m=10.)
        self.check_fails('alignment_dwell_at_1_to_2m', rows, options)

    def test_sent_command_evidence_required_and_must_match_policy(self):
        rows, options = self.flight()
        for event in options['bridge_events']:
            event['velocity_command'] = None
        self.check_fails('guided_velocity_commands_sent', rows, options)
        rows, options = self.flight()
        options['bridge_events'][110]['velocity_command']['velocity_ned_mps'] = [0., 0., .3]
        self.check_fails('sent_velocities_match_confirmed_policy', rows, options)

    def test_commit_needs_low_fresh_full_observation_and_stability_timer(self):
        for defect in ('high', 'stale', 'not_centered', 'short_dwell'):
            rows, options = self.flight()
            policy = options['bridge_events'][260]['rtl_policy']
            if defect == 'high':
                policy['camera_down_m'] = .9
            elif defect == 'stale':
                policy['last_capture_mono_ns'] -= 500_000_000
            elif defect == 'not_centered':
                policy['image_center_error_norm'] = [.1, 0.]
            else:
                policy['commit_stable_for_s'] = .3
            self.check_fails('commit_follows_stable_terminal_descent' if defect == 'short_dwell'
                             else 'commit_has_fresh_centered_observation', rows, options)

    def test_touchdown_needs_recent_used_image_not_merely_a_camera_detection(self):
        rows, options = self.flight()
        for event in options['bridge_events'][260:]:
            event['rtl_policy']['last_capture_mono_ns'] = 22_900_000_000
        self.check_fails('fresh_visual_measurement_before_touchdown', rows, options)

    def test_adaptive_commit_uses_recorded_outline_not_claimed_threshold(self):
        for height, bounds, expected in (
                (.86, '[0.2, 0.075, 0.8, 0.925]', True),
                (.91, '[0.2, 0.075, 0.8, 0.925]', False),
                (.86, '[0.3, 0.3, 0.7, 0.7]', False),
                (.86, '[0.2, 0.0, 0.8, 1.0]', False)):
            with self.subTest(height=height, bounds=bounds):
                rows, options = self.flight()
                policy = options['bridge_events'][260]['rtl_policy']
                policy.update(camera_down_m=height, image_center_error_norm=[0., 0.],
                              commit_threshold_m=99.)
                options['vision_rows'][260]['image_bounds_norm'] = bounds
                result = evaluate_centered_landing(rows, **options)
                self.assertEqual(result['checks']['commit_has_fresh_centered_observation'], expected)

    def test_precise_exposure_identity_and_duplicate_capture_fail(self):
        for defect in ('one_ns', 'duplicate', 'unpublished'):
            rows, options = self.flight()
            if defect == 'one_ns':
                options['bridge_events'][120]['rtl_policy']['last_capture_mono_ns'] += 1
            elif defect == 'duplicate':
                options['vision_rows'][119]['capture_mono_ns'] = options['vision_rows'][120]['capture_mono_ns']
            else:
                options['vision_rows'][120]['published'] = 'False'
            self.check_fails('terminal_observations_match_camera_exposures', rows, options)

    def test_camera_center_cannot_be_faked_in_controller_snapshot(self):
        rows, options = self.flight()
        options['vision_rows'][120]['image_bounds_norm'] = '[0.1, 0.1, 0.3, 0.3]'
        self.check_fails('image_center_matches_recorded_detection', rows, options)
        rows, options = self.flight()
        options['vision_rows'][260]['image_bounds_norm'] = '[0, 0, 1, 1]'
        self.check_fails('commit_has_fresh_centered_observation', rows, options)

    def test_missing_landed_journal_or_ground_strike_does_not_pass(self):
        rows, options = self.flight()
        options['bridge_events'] = [event for event in options['bridge_events']
                                   if event['rtl_policy']['state'] != 'LANDED']
        self.check_fails('terminal_states_observed_in_order', rows, options)
        rows, options = self.flight()
        options['ground_contact'] = dict(sim_time_s=114.9)
        self.check_fails('no_ground_contact', rows, options)

    def terminal_loss(self):
        rows, options = test_rtl_landing_metrics.RtlLandingEvidenceTests().flight('lost')
        for row in rows:
            row['mode'] = 6 if row['t'] < 3 else 9 if row['t'] < 8.5 else 4 if row['t'] < 10 else 17
        guided = copy.deepcopy(options['bridge_events'][3])
        guided.update(fc_mode=4, command='LANDING_TARGET', monotonic_ns=18_550_000_000,
                      observation={'capture_mono_ns': 18_500_000_000})
        guided['rtl_policy'].update(state='ALIGN', confirmed_mode=4, requested_mode=4,
                                   last_capture_mono_ns=18_500_000_000)
        options['bridge_events'].insert(4, guided)
        options.update(scenario='terminal-loss', last_contact_sim_s=None, platform_speed_mps=0.)
        return rows, options

    def test_terminal_camera_loss_holds_without_committing(self):
        rows, options = self.terminal_loss()
        result = evaluate_centered_landing(rows, **options)
        self.assertTrue(result['passed'], result)

    def test_terminal_fault_requires_real_guided_then_mask_and_latched_hold(self):
        for defect, check in [('early_hold', 'hold_follows_terminal_loss'),
                              ('wrong_anchor', 'deliberate_loss_after_guided'),
                              ('committed', 'loss_before_terminal_commit')]:
            rows, options = self.terminal_loss()
            if defect == 'early_hold':
                for row in rows:
                    if row['t'] >= 8.8:
                        row['mode'] = 17
            elif defect == 'wrong_anchor':
                for row in rows:
                    if 7 <= row['t'] < 8.5:
                        row['mode'] = 4
            else:
                options['bridge_events'][4]['rtl_policy']['state'] = 'COMMIT_REQUESTED'
            self.check_fails(check, rows, options)


if __name__ == '__main__':
    unittest.main()
