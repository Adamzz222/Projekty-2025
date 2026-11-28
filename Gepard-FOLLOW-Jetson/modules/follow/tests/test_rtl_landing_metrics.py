import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from rtl_landing_metrics import evaluate_rtl_landing


class RtlLandingEvidenceTests(unittest.TestCase):
    def flight(self, scenario='visible'):
        first_seen = 3. if scenario == 'late' else 1.
        first_land = 3. if scenario == 'lost' else first_seen
        first_acquired = first_land - .25 if scenario == 'lost' else first_seen
        hold_at = 10. if scenario == 'lost' else 5.
        def capture(t):
            return 10_000_000_000 + round(t * 1e9)
        rows = []
        for i in range(401):
            t = i * .05
            absent = scenario == 'absent'
            z = .195 + max(0., 15. - t) * .3 if absent else 1.3 + max(0., hold_at - t)
            rows.append(dict(t=t, drone_t=t, pad_t=t,
                drone_n=7.08, drone_e=0., drone_z=z, pad_n=7., pad_e=0., pad_z=0.,
                mode=6 if absent or t < first_land else (9 if t < hold_at else 17),
                armed=not absent or t < 16., fc_n=14.08, fc_e=0.,
                gps_age_s=.1, gps_error_n_m=7., gps_error_e_m=0.,
                drone_pose_age_s=.01, pad_pose_age_s=.01))
        camera = []
        for i in range(81):
            t = i * .25
            masked = scenario == 'late' and t < first_seen or scenario == 'lost' and first_land + 6 <= t < first_land + 14
            published = scenario != 'absent' and t >= first_seen and not masked
            camera.append(dict(sim_time_s=100. + t, published=str(published),
                image_masked=str(masked), marker_id='0' if published else '', capture_mono_ns=str(capture(t))))
        def event(state, mode, requested=None, confirmed=None, command=None, at=None):
            return dict(fc_mode=mode, command=command, mode_command=None,
                monotonic_ns=capture(at) + 50_000_000 if at is not None else None,
                observation={'capture_mono_ns': capture(at)} if at is not None else None,
                rtl_policy=dict(state=state, seen=state not in ('IDLE', 'SEARCHING'),
                    requested_mode=requested, confirmed_mode=confirmed))
        events = [event('IDLE', 4), event('SEARCHING', 6)]
        if scenario != 'absent':
            events += [event('LAND_REQUESTED', 6, 9, command='LANDING_TARGET', at=first_acquired),
                event('TRACKING', 9, 9, 9, command='LANDING_TARGET', at=first_land + .25),
                event('HOLD_REQUESTED', 9, 17, 9), event('HOLD', 17, 17, 17),
                event('HOLD', 17, 17, 17)]
        else:
            events.append(event('IDLE', 6))
        contact = dict(sim_time_s=115., collision_pairs=[[
            'ground::ground::ground', 'iris::iris_with_standoffs::base_link::rear_left_leg_collision']])
        options = dict(scenario=scenario, vision_rows=camera, bridge_events=events,
            ground_contact=contact if scenario == 'absent' else None, deck_contact=None,
            autodisarmed=scenario == 'absent', final_armed=scenario != 'absent', start_sim_s=100.)
        return rows, options

    def check_fails(self, name, rows, options):
        result = evaluate_rtl_landing(rows, **options)
        self.assertFalse(result['passed'], result)
        self.assertIn(name, result['failed_checks'], result)

    def test_all_four_supported_sequences_pass(self):
        for scenario in ('visible', 'late', 'lost', 'absent'):
            with self.subTest(scenario=scenario):
                rows, options = self.flight(scenario)
                result = evaluate_rtl_landing(rows, **options)
                self.assertTrue(result['passed'], result)
                self.assertAlmostEqual(result['final_error_m'], .08)

    def test_low_hover_is_allowed_but_landing_gear_must_clear_surface(self):
        rows, options = self.flight()
        result = evaluate_rtl_landing(rows, **options)
        self.assertTrue(result['passed'], result)
        self.assertAlmostEqual(result['hold_min_gear_clearance_m'], .105)
        for row in rows:
            if row['t'] >= 5:
                row['drone_z'] = 1.195
        self.check_fails('landing_gear_clear_of_surface', rows, options)

    def test_visible_early_hold_is_not_a_completed_visual_approach(self):
        rows, options = self.flight()
        for row in rows:
            row['drone_z'] = 30.
        self.check_fails('approach_descent_at_least_5m', rows, options)
        self.check_fails('approach_final_height_below_5m', rows, options)
        result = evaluate_rtl_landing(rows, **options)
        self.assertEqual(result['physical_descent_from_start_m'], 0.)
        self.assertEqual(result['final_height_over_deck_m'], 29.)
        self.assertTrue(result['checks']['physical_descent_stopped'])

    def test_visible_approach_requires_both_descent_and_low_final_height(self):
        rows, options = self.flight()
        for row in rows:
            row['drone_z'] += 10.
        self.check_fails('approach_final_height_below_5m', rows, options)
        rows, options = self.flight()
        for row in rows:
            row['drone_z'] = 1.3 + max(0., 5. - row['t']) * .4
        self.check_fails('approach_descent_at_least_5m', rows, options)

    def test_late_descent_before_detection_is_not_enough_if_hold_is_still_high(self):
        rows, options = self.flight('late')
        for row in rows:
            row['drone_z'] += 20.
        result = evaluate_rtl_landing(rows, **options)
        self.assertTrue(result['checks']['descent_before_first_seen'])
        self.assertEqual(result['failed_checks'], ['approach_final_height_below_5m'])

    def test_request_without_heartbeat_confirmation_is_not_hold(self):
        rows, options = self.flight()
        for row in rows:
            if row['mode'] == 17:
                row['mode'] = 9
        for event in options['bridge_events']:
            if event['rtl_policy']['state'] == 'HOLD':
                event['rtl_policy'].update(state='HOLD_REQUESTED', confirmed_mode=9)
                event['fc_mode'] = 9
        self.check_fails('fc_mode_sequence_rtl_land_brake', rows, options)
        self.check_fails('tracking_and_hold_confirmed', rows, options)

    def test_forged_policy_confirmation_without_fc_mode_is_rejected(self):
        rows, options = self.flight()
        for event in options['bridge_events']:
            if event['rtl_policy']['state'] == 'HOLD':
                event['fc_mode'] = 9
        self.check_fails('tracking_and_hold_confirmed', rows, options)

    def test_reappearance_cannot_resume_descent_or_forward_targets(self):
        rows, options = self.flight('lost')
        resumed = copy.deepcopy(rows)
        resumed[-10]['mode'] = 9
        self.check_fails('fc_mode_sequence_rtl_land_brake', resumed, options)
        self.check_fails('marker_reappeared_during_latched_hold', resumed, options)
        options['bridge_events'][-1]['command'] = 'LANDING_TARGET'
        self.check_fails('hold_never_auto_resumed', rows, options)

    def test_still_descending_drifting_or_oscillating_cannot_pass_hold(self):
        for defect, check in [('descent', 'physical_descent_stopped'),
                              ('drift', 'physical_horizontal_motion_stopped'),
                              ('oscillation', 'physical_horizontal_motion_stopped')]:
            rows, options = self.flight()
            for row in rows:
                if row['t'] >= 15:
                    if defect == 'descent':
                        row['drone_z'] -= .06 * (row['t'] - 15)
                    elif defect == 'drift':
                        row['drone_e'] = .2 * (row['t'] - 15)
                        row['fc_e'] = row['drone_e']
                    else:
                        # Zero net displacement cannot hide continued motion.
                        row['drone_e'] = .1 if int(row['t'] * 20) % 2 else -.1
                        row['fc_e'] = row['drone_e']
            self.check_fails(check, rows, options)

    def test_camera_mask_command_without_image_evidence_cannot_pass(self):
        rows, options = self.flight('lost')
        for image in options['vision_rows']:
            image['image_masked'] = 'False'
        self.check_fails('deliberate_loss_after_acquisition', rows, options)
        rows, options = self.flight('lost')
        for image in options['vision_rows']:
            if image['sim_time_s'] >= 117:
                image['published'] = 'False'
        self.check_fails('marker_reappeared_during_latched_hold', rows, options)

    def test_hold_before_the_fault_does_not_prove_fault_response(self):
        rows, options = self.flight('lost')
        for row in rows:
            if row['t'] >= 4:
                row['mode'] = 17
        self.check_fails('hold_follows_deliberate_loss', rows, options)

    def test_late_reveal_requires_measured_descent_before_acquisition(self):
        rows, options = self.flight('late')
        for row in rows:
            if row['t'] < 3:
                row['drone_z'] = 3.3
        self.check_fails('descent_before_first_seen', rows, options)

    def test_absent_cannot_pass_with_detection_mode_change_or_fake_ground_contact(self):
        for defect, check in [('seen', 'never_seen_no_camera_target'),
                              ('mode', 'rtl_mode_entire_trial'),
                              ('rotor', 'physical_leg_ground_contact'),
                              ('old', 'ground_contact_in_trial')]:
            rows, options = self.flight('absent')
            if defect == 'seen':
                options['vision_rows'][20].update(published='True', marker_id='0')
            elif defect == 'mode':
                rows[-1]['mode'] = 9
            elif defect == 'rotor':
                options['ground_contact']['collision_pairs'][0][1] = 'iris::rotor_0::collision'
            else:
                options['ground_contact']['sim_time_s'] = 99.
            self.check_fails(check, rows, options)

    def test_missing_or_future_independent_physics_timestamps_fail(self):
        for defect in ('missing', 'future', 'reused'):
            rows, options = self.flight()
            if defect == 'missing':
                del rows[200]['drone_t']
            elif defect == 'future':
                rows[200]['pad_t'] += .1
            else:
                rows[200]['drone_t'] = rows[199]['drone_t']
                rows[200]['drone_n'] += .1
            self.check_fails('physical_sample_timestamps_valid', rows, options)

    def test_gps_bias_cannot_hide_truth_navigation_or_stale_positions(self):
        for field, value, check in [('fc_n', 7.08, 'fc_navigation_really_biased'),
                                    ('gps_error_n_m', 0., 'gps_bias_measured_7m'),
                                    ('drone_pose_age_s', .3, 'physical_poses_fresh')]:
            rows, options = self.flight()
            for row in rows:
                row[field] = value
            self.check_fails(check, rows, options)

    def test_small_marker_or_publishing_blank_image_cannot_pass(self):
        rows, options = self.flight()
        options['vision_rows'][20]['marker_id'] = '1'
        self.check_fails('only_single_id0_published', rows, options)
        rows, options = self.flight('lost')
        options['vision_rows'][40].update(published='True', marker_id='0')
        self.check_fails('masked_frames_never_published', rows, options)

    def test_detection_acquisition_and_confirmed_land_have_distinct_times(self):
        rows, options = self.flight('lost')
        result = evaluate_rtl_landing(rows, **options)
        self.assertTrue(result['passed'], result)
        self.assertEqual(result['first_camera_detection_time_s'], 1.)
        self.assertEqual(result['first_seen_time_s'], 1.)
        self.assertEqual(result['first_acquired_time_s'], 2.75)
        self.assertEqual(result['first_land_confirmed_time_s'], 3.)
        self.assertEqual(result['masked_interval_s'][0], 9.)

    def test_mask_timed_from_early_ipc_detection_cannot_pass(self):
        rows, options = self.flight('lost')
        for image in options['vision_rows']:
            t = image['sim_time_s'] - 100
            image.update(image_masked=str(7 <= t < 15), published=str(t >= 1 and not 7 <= t < 15),
                         marker_id='0' if t >= 1 and not 7 <= t < 15 else '')
        self.check_fails('deliberate_loss_after_acquisition', rows, options)

    def test_acquisition_requires_unique_exact_capture_and_pre_mask_send(self):
        for defect in ('missing', 'one_nanosecond', 'duplicate', 'sent_after_mask'):
            rows, options = self.flight('lost')
            first_target = options['bridge_events'][2]
            if defect == 'missing':
                del first_target['observation']['capture_mono_ns']
            elif defect == 'one_nanosecond':
                first_target['observation']['capture_mono_ns'] += 1
            elif defect == 'duplicate':
                options['vision_rows'][12]['capture_mono_ns'] = options['vision_rows'][11]['capture_mono_ns']
            else:
                first_target['monotonic_ns'] = int(options['vision_rows'][36]['capture_mono_ns']) + 1
            self.check_fails('deliberate_loss_after_acquisition', rows, options)
            if defect != 'sent_after_mask':
                result = evaluate_rtl_landing(rows, **options)
                self.assertIsNone(result['first_acquired_time_s'])

    def test_nanosecond_join_does_not_round_large_integer_timestamps(self):
        rows, options = self.flight('lost')
        for image in options['vision_rows']:
            image['capture_mono_ns'] = str(int(image['capture_mono_ns']) + 2**60)
        for event in options['bridge_events']:
            if event['observation']:
                event['observation']['capture_mono_ns'] += 2**60
                event['monotonic_ns'] += 2**60
        result = evaluate_rtl_landing(rows, **options)
        self.assertTrue(result['passed'], result)
        options['bridge_events'][2]['observation']['capture_mono_ns'] += 1
        self.check_fails('deliberate_loss_after_acquisition', rows, options)


if __name__ == '__main__':
    unittest.main()
