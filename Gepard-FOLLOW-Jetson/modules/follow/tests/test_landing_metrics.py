import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from landing_metrics import evaluate_landing


class LandingEvidenceTests(unittest.TestCase):
    def flight(self, speed=0.):
        rows = []
        for i in range(401):
            t = i*.05
            rows.append(dict(t=t, drone_t=t, pad_t=t, mode=9, drone_n=7., drone_e=speed*t+.03,
                drone_z=1.195+max(0,15-t)*.25, pad_n=7.,pad_e=speed*t,pad_z=0.,
                gps_age_s=.1,gps_error_n_m=7.,gps_error_e_m=-speed*.1,
                fc_n=14.,fc_e=speed*t+.03,
                drone_pose_age_s=.01,pad_pose_age_s=.01,
                vision_status='OBSERVED',vision_age_s=.05,contact_count=max(0,int((t-15)*100))))
        contact = dict(sim_time_s=115., collision_pairs=[['follow_car::deck::landing_deck','iris::base_link::front_left_leg_collision']])
        options = dict(first_contact=contact,last_contact_sim_s=120.,landing_start_sim_s=100.,
            final_armed=False,platform_speed_mps=speed,coarse_approach_error_m=7.,autodisarmed=True)
        return rows,options

    def test_static_and_moving_fresh_physical_landings_pass(self):
        for speed in (0.,1.):
            with self.subTest(speed=speed):
                rows,options=self.flight(speed)
                result=evaluate_landing(rows,**options)
                self.assertTrue(result['passed'],result)
                self.assertAlmostEqual(result['touchdown_error_m'],.03)
                self.assertAlmostEqual(result['measured_pad_east_mps'],speed)

    def test_commanded_motion_without_actual_motion_cannot_pass_moving_test(self):
        rows,options=self.flight(0.)
        options['platform_speed_mps']=1.
        result=evaluate_landing(rows,**options)
        self.assertFalse(result['passed'])
        self.assertIn('platform_motion_measured',result['failed_checks'])

    def test_asynchronous_poses_cannot_hide_a_25cm_touchdown_error(self):
        rows,options=self.flight(1.)
        # The drone callback is 150ms behind the pad callback. Subtracting their
        # latest positions would report only 10cm, although simultaneous physics
        # positions show 25cm. Evaluate each body at the actual contact instant.
        for row in rows:
            row['drone_t']=row['t']-.15
            row['drone_e']=row['drone_t']+.25
            row['drone_z']=1.195+max(0,15-row['drone_t'])*.25
        self.assertAlmostEqual(rows[300]['drone_e']-rows[300]['pad_e'],.1)
        result=evaluate_landing(rows,**options)
        self.assertAlmostEqual(result['touchdown_error_m'],.25)
        self.assertAlmostEqual(result['final_error_m'],.25)
        self.assertIn('touchdown_position_certified',result['failed_checks'])

    def test_asynchronous_success_uses_each_body_clock_for_velocity_too(self):
        rows,options=self.flight(1.)
        for row in rows:
            row['drone_t']=row['t']-.08
            row['drone_e']=row['drone_t']+.03
            row['drone_z']=1.195+max(0,15-row['drone_t'])*.25
        result=evaluate_landing(rows,**options)
        self.assertTrue(result['passed'],result)
        self.assertAlmostEqual(result['touchdown_error_m'],.03)
        self.assertAlmostEqual(result['touchdown_relative_horizontal_mps'],0.)
        self.assertAlmostEqual(result['touchdown_relative_vertical_mps'],-.25)

    def test_missing_regressing_future_or_reused_stamp_cannot_certify_positions(self):
        for defect in ('missing','regressing','future','reused'):
            rows,options=self.flight(1.)
            if defect=='missing':
                del rows[100]['drone_t']
            elif defect=='regressing':
                rows[100]['drone_t']=rows[98]['drone_t']
            elif defect=='future':
                rows[100]['drone_t']+=.1
            else:
                rows[100]['drone_t']=rows[99]['drone_t']
                # Two different positions cannot share one exposure timestamp.
            result=evaluate_landing(rows,**options)
            self.assertEqual(result['failed_checks'],['physical_sample_timestamps_valid'])

    def test_contact_interpolation_cannot_bridge_a_gap_over_150ms(self):
        rows,options=self.flight(1.)
        rows=[r for r in rows if not 14.91 < r['t'] < 15.09]
        result=evaluate_landing(rows,**options)
        self.assertIn('touchdown_position_certified',result['failed_checks'])

    def test_old_contact_then_landing_on_ground_cannot_pass(self):
        rows,options=self.flight()
        rows[-1]['drone_z']=.195
        options['last_contact_sim_s']=116.
        result=evaluate_landing(rows,**options)
        self.assertIn('remains_supported',result['failed_checks'])
        self.assertIn('persistent_recent_contact',result['failed_checks'])

    def test_contact_freshness_uses_the_closed_trajectory_interval(self):
        rows,options=self.flight()
        for future_offset in (.00001,.053,10.):
            future=dict(options,last_contact_sim_s=120.+future_offset)
            result=evaluate_landing(rows,**future)
            self.assertIn('persistent_recent_contact',result['failed_checks'])
        # The harness selects the last stored contact <= final-row SIM time;
        # a callback received later cannot become part of this earlier interval.
        selected=dict(options,last_contact_sim_s=119.97)
        self.assertTrue(evaluate_landing(rows,**selected)['passed'])
        stale=dict(options,last_contact_sim_s=119.7)
        self.assertIn('persistent_recent_contact',evaluate_landing(rows,**stale)['failed_checks'])

    def test_rotor_or_body_strike_cannot_count_as_successful_first_touchdown(self):
        for collision in ('iris::base_link::base_collision','iris::rotor_0::collision'):
            rows,options=self.flight()
            options['first_contact']['collision_pairs'].append([
                collision,'follow_car::deck::landing_deck'])
            result=evaluate_landing(rows,**options)
            self.assertIn('physical_deck_contact',result['failed_checks'])

    def test_fast_impact_cannot_be_hidden_by_postcontact_matching_velocity(self):
        rows,options=self.flight(1.)
        for row in rows:
            if row['t'] < 15:
                row['drone_e'] += .8*(row['t']-15)
        result=evaluate_landing(rows,**options)
        self.assertFalse(result['passed'])
        self.assertGreater(result['touchdown_relative_horizontal_mps'],.7)

    def test_stale_gps_and_ideal_gps_fail_the_bias_validation(self):
        for key,value,check in [('gps_age_s',2.,'gps_telemetry_fresh'),
                                ('drone_pose_age_s',.3,'physical_poses_fresh'),
                                ('gps_error_n_m',0.,'gps_bias_measured_7m')]:
            rows,options=self.flight()
            for row in rows: row[key]=value
            result=evaluate_landing(rows,**options)
            self.assertIn(check,result['failed_checks'])

    def test_truth_navigation_cannot_pass_even_if_raw_gps_is_biased(self):
        rows,options=self.flight()
        for row in rows: row['fc_n']=row['drone_n']
        result=evaluate_landing(rows,**options)
        self.assertIn('fc_navigation_really_biased',result['failed_checks'])

    def test_contact_needs_bracketed_physical_measurements_and_real_deck_pair(self):
        rows,options=self.flight()
        rows=[r for r in rows if not 14.7 < r['t'] < 15.3]
        options['first_contact']['collision_pairs']=[['ground','iris::body']]
        result=evaluate_landing(rows,**options)
        self.assertIn('touchdown_position_certified',result['failed_checks'])
        self.assertIn('physical_deck_contact',result['failed_checks'])

    def hold(self):
        rows,options=self.flight()
        for row in rows:
            row.update(drone_z=8.,contact_count=0,
                       vision_status='OBSERVED' if row['t']<5 else 'MARKER_LOST')
        options.update(first_contact=None,last_contact_sim_s=None,final_armed=True,
                       autodisarmed=False,expect_hold=True,drop_at_s=5.,drop_duration_s=30.)
        return rows,options

    def test_loss_hold_needs_actual_blank_frames_and_stopped_physical_descent(self):
        rows,options=self.hold()
        self.assertTrue(evaluate_landing(rows,**options)['passed'])
        for row in rows:
            if row['t']>=5: row['drone_z']=10-.1*(row['t']-5)
        result=evaluate_landing(rows,**options)
        self.assertIn('physical_descent_stopped',result['failed_checks'])

    def test_future_dropout_or_frozen_monitor_cannot_certify_hold(self):
        rows,options=self.hold()
        future=copy.deepcopy(options)
        future['drop_at_s']=40
        self.assertFalse(evaluate_landing(rows,**future)['passed'])
        for row in rows: row['vision_age_s']=3
        result=evaluate_landing(rows,**options)
        self.assertIn('no_fresh_target_during_hold',result['failed_checks'])

    def test_nonfinite_or_regressing_physical_rows_are_not_silently_discarded(self):
        for field,value in [('drone_n',float('nan')),('t',-.1)]:
            rows,options=self.flight()
            rows[100][field]=value
            result=evaluate_landing(rows,**options)
            self.assertEqual(result['failed_checks'],['physical_rows_valid'])


if __name__=='__main__':
    unittest.main()
