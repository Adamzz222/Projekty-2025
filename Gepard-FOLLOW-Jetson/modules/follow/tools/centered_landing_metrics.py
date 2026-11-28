"""Certify recorded centering/landing trials using camera, FC and physics evidence.

This module only evaluates completed Gazebo/SITL recordings. It never provides
positions or other ground truth to the flight controller. Physical touchdown
criteria are shared with the earlier landing evaluator; the new checks add the
actual RTL -> LAND -> GUIDED centering -> LAND sequence and its stability gates.
"""
import json
import math

from landing_metrics import evaluate_landing, _value
from rtl_landing_metrics import (evaluate_rtl_landing, _exact_ns, _flag, _finish,
                                 _modes)


_COMMON_CHECKS = frozenset((
    'scenario_valid', 'start_sim_time_valid', 'physical_rows_valid',
    'physical_sample_timestamps_valid', 'physical_poses_fresh',
    'gps_telemetry_fresh', 'gps_bias_measured_7m', 'fc_navigation_really_biased',
    'final_physical_positions_aligned', 'camera_records_valid',
    'only_single_id0_published', 'masked_frames_never_published',
    'bridge_policy_log_present', 'no_policy_error_or_override',
    'camera_acquired_id0', 'mavlink_target_sent'))
_COMMON_METRICS = frozenset((
    'duration_s', 'final_physical_time_s', 'final_error_m',
    'final_height_over_deck_m', 'final_height_over_ground_m',
    'physical_descent_from_start_m', 'mean_gps_bias_north_m',
    'mean_gps_bias_east_m', 'mean_fc_bias_north_m', 'mean_fc_bias_east_m',
    'camera_published_count', 'first_camera_detection_time_s',
    'first_seen_time_s', 'first_acquired_time_s',
    'first_acquired_exposure_matched', 'landing_target_count',
    'first_land_confirmed_time_s', 'mode_sequence'))
_GATES = ('center', 'xy', 'speed', 'attitude', 'rates', 'vertical', 'height')


def _vector(value, size):
    if not isinstance(value, (tuple, list)) or len(value) != size:
        return None
    if any(isinstance(item, bool) or not isinstance(item, (int, float))
           or not math.isfinite(item) for item in value):
        return None
    return value


def _stability_values(policy):
    """Independently check the documented gates, not only a stable=True flag."""
    center = _vector(policy.get('image_center_error_norm'), 2)
    relative = _vector(policy.get('relative_ned_m'), 3)
    height, alignment = _value(policy, 'height_m'), _value(policy, 'alignment_height_m')
    return dict(
        center=center is not None and max(abs(v) for v in center) <= .04,
        xy=relative is not None and math.hypot(*relative[:2]) <= .08,
        speed=0 <= _value(policy, 'relative_speed_mps') <= .10,
        attitude=0 <= _value(policy, 'tilt_deg') <= 4.,
        rates=0 <= _value(policy, 'angular_rate_deg_s') <= 3.,
        vertical=abs(_value(policy, 'vertical_speed_mps')) <= .08,
        height=math.isfinite(height) and math.isfinite(alignment)
            and abs(height-alignment) <= .08)


def _camera_index(vision_rows, start_sim_s, end):
    index = {}
    for row in vision_rows:
        capture = _exact_ns(row.get('capture_mono_ns'))
        stamp = _value(row, 'sim_time_s')-start_sim_s
        if capture is not None and 0 <= stamp <= end:
            index.setdefault(capture, []).append(dict(row, t=stamp))
    return index


def _bounds(row):
    value = row.get('image_bounds_norm') if row is not None else None
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except (TypeError, ValueError):
            return None
    bounds = _vector(value, 4)
    if bounds is None:
        return None
    left, top, right, bottom = bounds
    return bounds if 0 <= left < right <= 1 and 0 <= top < bottom <= 1 else None


def _exposure(event, camera, *, max_age_ns=250_000_000):
    policy = event.get('rtl_policy') or {}
    capture = _exact_ns(policy.get('last_capture_mono_ns'))
    sent = _exact_ns(event.get('monotonic_ns'))
    matches = camera.get(capture, [])
    if (len(matches) != 1 or sent is None or capture is None
            or not 0 <= sent-capture <= max_age_ns):
        return None
    row = matches[0]
    if (_flag(row.get('published')) is not True
            or _flag(row.get('image_masked')) is not False
            or _value(row, 'marker_id') != 0):
        return None
    return row


def _policies(bridge_events):
    return [(event, event['rtl_policy']) for event in bridge_events
            if isinstance(event.get('rtl_policy'), dict)]


def _terminal_loss(rows, *, vision_rows, bridge_events, ground_contact,
                   deck_contact, autodisarmed, final_armed, start_sim_s):
    # The original evaluator already certifies the physical five-second hover,
    # leg clearance, lack of contact, and a latched HOLD after image reappearance.
    result = evaluate_rtl_landing(rows, scenario='lost', vision_rows=vision_rows,
        bridge_events=bridge_events, ground_contact=ground_contact,
        deck_contact=deck_contact, autodisarmed=autodisarmed,
        final_armed=final_armed, start_sim_s=start_sim_s)
    result['scenario'] = 'terminal-loss'
    checks = result['checks']
    for key in ('fc_mode_sequence_rtl_land_brake', 'deliberate_loss_after_acquisition',
                'hold_follows_deliberate_loss'):
        checks.pop(key, None)
    checks['fc_mode_sequence_rtl_land_guided_brake'] = _modes(rows) == [6, 9, 4, 17]
    guided_at = next((_value(row, 't') for row in rows if _value(row, 'mode') == 4), None)
    held_at = next((_value(row, 't') for row in rows if _value(row, 'mode') == 17), None)
    end = result.get('duration_s', -1.)
    masked = [row for row in vision_rows if _flag(row.get('image_masked')) is True
              and 0 <= _value(row, 'sim_time_s')-start_sim_s <= end]
    # Fault injection is anchored to confirmed FC GUIDED, not a requested mode.
    mask_start = _value(masked[0], 'sim_time_s')-start_sim_s if masked else None
    mask_end = _value(masked[-1], 'sim_time_s')-start_sim_s if masked else None
    policies = _policies(bridge_events)
    alignment = [(event, policy) for event, policy in policies
                 if policy.get('state') == 'ALIGN' and policy.get('confirmed_mode') == 4
                 and _value(event, 'fc_mode') == 4]
    camera = _camera_index(vision_rows, start_sim_s, end)
    alignment_exposures = [_exposure(event, camera) for event, _ in alignment]
    checks['first_acquired_exposure_matched'] = result.get('first_acquired_exposure_matched') is True
    checks['terminal_alignment_confirmed_before_loss'] = bool(
        guided_at is not None and mask_start is not None and any(
            row is not None and guided_at-.2 <= row['t'] < mask_start
            for row in alignment_exposures))
    checks['deliberate_loss_after_guided'] = bool(masked and guided_at is not None
        and .3 <= mask_start-guided_at <= .8 and mask_end-mask_start >= 7.
        and all(_flag(row.get('published')) is False for row in masked))
    checks['hold_follows_terminal_loss'] = bool(masked and held_at is not None
        and mask_start <= held_at <= mask_start+3.)
    checks['loss_before_terminal_commit'] = all(policy.get('state') not in
        ('COMMIT_REQUESTED', 'COMMIT', 'LANDED') for _, policy in policies)
    if masked:
        result['masked_interval_s'] = [mask_start, mask_end]
    result['first_guided_confirmed_time_s'] = guided_at
    return _finish(result)


def evaluate_centered_landing(rows, *, scenario, vision_rows, bridge_events,
                              ground_contact, deck_contact, last_contact_sim_s,
                              autodisarmed, final_armed, start_sim_s,
                              platform_speed_mps):
    """Return JSON-ready acceptance checks, rejecting missing or forged evidence.

    A successful terminal approach needs a real leg/deck touchdown, independently
    synchronized physical position/velocity, FC auto-disarm, and complete camera
    and policy evidence. Ordinary no-marker RTL and high-altitude loss keep their
    original criteria. An airborne HOLD never passes the normal landing trial.
    """
    common_args = dict(vision_rows=vision_rows, bridge_events=bridge_events,
        ground_contact=ground_contact, deck_contact=deck_contact,
        autodisarmed=autodisarmed, final_armed=final_armed, start_sim_s=start_sim_s)
    if scenario in ('absent', 'lost'):
        return evaluate_rtl_landing(rows, scenario=scenario, **common_args)
    if scenario == 'terminal-loss':
        return _terminal_loss(rows, **common_args)
    if scenario not in ('visible', 'late'):
        return _finish(dict(passed=False, scenario=scenario,
                            checks={'scenario_valid': False}))

    old = evaluate_rtl_landing(rows, scenario=scenario, **common_args)
    result = {key: value for key, value in old.items() if key in _COMMON_METRICS}
    checks = {key: value for key, value in old['checks'].items() if key in _COMMON_CHECKS}
    result.update(passed=False, scenario=scenario, checks=checks)
    if not checks.get('physical_sample_timestamps_valid'):
        return _finish(result)

    physical = evaluate_landing(rows, first_contact=deck_contact,
        last_contact_sim_s=last_contact_sim_s, landing_start_sim_s=start_sim_s,
        final_armed=final_armed, platform_speed_mps=platform_speed_mps,
        coarse_approach_error_m=None, autodisarmed=autodisarmed)
    # A returning aircraft starts away from HOME, so the old single-phase LAND
    # and coarse-approach distance checks do not describe this scenario. Keep all
    # physical measurement, contact, accuracy, velocity and GPS-bias checks.
    checks.update({key: value for key, value in physical['checks'].items()
        if key not in ('land_mode_entire_trial', 'coarse_gps_miss_7m')})
    result.update({key: value for key, value in physical.items()
        if key not in ('checks', 'passed', 'failed_checks')})
    checks['no_ground_contact'] = ground_contact is None
    checks['fc_mode_sequence_rtl_land_guided_land'] = _modes(rows) == [6, 9, 4, 9]
    checks['final_fc_disarmed'] = bool(rows) and _flag(rows[-1].get('armed')) is False
    checks['first_acquired_exposure_matched'] = old.get('first_acquired_exposure_matched') is True
    if scenario == 'late':
        for key in ('late_camera_reveal_observed', 'descent_before_first_seen'):
            checks[key] = old['checks'].get(key, False)
        if 'descent_before_first_seen_m' in old:
            result['descent_before_first_seen_m'] = old['descent_before_first_seen_m']

    policies = _policies(bridge_events)
    stamps = [_exact_ns(event.get('monotonic_ns')) for event, _ in policies]
    checks['policy_monotonic_timestamps_valid'] = bool(stamps) and all(
        stamp is not None for stamp in stamps) and all(a <= b for a, b in zip(stamps, stamps[1:]))
    terminal = [(event, policy) for event, policy in policies
                if policy.get('state') in ('ALIGN', 'DESCEND', 'COMMIT', 'LANDED')]
    expected = ('ALIGN', 'DESCEND', 'COMMIT', 'LANDED')
    indices = {state: next((i for i, (_, policy) in enumerate(policies)
                            if policy.get('state') == state), None) for state in expected}
    checks['terminal_states_observed_in_order'] = all(indices[state] is not None for state in expected)
    if checks['terminal_states_observed_in_order']:
        checks['terminal_states_observed_in_order'] = all(
            indices[a] < indices[b] for a, b in zip(expected, expected[1:]))
    checks['terminal_modes_confirmed_by_fc'] = bool(terminal) and all(
        policy.get('confirmed_mode') == (4 if policy.get('state') in ('ALIGN', 'DESCEND') else 9)
        and _value(event, 'fc_mode') == policy.get('confirmed_mode') for event, policy in terminal)
    checks['no_brake_during_successful_approach'] = all(
        policy.get('state') not in ('HOLD_REQUESTED', 'HOLD')
        and not (isinstance(event.get('mode_command'), dict)
                 and event['mode_command'].get('requested_mode') == 17)
        for event, policy in policies)
    camera = _camera_index(vision_rows, start_sim_s, result['duration_s'])
    alignment = [(event, policy) for event, policy in policies
                 if policy.get('state') in ('ALIGN', 'DESCEND')]
    active_alignment = [(event, policy) for event, policy in alignment
                        if policy.get('velocity_ned_mps') is not None]
    checks['terminal_observations_match_camera_exposures'] = bool(active_alignment) and all(
        _exposure(event, camera) is not None for event, _ in active_alignment)
    checks['image_center_matches_recorded_detection'] = bool(active_alignment)
    for event, policy in active_alignment:
        bounds = _bounds(_exposure(event, camera))
        center = _vector(policy.get('image_center_error_norm'), 2)
        if (bounds is None or center is None or
                abs(center[0]-((bounds[0]+bounds[2])/2-.5)) > 1e-9 or
                abs(center[1]-((bounds[1]+bounds[3])/2-.5)) > 1e-9):
            checks['image_center_matches_recorded_detection'] = False
    checks['stability_flags_match_measurements'] = bool(alignment)
    checks['unstable_horizontal_prevents_descent'] = bool(alignment)
    checks['stale_observation_pauses_control'] = bool(alignment)
    for event, policy in alignment:
        capture = _exact_ns(policy.get('last_capture_mono_ns'))
        stamp = _exact_ns(event.get('monotonic_ns'))
        if capture is not None and stamp is not None and stamp-capture > 250_000_000:
            # Between the 250 ms command deadline and the 500 ms loss latch,
            # ALIGN retains the last numeric measurements for diagnostics.
            # They do not certify current stability. DESCEND -> ALIGN may also
            # reset the height reference without recomputing these old gates.
            # Accept only a proven expired exposure and an inactive controller;
            # never exempt a stale descent, sent command or retained dwell.
            flags_cleared = (policy.get('stable_horizontal') is False
                             and policy.get('stable_alignment') is False)
            command = event.get('velocity_command')
            paused = (policy.get('state') == 'ALIGN'
                      and _exposure(event, camera, max_age_ns=500_000_000) is not None
                      and flags_cleared and policy.get('velocity_ned_mps') is None
                      and event.get('velocity_command_ned_mps') is None
                      and (command is None or isinstance(command, dict)
                           and _flag(command.get('sent')) is False)
                      and _value(policy, 'stable_for_s') == 0
                      and _value(policy, 'commit_stable_for_s') == 0)
            checks['stale_observation_pauses_control'] &= paused
            checks['stability_flags_match_measurements'] &= flags_cleared
            continue
        gates = _stability_values(policy)
        reported = policy.get('stability_gates')
        horizontal = all(gates[key] for key in _GATES[:5])
        stable = all(gates.values())
        if (not isinstance(reported, dict)
                or any(_flag(reported.get(key)) != gates[key] for key in _GATES)
                or _flag(policy.get('stable_horizontal')) != horizontal
                or _flag(policy.get('stable_alignment')) != stable):
            checks['stability_flags_match_measurements'] = False
        command = _vector(policy.get('velocity_ned_mps'), 3)
        if (policy.get('velocity_ned_mps') is not None and command is None
                or command is not None and not horizontal and command[2] > 1e-6):
            checks['unstable_horizontal_prevents_descent'] = False

    sent_velocities = [(event, policy, event['velocity_command']) for event, policy in policies
        if isinstance(event.get('velocity_command'), dict)
        and _flag(event['velocity_command'].get('sent')) is True]
    checks['guided_velocity_commands_sent'] = bool(sent_velocities)
    checks['sent_velocities_match_confirmed_policy'] = bool(sent_velocities) and all(
        policy.get('state') in ('ALIGN', 'DESCEND')
        and policy.get('confirmed_mode') == 4 and _value(event, 'fc_mode') == 4
        and _vector(command.get('velocity_ned_mps'), 3) is not None
        and command['velocity_ned_mps'] == policy.get('velocity_ned_mps')
        and _exposure(event, camera) is not None
        for event, policy, command in sent_velocities)

    descents = []
    previous = None
    for index, (event, policy) in enumerate(policies):
        state = policy.get('state')
        if state == 'DESCEND' and previous != 'DESCEND':
            descents.append(index)
        previous = state
    checks['continuous_stable_alignment_for_2s'] = bool(descents)
    checks['alignment_dwell_at_1_to_2m'] = bool(descents)
    spans = []
    for index in descents:
        event, policy = policies[index]
        stable = []
        for prior_event, prior_policy in reversed(policies[:index+1]):
            if (prior_policy.get('state') not in ('ALIGN', 'DESCEND')
                    or not all(_stability_values(prior_policy).values())
                    or _flag(prior_policy.get('stable_alignment')) is not True
                    or _exposure(prior_event, camera) is None):
                break
            capture = _exact_ns(prior_policy.get('last_capture_mono_ns'))
            if not stable or capture != stable[-1][0]:
                stable.append((capture, prior_policy))
        stable.reverse()
        span = (stable[-1][0]-stable[0][0])/1e9 if len(stable) >= 2 else 0.
        spans.append(span)
        # One exposure interval (<=50ms) accounts for journal sampling at the
        # beginning of the gate. A reported timer alone cannot certify dwell.
        if (not math.isfinite(_value(policy, 'stable_for_s'))
                or _value(policy, 'stable_for_s') < 2. or span < 1.95
                or any(not 0 < b[0]-a[0] <= 250_000_000 for a, b in zip(stable, stable[1:]))):
            checks['continuous_stable_alignment_for_2s'] = False
        # The first centring dwell belongs at 1–2 m. If descent later needs
        # re-centring, that new dwell holds its current lower measured height.
        if index == descents[0] and (not stable or any(
                not 1 <= _value(item, 'height_m') <= 2 for _, item in stable)):
            checks['alignment_dwell_at_1_to_2m'] = False
    if spans:
        result['minimum_alignment_dwell_observed_s'] = min(spans)

    commits = [(event, policy) for event, policy in policies
               if policy.get('state') == 'COMMIT_REQUESTED']
    checks['commit_has_fresh_centered_observation'] = bool(commits)
    checks['commit_follows_stable_terminal_descent'] = bool(commits and descents)
    if commits:
        event, policy = commits[0]
        gates = _stability_values(policy)
        bounds = _bounds(_exposure(event, camera))
        camera_height = _value(policy, 'camera_down_m')
        # Check the actual recorded outline, independently of the controller's
        # reported adaptive threshold. A higher commit is justified only when
        # the outline has consumed 84% of the centred field, and never >0.9 m.
        outline_fill = (2 * max(.5-bounds[0], .5-bounds[1], bounds[2]-.5, bounds[3]-.5)
                        if bounds is not None else 0.)
        commit_geometry_valid = (0 < camera_height <= .65 or
                                 .65 < camera_height <= .9 and outline_fill >= .84)
        checks['commit_has_fresh_centered_observation'] = (
            _exposure(event, camera) is not None
            and all(gates[key] for key in _GATES[:5])
            and bounds is not None and 0 < bounds[0] < bounds[2] < 1
            and 0 < bounds[1] < bounds[3] < 1
            and max(abs((bounds[0]+bounds[2])/2-.5), abs((bounds[1]+bounds[3])/2-.5)) <= .04
            and commit_geometry_valid)
        checks['commit_follows_stable_terminal_descent'] = (
            bool(descents) and _value(policy, 'commit_stable_for_s') >= .5
            and _exact_ns(event.get('monotonic_ns')) is not None
            and _exact_ns(policies[descents[0]][0].get('monotonic_ns')) is not None
            and event['monotonic_ns'] > policies[descents[0]][0]['monotonic_ns'])
        result['commit_camera_height_m'] = _value(policy, 'camera_down_m')
        result['commit_outline_fill_norm'] = outline_fill

    checks['physical_airborne_before_landed_state'] = any(
        policy.get('state') == 'LANDED' and _flag(policy.get('observed_in_air')) is True
        for _, policy in policies)
    touchdown = result.get('touchdown_time_s')
    used = [_exposure(event, camera) for event, _ in policies]
    used = [row for row in used if row is not None and isinstance(touchdown, (int, float))
            and row['t'] <= touchdown]
    image_age = touchdown-max(row['t'] for row in used) if used else None
    result['last_used_image_to_touchdown_s'] = image_age
    checks['fresh_visual_measurement_before_touchdown'] = image_age is not None and 0 <= image_age < 2.
    return _finish(result)
