"""Evaluate recorded RTL/vision trials; never supply flight commands.

The criteria below describe bounded Gazebo/SITL trials, not hardware validation.
Positions retain each body's own simulation timestamp. A requested mode is not
flight evidence: both FC telemetry and the companion's confirmation are needed.
"""
import math

from landing_metrics import (LANDING_LEGS, POSITION_KEYS, _body_samples,
                             _combined_measurement, _interpolate, _value)


def _flag(value):
    if value is True or value == 'True' or value == 'true' or value == 1:
        return True
    if value is False or value == 'False' or value == 'false' or value == 0:
        return False
    return None


def _modes(rows):
    result = []
    for row in rows:
        value = _value(row, 'mode')
        if not result or value != result[-1]:
            result.append(value)
    return result


def _exact_ns(value):
    """Retain nanosecond identity across JSON integers and CSV decimal strings."""
    if type(value) is int:
        return value if value >= 0 else None
    if isinstance(value, str) and value.isascii() and value.isdigit():
        return int(value)
    return None


def _ground_pair(pair):
    if not isinstance(pair, (list, tuple)) or len(pair) != 2:
        return False
    names = [str(name).split('::') for name in pair]
    def leg(parts):
        return 'iris' in parts and parts[-1] in LANDING_LEGS
    def ground(parts):
        return parts[-3:] == ['ground', 'ground', 'ground']
    return leg(names[0]) and ground(names[1]) or leg(names[1]) and ground(names[0])


def _finish(result):
    result['failed_checks'] = [key for key, passed in result['checks'].items() if not passed]
    result['passed'] = not result['failed_checks']
    return result


def evaluate_rtl_landing(rows, *, scenario, vision_rows, bridge_events,
                         ground_contact, deck_contact, autodisarmed,
                         final_armed, start_sim_s):
    """Return JSON-ready measured results and explicit acceptance checks.

    ``t``, ``drone_t`` and ``pad_t`` are elapsed simulation seconds, while camera
    and contact records use absolute simulation seconds. Camera rows after the
    last physical row are excluded from this completed observation interval.
    ``published`` in camera rows means sent to local IPC; only the bridge's
    LANDING_TARGET event proves that the observation reached the MAVLink sender.
    """
    checks = {}
    result = {'passed': False, 'checks': checks, 'scenario': scenario}
    checks['scenario_valid'] = scenario in ('visible', 'late', 'lost', 'absent')
    checks['start_sim_time_valid'] = (isinstance(start_sim_s, (int, float))
        and not isinstance(start_sim_s, bool) and math.isfinite(start_sim_s))
    if not all(checks.values()):
        return _finish(result)

    clean = []
    malformed = False
    for row in rows:
        values = {key: _value(row, key) for key in ('t',) + POSITION_KEYS}
        if (not all(math.isfinite(value) for value in values.values())
                or values['t'] < 0 or clean and values['t'] < clean[-1]['t']):
            malformed = True
            continue
        item = dict(row, **values)
        if clean and values['t'] == clean[-1]['t']:
            # Multiple callbacks can share world time, but cannot rewrite a pose
            # carrying the same individual exposure time (_body_samples checks).
            if any(item[key] != clean[-1][key] for key in POSITION_KEYS):
                malformed = True
            clean[-1] = item
        else:
            clean.append(item)
    checks['physical_rows_valid'] = not malformed and len(clean) >= 3
    if not checks['physical_rows_valid']:
        return _finish(result)
    series = {body: _body_samples(clean, body) for body in ('drone', 'pad')}
    checks['physical_sample_timestamps_valid'] = all(
        samples is not None and len(samples) >= 3 for samples in series.values())
    if not checks['physical_sample_timestamps_valid']:
        return _finish(result)
    checks['physical_poses_fresh'] = all(0 <= _value(row, key) <= .2 for row in clean
        for key in ('drone_pose_age_s', 'pad_pose_age_s'))
    checks['gps_telemetry_fresh'] = all(0 <= _value(row, 'gps_age_s') <= 1 for row in clean)
    for prefix, values in (
        ('gps', [(_value(row, 'gps_error_n_m'), _value(row, 'gps_error_e_m')) for row in clean]),
        ('fc', [(_value(row, 'fc_n') - row['drone_n'], _value(row, 'fc_e') - row['drone_e']) for row in clean])):
        finite = all(math.isfinite(value) for pair in values for value in pair)
        north = sum(pair[0] for pair in values) / len(values)
        east = sum(pair[1] for pair in values) / len(values)
        checks['gps_bias_measured_7m' if prefix == 'gps' else 'fc_navigation_really_biased'] = (
            finite and 6 < north < 8 and abs(east) < 1)
        if finite:
            result[f'mean_{prefix}_bias_north_m'] = north
            result[f'mean_{prefix}_bias_east_m'] = east

    end = clean[-1]['t']
    final_time = min(samples[-1]['t'] for samples in series.values())
    final = _combined_measurement(series, final_time, _interpolate)
    checks['final_physical_positions_aligned'] = final is not None and 0 <= end - final_time <= .2
    if final is None:
        return _finish(result)
    result.update(duration_s=end, final_physical_time_s=final_time,
        final_error_m=math.hypot(final['drone_n'] - final['pad_n'], final['drone_e'] - final['pad_e']),
        final_height_over_deck_m=final['drone_z'] - final['pad_z'] - 1,
        final_height_over_ground_m=final['drone_z'],
        physical_descent_from_start_m=series['drone'][0]['drone_z'] - final['drone_z'])

    camera = []
    camera_valid = True
    previous = -math.inf
    for row in vision_rows:
        stamp = _value(row, 'sim_time_s')
        published, masked = _flag(row.get('published')), _flag(row.get('image_masked'))
        if not math.isfinite(stamp) or stamp < previous or published is None or masked is None:
            camera_valid = False
            continue
        previous = stamp
        elapsed = stamp - start_sim_s
        if 0 <= elapsed <= end:
            camera.append(dict(row, t=elapsed, published=published, image_masked=masked))
    checks['camera_records_valid'] = camera_valid and bool(camera)
    observed = [row for row in camera if row['published']]
    checks['only_single_id0_published'] = all(_value(row, 'marker_id') == 0 for row in observed)
    checks['masked_frames_never_published'] = all(not row['published'] for row in camera if row['image_masked'])
    result['camera_published_count'] = len(observed)
    result['first_camera_detection_time_s'] = observed[0]['t'] if observed else None
    if observed:
        result['first_seen_time_s'] = observed[0]['t']

    policies = [(index, event, event['rtl_policy']) for index, event in enumerate(bridge_events)
        if isinstance(event.get('rtl_policy'), dict)]
    checks['bridge_policy_log_present'] = bool(policies)
    checks['no_policy_error_or_override'] = all(policy.get('state') not in ('ERROR', 'OVERRIDDEN')
        for _, _, policy in policies)
    target_events = [(index, event) for index, event in enumerate(bridge_events)
        if event.get('command') == 'LANDING_TARGET']
    result['landing_target_count'] = len(target_events)
    # The initial edge-of-frame camera detection need not qualify for flight
    # takeover. Link the FIRST actual MAVLink target to its exact camera exposure
    # instead of guessing from nearest timestamps or a later accepted target.
    first_acquired = None
    first_target_sent_ns = None
    if target_events:
        first_target = target_events[0][1]
        observation = first_target.get('observation')
        capture_ns = _exact_ns(observation.get('capture_mono_ns')) if isinstance(observation, dict) else None
        matching = [row for row in camera if capture_ns is not None
            and _exact_ns(row.get('capture_mono_ns')) == capture_ns]
        sent_ns = _exact_ns(first_target.get('monotonic_ns'))
        if (len(matching) == 1 and matching[0]['published'] and not matching[0]['image_masked']
                and _value(matching[0], 'marker_id') == 0
                and sent_ns is not None and capture_ns <= sent_ns):
            first_acquired = matching[0]
            first_target_sent_ns = sent_ns
    result['first_acquired_time_s'] = first_acquired['t'] if first_acquired else None
    result['first_acquired_exposure_matched'] = first_acquired is not None
    mode_sequence = _modes(clean)
    result['mode_sequence'] = mode_sequence
    first_land_t = next((row['t'] for row in clean if _value(row, 'mode') == 9), None)
    result['first_land_confirmed_time_s'] = first_land_t

    if scenario == 'absent':
        checks['never_seen_no_camera_target'] = not observed
        checks['never_seen_no_mavlink_target'] = not target_events
        checks['never_seen_no_mode_request'] = all(
            not event.get('mode_command') and not policy.get('seen')
            and policy.get('state') in ('IDLE', 'SEARCHING')
            for _, event, policy in policies)
        checks['rtl_mode_entire_trial'] = mode_sequence == [6]
        pairs = ground_contact.get('collision_pairs', []) if isinstance(ground_contact, dict) else []
        checks['physical_leg_ground_contact'] = bool(pairs) and all(_ground_pair(pair) for pair in pairs)
        contact_t = _value(ground_contact or {}, 'sim_time_s') - start_sim_s
        contact_position = (_interpolate(series['drone'], contact_t, ('drone_n', 'drone_e', 'drone_z'))
            if math.isfinite(contact_t) else None)
        checks['ground_contact_in_trial'] = (0 <= contact_t <= end and contact_position is not None)
        if checks['ground_contact_in_trial']:
            result['touchdown_time_s'] = contact_t
        checks['no_deck_contact'] = deck_contact is None
        checks['fc_autodisarmed'] = autodisarmed is True and final_armed is False and _flag(clean[-1].get('armed')) is False
        checks['remains_on_ground'] = abs(final['drone_z'] - .195) <= .06
        return _finish(result)

    checks['camera_acquired_id0'] = bool(observed) and checks['only_single_id0_published']
    checks['mavlink_target_sent'] = bool(target_events)
    checks['fc_mode_sequence_rtl_land_brake'] = mode_sequence == [6, 9, 17]
    tracking = [(index, event, policy) for index, event, policy in policies
        if policy.get('state') == 'TRACKING' and policy.get('confirmed_mode') == 9
        and _flag(policy.get('seen')) is True and _value(event, 'fc_mode') == 9]
    holds = [(index, event, policy) for index, event, policy in policies
        if policy.get('state') == 'HOLD' and policy.get('confirmed_mode') == 17
        and _flag(policy.get('seen')) is True and _value(event, 'fc_mode') == 17]
    checks['tracking_and_hold_confirmed'] = bool(tracking and holds and tracking[0][0] < holds[0][0])
    checks['hold_never_auto_resumed'] = (bool(holds)
        and all(policy.get('state') == 'HOLD' and policy.get('confirmed_mode') == 17
                and _value(event, 'fc_mode') == 17 for index, event, policy in policies if index >= holds[0][0])
        and all(event.get('command') != 'LANDING_TARGET'
                and not event.get('mode_command') for event in bridge_events[holds[0][0]:])
        and 17 in mode_sequence and mode_sequence[-1] == 17 and mode_sequence.count(17) == 1)
    checks['no_physical_contact_after_loss'] = ground_contact is None and deck_contact is None
    checks['still_armed'] = final_armed is True and autodisarmed is False and all(_flag(row.get('armed')) is True for row in clean)

    # Scenario coverage, not an exception to the flight policy: an early HOLD
    # can be the correct loss response but does not demonstrate a completed
    # visual approach. The separate "lost" trial intentionally stops higher.
    if scenario in ('visible', 'late'):
        checks['approach_final_height_below_5m'] = result['final_height_over_deck_m'] < 5.
    if scenario == 'visible':
        checks['approach_descent_at_least_5m'] = result['physical_descent_from_start_m'] >= 5.

    hold_rows = [row for row in clean if _value(row, 'mode') == 17]
    first_hold_t = hold_rows[0]['t'] if hold_rows else math.inf
    if hold_rows:
        result['hold_confirmed_time_s'] = first_hold_t
    tail = [row for row in series['drone'] if final_time - 5 <= row['t'] <= final_time]
    # Interpolated endpoints make the observation window exactly five simulation
    # seconds; body exposure times, not collector receipt times, drive velocities.
    endpoints = [_interpolate(series['drone'], t, ('drone_n', 'drone_e', 'drone_z'))
        for t in (final_time - 5, final_time)]
    if all(point is not None for point in endpoints):
        tail = [dict(endpoints[0], t=final_time - 5)] + [row for row in tail
            if final_time - 5 < row['t'] < final_time] + [dict(endpoints[1], t=final_time)]
    checks['hold_observed_for_5s'] = (len(tail) >= 3 and tail[-1]['t'] - tail[0]['t'] >= 4.9
        and tail[0]['t'] >= first_hold_t
        and all(0 < b['t'] - a['t'] <= .2 for a, b in zip(tail, tail[1:])))
    checks['physical_descent_stopped'] = False
    checks['physical_horizontal_motion_stopped'] = False
    checks['landing_gear_clear_of_surface'] = False
    if checks['hold_observed_for_5s']:
        dt = tail[-1]['t'] - tail[0]['t']
        vertical = (tail[-1]['drone_z'] - tail[0]['drone_z']) / dt
        span = max(row['drone_z'] for row in tail) - min(row['drone_z'] for row in tail)
        distance = sum(math.hypot(b['drone_n'] - a['drone_n'], b['drone_e'] - a['drone_e'])
            for a, b in zip(tail, tail[1:]))
        horizontal = distance / dt
        result.update(hold_height_span_m=span, hold_vertical_speed_mps=vertical,
                      hold_horizontal_speed_mps=horizontal)
        checks['physical_descent_stopped'] = abs(vertical) < .05 and span < .15
        checks['physical_horizontal_motion_stopped'] = horizontal < .15
        clearances = []
        for row in tail:
            pad = _interpolate(series['pad'], row['t'], ('pad_n', 'pad_e', 'pad_z'))
            if pad is None:
                break
            # The 3m deck may lie under a landing leg even when the COG is just
            # outside it. A conservative 30cm footprint covers that boundary.
            over_deck = abs(row['drone_n'] - pad['pad_n']) <= 1.8 and abs(row['drone_e'] - pad['pad_e']) <= 1.8
            surface = pad['pad_z'] + 1 if over_deck else 0.
            clearances.append(row['drone_z'] - .195 - surface)
        if len(clearances) == len(tail):
            result['hold_min_gear_clearance_m'] = min(clearances)
            checks['landing_gear_clear_of_surface'] = min(clearances) > .02

    if scenario == 'late':
        masked = [row for row in camera if row['image_masked']]
        checks['late_camera_reveal_observed'] = bool(masked and observed and masked[0]['t'] < observed[0]['t']
            and not any(row['published'] for row in camera if row['t'] <= masked[-1]['t']))
        first = (_interpolate(series['drone'], observed[0]['t'], ('drone_z',)) if observed else None)
        descent = series['drone'][0]['drone_z'] - first['drone_z'] if first else None
        if descent is not None:
            result['descent_before_first_seen_m'] = descent
        checks['descent_before_first_seen'] = descent is not None and descent >= .5
    if scenario == 'lost':
        masked = [row for row in camera if row['image_masked']]
        first_mask_capture_ns = _exact_ns(masked[0].get('capture_mono_ns')) if masked else None
        checks['deliberate_loss_after_acquisition'] = bool(observed and masked
            and first_land_t is not None and first_acquired is not None
            and 5.5 <= masked[0]['t'] - first_land_t <= 6.5
            and first_acquired['t'] < masked[0]['t']
            and first_mask_capture_ns is not None and first_target_sent_ns < first_mask_capture_ns
            and masked[-1]['t'] - masked[0]['t'] >= 7.
            and all(not row['published'] for row in masked))
        checks['hold_follows_deliberate_loss'] = bool(masked and masked[0]['t'] <= first_hold_t <= masked[0]['t'] + 3.)
        reappeared = [row for row in observed if masked and row['t'] > masked[-1]['t']]
        checks['marker_reappeared_during_latched_hold'] = bool(reappeared and first_hold_t < reappeared[0]['t']
            and all(_value(row, 'mode') == 17 for row in clean if row['t'] >= reappeared[0]['t']))
        if masked:
            result['masked_interval_s'] = [masked[0]['t'], masked[-1]['t']]
        if reappeared:
            result['marker_reappeared_time_s'] = reappeared[0]['t']
    return _finish(result)
