"""Evaluation only: certify physical landing evidence, never produce controls.

Rows use elapsed simulation seconds in ``t``. Each body's positions retain its
own physics exposure time in ``drone_t`` / ``pad_t``, on the same elapsed clock.
Physical positions are Gazebo observations; GPS values are independent sensor
telemetry. Missing evidence fails a check instead of being filled from the
platform command or GPS.
"""
import math


POSITION_KEYS = ('drone_n', 'drone_e', 'drone_z', 'pad_n', 'pad_e', 'pad_z')
LANDING_LEGS = frozenset(f'{end}_{side}_leg_collision'
    for end in ('front', 'rear') for side in ('left', 'right'))


def _value(row, key):
    try:
        value = float(row[key])
        return value if math.isfinite(value) else math.nan
    except (KeyError, TypeError, ValueError, OverflowError):
        return math.nan


def _leg_deck_pair(pair):
    """A rotor/body strike is not a successful first touchdown."""
    names = [str(n).split('::') for n in pair]
    aircraft = [n for n in names if 'iris' in n]
    return (bool(aircraft) and all(n[-1] in LANDING_LEGS for n in aircraft)
        and any('::'.join(n).endswith('follow_car::deck::landing_deck') for n in names))


def _body_samples(rows, body):
    """Deduplicate repeated callbacks, never retimestamp an old physical pose."""
    samples = []
    keys = tuple(f'{body}_{axis}' for axis in ('n', 'e', 'z'))
    for row in rows:
        stamp = _value(row, f'{body}_t')
        if not math.isfinite(stamp) or not -.000001 <= row['t']-stamp <= .2:
            return None
        sample = {'t': stamp, **{key: row[key] for key in keys}}
        if samples and stamp < samples[-1]['t']:
            return None
        if samples and stamp == samples[-1]['t']:
            if any(sample[key] != samples[-1][key] for key in keys):
                return None
            continue
        samples.append(sample)
    return samples


def _interpolate(samples, t, keys):
    before = next((r for r in reversed(samples) if r['t'] <= t), None)
    after = next((r for r in samples if r['t'] >= t), None)
    if before is None or after is None or after['t']-before['t'] > .15:
        return None
    dt = after['t']-before['t']
    fraction = (t-before['t'])/dt if dt else 0
    return {k: before[k]+fraction*(after[k]-before[k]) for k in keys}


def _precontact_velocity(samples, t, keys):
    # Only pre-impact samples: post-contact friction must not hide a fast hit.
    recent = [r for r in samples if t-.35 <= r['t'] <= t]
    if len(recent) < 2 or t-recent[-1]['t'] > .1:
        return None
    latest = recent[-1]
    earlier = next((r for r in reversed(recent) if latest['t']-r['t'] >= .15), None)
    if earlier is None:
        return None
    measured = [r for r in recent if r['t'] >= earlier['t']]
    if any(b['t']-a['t'] > .15 for a,b in zip(measured, measured[1:])):
        return None
    dt = latest['t']-earlier['t']
    return {k: (latest[k]-earlier[k])/dt for k in keys}


def _combined_measurement(series, t, operation):
    result = {}
    for body, samples in series.items():
        value = operation(samples, t, tuple(f'{body}_{axis}' for axis in ('n', 'e', 'z')))
        if value is None:
            return None
        result.update(value)
    return result


def evaluate_landing(rows, *, first_contact, last_contact_sim_s,
                     landing_start_sim_s, final_armed, platform_speed_mps,
                     coarse_approach_error_m, autodisarmed=False,
                     expect_hold=False, drop_at_s=-1, drop_duration_s=0):
    """Return JSON-ready checks/metrics. All required checks must pass.

This is a bounded simulation acceptance criterion, not hardware certification.
No command data is used as a substitute for measured platform movement.
``last_contact_sim_s`` is the most recent stored contact at or before the final
trajectory row's absolute simulation time. Later transport callbacks must not
be included in that completed interval; future contact ages fail this check.
"""
    checks = {}
    result = {'passed': False, 'checks': checks}
    clean = []
    malformed = False
    for row in rows:
        numeric = {k: _value(row, k) for k in ('t',)+POSITION_KEYS}
        if not all(math.isfinite(v) for v in numeric.values()):
            malformed = True
            continue
        if clean and numeric['t'] < clean[-1]['t']:
            malformed = True
            continue
        item = dict(row, **numeric)
        if clean and numeric['t'] == clean[-1]['t']:
            clean[-1] = item
        else:
            clean.append(item)
    checks['physical_rows_valid'] = not malformed and len(clean) >= 3
    if not checks['physical_rows_valid']:
        result['failed_checks'] = ['physical_rows_valid']
        return result
    series = {body: _body_samples(clean, body) for body in ('drone', 'pad')}
    checks['physical_sample_timestamps_valid'] = all(value is not None and len(value) >= 3 for value in series.values())
    if not checks['physical_sample_timestamps_valid']:
        result['failed_checks'] = ['physical_sample_timestamps_valid']
        return result
    checks['land_mode_entire_trial'] = all(_value(r, 'mode') == 9 for r in clean)
    checks['physical_poses_fresh'] = all(0 <= _value(r,key) <= .2 for r in clean
        for key in ('drone_pose_age_s','pad_pose_age_s'))
    checks['coarse_gps_miss_7m'] = isinstance(coarse_approach_error_m, (int,float)) and 6 < coarse_approach_error_m < 8
    ages = [_value(r,'gps_age_s') for r in clean]
    north = [_value(r,'gps_error_n_m') for r in clean]
    east = [_value(r,'gps_error_e_m') for r in clean]
    checks['gps_telemetry_fresh'] = all(0 <= a <= 1 for a in ages)
    checks['gps_bias_measured_7m'] = all(math.isfinite(n) and math.isfinite(e) for n,e in zip(north,east)) and 6 < sum(north)/len(north) < 8 and abs(sum(east)/len(east)) < 1
    if checks['gps_bias_measured_7m']:
        result['mean_gps_bias_north_m'] = sum(north)/len(north)
        result['mean_gps_bias_east_m'] = sum(east)/len(east)
    fc_north = [_value(r,'fc_n')-r['drone_n'] for r in clean]
    fc_east = [_value(r,'fc_e')-r['drone_e'] for r in clean]
    checks['fc_navigation_really_biased'] = (all(math.isfinite(v) for v in fc_north+fc_east)
        and 6 < sum(fc_north)/len(fc_north) < 8 and abs(sum(fc_east)/len(fc_east)) < 1)
    if checks['fc_navigation_really_biased']:
        result['mean_fc_bias_north_m'] = sum(fc_north)/len(fc_north)
        result['mean_fc_bias_east_m'] = sum(fc_east)/len(fc_east)
    result['duration_s'] = clean[-1]['t']
    final_time = min(samples[-1]['t'] for samples in series.values())
    final_point = _combined_measurement(series, final_time, _interpolate)
    checks['final_physical_positions_aligned'] = final_point is not None and 0 <= clean[-1]['t']-final_time <= .2
    if final_point is None:
        result['failed_checks'] = [name for name,passed in checks.items() if not passed]
        return result
    result['final_physical_time_s'] = final_time
    result['final_height_over_deck_m'] = final_point['drone_z']-final_point['pad_z']-1
    result['final_error_m'] = math.hypot(final_point['drone_n']-final_point['pad_n'],final_point['drone_e']-final_point['pad_e'])

    if expect_hold:
        end = clean[-1]['t']
        tail = [r for r in clean if end-5 <= r['t'] <= end]
        checks['dropout_actually_observed'] = (drop_at_s >= 0 and drop_at_s+drop_duration_s >= end
            and any(r.get('vision_status') == 'MARKER_LOST' and r['t'] >= drop_at_s for r in clean))
        checks['hold_observation_long_enough'] = (end >= drop_at_s+7 and len(tail) >= 3
            and tail[-1]['t']-tail[0]['t'] >= 4.9)
        checks['no_touchdown_during_loss'] = first_contact is None and _value(clean[-1],'contact_count') == 0
        checks['still_armed'] = final_armed is True
        checks['no_fresh_target_during_hold'] = bool(tail) and all(r.get('vision_status') == 'MARKER_LOST' and 0 <= _value(r,'vision_age_s') <= .5 for r in tail)
        if tail:
            heights = [r['drone_z']-r['pad_z']-1 for r in tail]
            span = max(r['drone_z'] for r in tail)-min(r['drone_z'] for r in tail)
            dz = (tail[-1]['drone_z']-tail[0]['drone_z'])/max(tail[-1]['t']-tail[0]['t'],1e-9)
            result['hold_height_span_m'], result['hold_vertical_speed_mps'] = span, dz
            checks['physical_descent_stopped'] = min(heights) > 3 and span < .4 and abs(dz) < .05
        else:
            checks['physical_descent_stopped'] = False
    else:
        pairs = first_contact.get('collision_pairs', []) if first_contact else []
        checks['physical_deck_contact'] = bool(pairs) and all(_leg_deck_pair(pair) for pair in pairs)
        checks['fc_autodisarmed'] = autodisarmed is True and final_armed is False
        checks['remains_supported'] = abs(result['final_height_over_deck_m']-.195) <= .06
        checks['final_center_error'] = result['final_error_m'] <= .3
        checks['persistent_recent_contact'] = False
        checks['touchdown_position_certified'] = False
        checks['touchdown_relative_speed_certified'] = False
        checks['platform_motion_measured'] = False
        if first_contact:
            t = _value(first_contact, 'sim_time_s')-landing_start_sim_s
            if math.isfinite(t):
                result['touchdown_time_s'] = t
                point = _combined_measurement(series,t,_interpolate)
                velocity = _combined_measurement(series,t,_precontact_velocity)
                if point:
                    error = math.hypot(point['drone_n']-point['pad_n'],point['drone_e']-point['pad_e'])
                    result['touchdown_error_m'] = error
                    checks['touchdown_position_certified'] = error <= .2
                if velocity:
                    relative_horizontal = math.hypot(velocity['drone_n']-velocity['pad_n'], velocity['drone_e']-velocity['pad_e'])
                    relative_vertical = velocity['drone_z']-velocity['pad_z']
                    result.update(touchdown_relative_horizontal_mps=relative_horizontal,
                                  touchdown_relative_vertical_mps=relative_vertical,
                                  measured_pad_east_mps=velocity['pad_e'], measured_pad_north_mps=velocity['pad_n'])
                    checks['touchdown_relative_speed_certified'] = relative_horizontal <= .3 and abs(relative_vertical) < .5
                    checks['platform_motion_measured'] = abs(velocity['pad_e']-platform_speed_mps) <= .1 and abs(velocity['pad_n']) <= .1
                if isinstance(last_contact_sim_s,(int,float)) and math.isfinite(last_contact_sim_s):
                    age = landing_start_sim_s+clean[-1]['t']-last_contact_sim_s
                    result['final_contact_age_s'] = age
                    checks['persistent_recent_contact'] = (0 <= age <= .2
                        and last_contact_sim_s-first_contact['sim_time_s'] >= .1
                        and _value(clean[-1],'contact_count') >= 10)
    result['failed_checks'] = [name for name,passed in checks.items() if not passed]
    result['passed'] = not result['failed_checks']
    return result
