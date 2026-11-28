#!/usr/bin/env python3
"""Offline evidence: last measured camera exposure versus physical touchdown."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from landing_metrics import _body_samples, _combined_measurement, _interpolate


def summarize(session):
    report = json.loads((session/'result.json').read_text())
    start = json.loads((session/'landing-start.json').read_text())['sim_time_s']
    stop = report.get('touchdown_time_s', report['duration_s'])
    with (session/'landing-vision.csv').open(newline='') as stream:
        observations = [r for r in csv.DictReader(stream)
                        if r['published'] == 'True' and 0 <= float(r['sim_time_s'])-start <= stop]
    with (session/'landing-trajectory.csv').open(newline='') as stream:
        rows = [{k: float(v) for k,v in r.items()
                 if k in ('t','drone_t','pad_t','drone_n','drone_e','drone_z','pad_n','pad_e','pad_z')}
                for r in csv.DictReader(stream)]
    sent = set()
    journal_paths = sorted((session/'logs').glob('landing_*.jsonl'))
    for path in journal_paths:
        for line in path.read_text().splitlines():
            event = json.loads(line)
            if event.get('command') == 'LANDING_TARGET':
                sent.add(event['observation']['capture_mono_ns'])
    result = {'session': session.name, 'scope': 'Recorded Gazebo camera; offline analysis, no controls',
              'published_exposures_before_contact_or_end': len(observations),
              'bridge_confirmed_exposures': sum(int(r['capture_mono_ns']) in sent for r in observations),
              'source_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in [session/'landing-vision.csv',session/'landing-trajectory.csv',*journal_paths]}}
    if observations:
        last = observations[-1]
        t = float(last['sim_time_s'])-start
        series = {body: _body_samples(rows, body) for body in ('drone','pad')}
        physical = _combined_measurement(series,t,_interpolate) if all(series.values()) else None
        result.update(last_published_time_s=t, last_marker_id=int(last['marker_id']),
                      last_marker_edge_px=float(last['edge_px']),
                      last_reprojection_error_px=float(last['reprojection_error_px']),
                      last_camera_down_m=float(last['down_m']),
                      last_exposure_confirmed_by_bridge=int(last['capture_mono_ns']) in sent,
                      longest_gap_between_published_exposures_s=max(
                          (float(b['sim_time_s'])-float(a['sim_time_s']) for a,b in zip(observations,observations[1:])),default=0))
        if 'touchdown_time_s' in report:
            result['last_exposure_to_contact_s'] = report['touchdown_time_s']-t
            result['terminal_segment'] = 'Estimator prediction after last observed exposure; not continuous visual observation to contact'
        if physical:
            result['height_over_deck_at_last_exposure_m'] = physical['drone_z']-physical['pad_z']-1
            result['xy_error_at_last_exposure_m'] = math.hypot(physical['drone_n']-physical['pad_n'],physical['drone_e']-physical['pad_e'])
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',type=Path,action='append',required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    result = {'sessions':[summarize(path) for path in args.session]}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))
