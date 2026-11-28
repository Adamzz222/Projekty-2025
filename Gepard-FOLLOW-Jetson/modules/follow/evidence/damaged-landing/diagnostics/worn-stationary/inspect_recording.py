import collections
import csv
import json
from pathlib import Path
import cv2
import numpy as np

root = Path(__file__).resolve().parents[2]
source = root/'test-results/20261024_220744_centered_visible_ad3b9e'
output = Path(__file__).resolve().parent
start = json.loads((source/'landing-start.json').read_text())['sim_time_s']
rows = list(csv.DictReader((source/'landing-vision.csv').open()))
trajectory = list(csv.DictReader((source/'landing-trajectory.csv').open()))
video_rows = []
last_video = 0.
for row in rows:
    timestamp = float(row['sim_time_s'])
    if timestamp-last_video >= .1:
        video_rows.append(row)
        last_video = timestamp
groups = []
for row in rows:
    t = float(row['sim_time_s'])-start
    if not groups or groups[-1]['status'] != row['status']:
        groups.append(dict(status=row['status'], start=t, end=t, count=0))
    groups[-1]['end'] = t
    groups[-1]['count'] += 1
cap = cv2.VideoCapture(str(source/'landing-camera.avi'))
assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) == len(video_rows)
frames = []
for name, target in [('before_terminal_loss', 135.598), ('first_clipped_recorded_frame', 135.73)]:
    index, row = min(enumerate(video_rows), key=lambda pair: abs(float(pair[1]['sim_time_s'])-target))
    cap.set(cv2.CAP_PROP_POS_FRAMES, index)
    ok, bgr = cap.read()
    assert ok
    destination = output/(name+'.png')
    assert cv2.imwrite(str(destination), bgr)
    frames.append(dict(name=name, avi_index=index, simulation_time_s=float(row['sim_time_s']),
                       time_from_rtl_s=float(row['sim_time_s'])-start,
                       original_vision_row=row, image=destination.name))
cap.release()
mode_changes = []
for row in trajectory:
    if not mode_changes or row['mode'] != mode_changes[-1]['mode']:
        mode_changes.append({k:row[k] for k in ['t','mode','drone_z','error_m']})
rejected_poses = [dict(time_from_rtl_s=float(row['sim_time_s'])-start, **row)
                  for row in rows if row['status'] not in ('OBSERVED', 'MARKER_LOST')]
logs = [json.loads(line) for path in (source/'logs').glob('landing_*.jsonl') for line in path.read_text().splitlines()]
host = np.array([int(row['capture_mono_ns']) for row in rows], np.int64)
sim = np.array([float(row['sim_time_s'])-start for row in rows])
selected = []
states = []
for row in logs:
    if not host[0] <= row['monotonic_ns'] <= host[-1]:
        continue
    t = float(np.interp(row['monotonic_ns'], host, sim))
    policy = row.get('rtl_policy') or {}
    if not states or states[-1]['state'] != policy.get('state'):
        states.append(dict(t=t, state=policy.get('state'), reason=policy.get('reason')))
    if 45 <= t <= 50:
        selected.append(dict(t=t, mode=row.get('fc_mode'), **{k: policy.get(k) for k in
             ['state','reason','attitude_deg','angular_rates_deg_s','height_m','camera_down_m','relative_ned_m','image_center_error_norm']}))
report = dict(session=source.name, rtl_start_sim_s=start,
    all_status_counts=dict(collections.Counter(row['status'] for row in rows)),
    status_intervals=groups, pose_rejections=rejected_poses, mode_changes=mode_changes,
    frame_count=len(video_rows), frames=frames, control_states=states,
    control_near_loss=selected,
    note='Actual AVI frames; unchanged capture order reconstructed using the original >=0.1 s SIM recording condition. AVI is 960x600 with HUD added after detection, so it cannot reproduce original 1920x1200 sensor detections.')
(output/'diagnostic.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps(dict(status_intervals=[g for g in groups if g['end']>43],
    pose_rejection_times=[r['time_from_rtl_s'] for r in rejected_poses],
    mode_changes=mode_changes, control_states=states,
    selected_control=[min(selected, key=lambda row: abs(row['t']-t)) for t in (45,46,47,48,48.322,48.8,49.411,49.576,49.93)],
    frames=frames), indent=2))
