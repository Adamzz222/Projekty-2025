import collections
import csv
import json
from pathlib import Path
import cv2
import numpy as np

root = Path(__file__).resolve().parents[2]
output = Path(__file__).resolve().parent
sessions = [('clean', '20261024_221152_centered_visible_506670'),
            ('moving_worn', '20261024_221946_centered_visible_2904c6')]
reports = []
for label, name in sessions:
    source = root/'test-results'/name
    start = json.loads((source/'landing-start.json').read_text())['sim_time_s']
    rows = list(csv.DictReader((source/'landing-vision.csv').open()))
    trajectory = list(csv.DictReader((source/'landing-trajectory.csv').open()))
    logs = [json.loads(line) for path in (source/'logs').glob('landing_*.jsonl') for line in path.read_text().splitlines()]
    host = np.array([int(row['capture_mono_ns']) for row in rows], np.int64)
    sim = np.array([float(row['sim_time_s'])-start for row in rows])
    states = []
    first_hold = None
    for row in logs:
        if not host[0] <= row['monotonic_ns'] <= host[-1]:
            continue
        t = float(np.interp(row['monotonic_ns'], host, sim))
        policy = row.get('rtl_policy') or {}
        if not states or states[-1]['state'] != policy.get('state'):
            states.append(dict(t=t, state=policy.get('state'), reason=policy.get('reason')))
        if first_hold is None and policy.get('state') in ('HOLD_REQUESTED', 'HOLD'):
            first_hold = dict(t=t, fc_mode=row.get('fc_mode'), bridge_state=row.get('state'),
                              bridge_reason=row.get('reason'), policy=policy, observation=row.get('observation'))
    mode_changes = []
    for row in trajectory:
        if not mode_changes or row['mode'] != mode_changes[-1]['mode']:
            mode_changes.append({k:row[k] for k in ['t','mode','drone_z','error_m']})
    hold_t = first_hold['t']
    published = [row for row in rows if row['published']=='True' and float(row['sim_time_s'])-start <= hold_t]
    last_published = published[-1]
    last_t = float(last_published['sim_time_s'])-start
    groups = []
    for row in rows:
        t = float(row['sim_time_s'])-start
        if not groups or groups[-1]['status'] != row['status']:
            groups.append(dict(status=row['status'], start=t, end=t, count=0))
        groups[-1]['end'] = t
        groups[-1]['count'] += 1
    video_rows, last_video = [], 0.
    for row in rows:
        timestamp = float(row['sim_time_s'])
        if timestamp-last_video >= .1:
            video_rows.append(row)
            last_video = timestamp
    cap = cv2.VideoCapture(str(source/'landing-camera.avi'))
    assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) == len(video_rows)
    frames = []
    for suffix, target in [('before_loss', last_t-.04), ('lost', last_t+.20)]:
        index, row = min(enumerate(video_rows), key=lambda pair: abs(float(pair[1]['sim_time_s'])-start-target))
        cap.set(cv2.CAP_PROP_POS_FRAMES, index)
        ok, bgr = cap.read()
        assert ok
        image_name = label+'_'+suffix+'.png'
        assert cv2.imwrite(str(output/image_name), bgr)
        frames.append(dict(avi_index=index, time_from_rtl_s=float(row['sim_time_s'])-start,
                           original_vision_row=row, image=image_name))
    cap.release()
    rejected_poses = [dict(time_from_rtl_s=float(row['sim_time_s'])-start, **row)
                      for row in rows if row['status'] not in ('OBSERVED', 'MARKER_LOST')]
    report = dict(session=name, label=label, rtl_start_sim_s=start,
        all_status_counts=dict(collections.Counter(row['status'] for row in rows)),
        status_intervals_near_hold=[g for g in groups if g['end']>=hold_t-3],
        pose_rejections=rejected_poses, mode_changes=mode_changes, first_hold=first_hold,
        last_published_before_hold=last_published, last_published_time_s=last_t,
        frames=frames, control_states=states,
        note='Actual AVI frames, 960x600 preview with HUD applied after detection. The CSV describes the original 1920x1200 exposure. No fresh detector run on resized AVI.')
    (output/(label+'.json')).write_text(json.dumps(report, indent=2), encoding='utf-8')
    reports.append(report)
print(json.dumps([{k:report[k] for k in ('label','status_intervals_near_hold','mode_changes','first_hold',
    'last_published_time_s','last_published_before_hold','control_states','frames')} for report in reports], indent=2))
