import bisect
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import sys
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools'))
from plot_landing import camera_timestamps

def digest(path): return hashlib.sha256(path.read_bytes()).hexdigest()
def load_csv(path):
    with path.open(newline='') as f: return list(csv.DictReader(f))

names={'cut':'20261024_221451_centered_visible_cc4010','severe':'20261024_221705_centered_visible_2c0944'}
results={}
for profile,name in names.items():
    path=ROOT/'test-results'/name
    report=json.loads((path/'result.json').read_text())
    start=json.loads((path/'landing-start.json').read_text())['sim_time_s']
    rows=load_csv(path/'landing-vision.csv')
    trajectory=load_csv(path/'landing-trajectory.csv')
    journals=list((path/'logs').glob('landing_*.jsonl'))
    journal=[json.loads(line) for line in journals[0].read_text().splitlines()]
    hold_request=next((j for j in journal if j['state']=='HOLD_REQUESTED'),None)
    hold=next((j for j in journal if j['state']=='HOLD'),None)
    observed=[r for r in rows if r['status']=='OBSERVED']
    published=[r for r in rows if r['published']=='True']
    def condensed(r):
        if r is None:return None
        return {**r,'relative_sim_time_s':float(r['sim_time_s'])-start}
    def mono_to_sim(ns):
        return float(np.interp(ns,[int(r['capture_mono_ns']) for r in rows],[float(r['sim_time_s']) for r in rows]))
    item=dict(session=name,original_precision_passed=report['passed'],source_report_sha256=digest(path/'result.json'),
        mode_sequence=report['mode_sequence'],status_counts=dict(Counter(r['status'] for r in rows)),
        frames=len(rows),observed=len(observed),published=len(published),landing_target_count=report['landing_target_count'],
        final_armed=report['final_armed'],autodisarmed=report.get('autodisarmed',False),
        final_distance_to_board_m=report['final_error_m'],final_height_over_deck_m=report['final_height_over_deck_m'],
        final_height_over_ground_m=report['final_height_over_ground_m'],deck_contacts=report['contacts'],
        ground_contacts=report['ground_contacts'],first_ground_contact=report['first_ground_contact'],
        first_observed=condensed(observed[0] if observed else None),last_observed=condensed(observed[-1] if observed else None),
        policy_states=list(dict.fromkeys(j['state'] for j in journal)),
        mode_commands=[j['mode_command'] for j in journal if j.get('mode_command')],
        evidence_sources={p.name:digest(p) for p in [path/'result.json',path/'landing-vision.csv',path/'landing-trajectory.csv',path/'landing-camera.avi',journals[0]]})
    if hold_request:
        stamp=hold_request['rtl_policy']['last_capture_mono_ns']
        used=next(r for r in rows if int(r['capture_mono_ns'])==stamp)
        after=[r for r in rows if int(r['capture_mono_ns'])>stamp and int(r['capture_mono_ns'])+float(r['frame_age_s'])*1e9<=hold_request['monotonic_ns']]
        item.update(last_published_exposure_used_before_hold=condensed(used),
            completed_frames_until_hold=[condensed(r) for r in after],
            hold_request=dict(monotonic_ns=hold_request['monotonic_ns'],sim_time_interpolated_s=mono_to_sim(hold_request['monotonic_ns']),
                relative_sim_time_interpolated_s=mono_to_sim(hold_request['monotonic_ns'])-start,
                reason=hold_request['reason'],loss_age_host_s=(hold_request['monotonic_ns']-stamp)/1e9),
            first_hold=dict(monotonic_ns=hold['monotonic_ns'],relative_sim_time_interpolated_s=mono_to_sim(hold['monotonic_ns'])-start,reason=hold['reason']),
            first_physical_brake=next(r for r in trajectory if r['mode']=='17'))
        desired=[('cut-near-last-used-exposure',float(used['sim_time_s'])),('cut-loss-before-brake',float(after[-1]['sim_time_s']) if after else float(used['sim_time_s']))]
    else:
        desired=[('severe-mid-descent',start+15)]
    times=camera_timestamps(path/'landing-vision.csv')
    cap=cv2.VideoCapture(str(path/'landing-camera.avi'))
    total=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    item['avi_frames']=total
    item['csv_video_gate_frames']=len(times)
    if abs(total-len(times))>1:raise RuntimeError('AVI/CSV mismatch')
    item['extracted_frames']=[]
    for label,target in desired:
        index=min(range(len(times)),key=lambda i:abs(times[i]-target))
        cap.set(cv2.CAP_PROP_POS_FRAMES,index)
        ok,frame=cap.read()
        if not ok:raise RuntimeError('Cannot decode AVI')
        cv2.imwrite(str(OUT/(label+'.png')),frame)
        row=min(rows,key=lambda r:abs(float(r['sim_time_s'])-times[index]))
        item['extracted_frames'].append(dict(filename=label+'.png',frame_index=index,sim_time_s=times[index],
            relative_sim_time_s=times[index]-start,csv=condensed(row),original_recording_dimensions=[frame.shape[1],frame.shape[0]]))
    cap.release()
    results[profile]=item
(OUT/'diagnostics.json').write_text(json.dumps(results,indent=2))
print(json.dumps({p:{k:r[k] for k in ('observed','published','mode_sequence','final_distance_to_board_m','policy_states')} for p,r in results.items()},indent=2))
print(json.dumps(results['cut']['hold_request'],indent=2))
print(json.dumps(results['cut']['completed_frames_until_hold'],indent=2))
