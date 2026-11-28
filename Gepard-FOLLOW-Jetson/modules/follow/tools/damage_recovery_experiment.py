#!/usr/bin/env python3
"""Offline experiment only: conservative same-exposure scratch morphology.

No production detector, camera producer or controller imports this file.
The experiment never accesses truth, previous frames or marker templates while
detecting. Truth appears only in the synthetic-image generator and scoring.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import tomllib

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from gepard_landing.vision import RelativeLandingVision
from gepard_vision.geolocation import CameraCalibration
from gepard_vision.image_effects import ImageEffects
from benchmark_landing_damage import HEIGHTS, PROFILES, project_board, raster_frame
from landing_board_damage import render_board


class ScratchRecoveryExperiment(RelativeLandingVision):
    """Add bounded morphology only after the normal same-frame decode fails.

    All ordinary freshness, geometry, PnP and ambiguity gates remain inherited.
    Recovery requires exact dictionary decoding (zero bit-error correction),
    a >=60px code, kernel <=5% of its observed edge, <=6% changed dark/light
    pixels, and corners refined and checked against the original exposure.
    Every observed outer edge must retain predominantly dark-inside/light-outside
    contrast in the original pixels; dictionary decoding alone is insufficient.
    """
    kernels=(3,5,9,15,21)

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        params=cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize=3
        params.adaptiveThreshWinSizeMax=33
        params.minMarkerPerimeterRate=.015
        params.errorCorrectionRate=0.0
        self.repair_decoder=cv2.aruco.ArucoDetector(self.dictionary,params)
        self.repair_info=[]
        self.raw_repair_ids=[]

    def _decode(self,gray):
        self.repair_info=[]
        self.raw_repair_ids=[]
        selected=super()._decode(gray)
        if selected:
            return selected
        for kernel in self.kernels:
            repaired=cv2.morphologyEx(gray,cv2.MORPH_OPEN,np.ones((kernel,kernel),np.uint8))
            corners,ids,_=self.repair_decoder.detectMarkers(repaired)
            if ids is None:
                continue
            self.raw_repair_ids.extend(int(i) for i in ids.ravel())
            for points,identity in zip(corners,ids.ravel()):
                identity=int(identity)
                if identity not in self.markers:
                    continue
                points=points.reshape(4,2).astype(np.float32)
                edge=float(np.min(np.linalg.norm(points-np.roll(points,1,axis=0),axis=1)))
                if edge<60 or kernel>edge*.05:
                    continue
                # Work only on observed pixels; a border cannot be repaired into
                # the sensor from an offscreen/previously seen part of a tag.
                if np.any(points<4) or np.any(points>=(gray.shape[1]-4,gray.shape[0]-4)):
                    continue
                low=np.maximum(np.floor(points.min(axis=0)).astype(int)-3,0)
                high=np.minimum(np.ceil(points.max(axis=0)).astype(int)+4,(gray.shape[1],gray.shape[0]))
                original=gray[low[1]:high[1],low[0]:high[0]]
                fixed=repaired[low[1]:high[1],low[0]:high[0]]
                mask=np.zeros(original.shape,np.uint8)
                cv2.fillConvexPoly(mask,np.rint(points-low).astype(np.int32),1)
                threshold,_=cv2.threshold(original,0,255,cv2.THRESH_BINARY|cv2.THRESH_OTSU)
                changed=float(np.count_nonzero(((original>threshold)!=(fixed>threshold))&(mask!=0)))/max(int(mask.sum()),1)
                if changed>.06:
                    continue
                refined=points.copy().reshape(-1,1,2)
                cv2.cornerSubPix(gray,refined,(3,3),(-1,-1),
                    (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,30,.01))
                refined=refined.reshape(4,2)
                movement=float(np.max(np.linalg.norm(refined-points,axis=1)))
                if movement>3:
                    continue
                edge_support=self.original_edge_support(gray,refined)
                if min(edge_support)<.80:
                    continue
                bucket=selected.setdefault(identity,[])
                if not any(np.linalg.norm(refined.mean(axis=0)-old.mean(axis=0))<4 for old in bucket):
                    bucket.append(refined)
                    self.repair_info.append(dict(marker_id=identity,kernel_px=kernel,edge_px=edge,
                        changed_pixel_fraction=changed,corner_refinement_max_shift_px=movement,
                        original_edge_support=edge_support))
        return selected

    @staticmethod
    def original_edge_support(gray,points):
        """Fraction of original pixels supporting each proposed outer border.

        Sample normal contrast on each edge, away from the corners. No printed
        payload template or expected target location enters this evidence test.
        """
        supports=[]
        fractions=np.linspace(.10,.90,48,dtype=np.float32)
        for index in range(4):
            a,b=points[index],points[(index+1)%4]
            delta=b-a
            length=float(np.linalg.norm(delta))
            if length<=0:return [0.]*4
            normal=np.array([-delta[1],delta[0]],np.float32)/length
            center=a[None,:]+fractions[:,None]*delta[None,:]
            distance=max(1.5,length*.0075)
            def sample(location):
                return cv2.remap(gray,location[:,0].reshape(1,-1),location[:,1].reshape(1,-1),
                    cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=128).astype(np.float32).ravel()
            inside=sample(center+normal*distance)
            outside=sample(center-normal*distance)
            supports.append(float(np.mean(outside-inside>=35)))
        return supports


def percentile(values,p):
    return float(np.percentile(values,p)) if values else None


def run_case(name,rgb,expected,baseline,recovery,stamp):
    begin=time.perf_counter()
    old=baseline.detect(rgb,stamp,stamp)
    base_ms=(time.perf_counter()-begin)*1000
    begin=time.perf_counter()
    new=recovery.detect(rgb,stamp,stamp)
    trial_ms=(time.perf_counter()-begin)*1000
    row=dict(name=name,baseline_detected=old is not None,experimental_detected=new is not None,
             baseline_reason=baseline.last_reason,experimental_reason=recovery.last_reason,
             baseline_ms=base_ms,experimental_ms=trial_ms,recovery_used=bool(new and recovery.repair_info),
             repair_info=recovery.repair_info,raw_repair_ids=sorted(set(recovery.raw_repair_ids)))
    for label,obs in (('baseline',old),('experimental',new)):
        row[label+'_id']=obs.marker_id if obs else None
        row[label+'_position_body_m']=list(obs.position_body_m) if obs else None
        row[label+'_xy_error_m']=float(np.linalg.norm(np.asarray(obs.position_body_m)[:2]-expected[:2])) if obs and expected is not None else None
        row[label+'_depth_error_m']=float(obs.position_body_m[2]-expected[2]) if obs and expected is not None else None
    return row


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'test-results/damage-recovery-experiment')
    parser.add_argument('--seed',type=int,default=17)
    parser.add_argument('--samples-per-height',type=int,default=8)
    args=parser.parse_args()
    if args.seed<0 or not 1<=args.samples_per_height<=16:
        parser.error('Invalid seed or samples-per-height (1..16)')
    out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=True)
    config_path=ROOT/'config/centered-landing-vision.toml'
    settings=tomllib.loads(config_path.read_text())
    c=settings['camera']
    camera=CameraCalibration(c['width'],c['height'],c['horizontal_fov_rad'],c['pitch_down_rad'],tuple(c['offset_frd_m']))
    baseline=RelativeLandingVision(camera)
    recovery=ScratchRecoveryExperiment(camera)
    effects=ImageEffects(**{**settings['image_effects'],'seed':args.seed})
    rng=np.random.default_rng(args.seed)
    geometry={(h,i):dict(forward=float(rng.uniform(-.06,.06)*h),right=float(rng.uniform(-.06,.06)*h),
        roll=float(rng.uniform(-math.radians(5),math.radians(5))),pitch=float(rng.uniform(-math.radians(5),math.radians(5))),
        heading=float(rng.uniform(-math.pi,math.pi))) for h in HEIGHTS for i in range(args.samples_per_height)}
    rows=[]
    for profile in PROFILES:
        board=render_board(profile,args.seed)
        for hi,height in enumerate(HEIGHTS):
            for index in range(args.samples_per_height):
                points,expected,_=project_board(camera,height,**geometry[height,index])
                stamp=1_000_000_000+(hi*args.samples_per_height+index)*33_333_333
                rgb=effects.apply(raster_frame(board,camera,points),stamp)
                row=run_case(f'{profile}-{height:g}m-{index}',rgb,expected,baseline,recovery,stamp)
                row.update(kind='positive',profile=profile,height_m=height,sample=index)
                rows.append(row)
            subset=[r for r in rows if r.get('profile')==profile and r.get('height_m')==height]
            print(profile,height,'baseline',sum(r['baseline_detected'] for r in subset),'recovery',sum(r['experimental_detected'] for r in subset),flush=True)
    # Negatives deliberately include true wrong IDs, damaged wrong IDs, random
    # marker-like prints, blank/noisy images and a clipped correct ID. No result
    # is discarded based on the known class after the detector returns.
    negatives=[]
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
    for identity in list(range(1,17))+[32,64,100,255,500,999]:
        for damaged in (False,True):
            board=np.full((1000,1000,3),255,np.uint8)
            board[100:900,100:900]=cv2.aruco.generateImageMarker(dictionary,identity,800)[:,:,None]
            if damaged:
                cv2.line(board,(50,470),(950,510),(245,245,240),15)
            negatives.append((f'wrong-id-{identity}-damage-{damaged}',board,2.,dict(forward=.03,right=-.02,roll=.02,pitch=-.01,heading=.3)))
    for index in range(24):
        board=np.full((1000,1000,3),255,np.uint8)
        cells=rng.integers(0,2,(7,7),dtype=np.uint8)*255
        if index<12:
            cells[[0,-1],:]=0
            cells[:,[0,-1]]=0
        code=cv2.resize(cells,(800,800),interpolation=cv2.INTER_NEAREST)
        board[100:900,100:900]=code[:,:,None]
        negatives.append((f'random-print-{index}',board,2.,dict(forward=0,right=0,roll=0,pitch=0,heading=index*.31)))
    for index,forward in enumerate((-.9,-.7,-.6,.6,.7,.9)):
        negatives.append((f'clipped-correct-{index}',render_board('cut',args.seed),1.,dict(forward=forward,right=0,roll=0,pitch=0,heading=0)))
    for index in range(6):
        board=np.full((1000,1000,3),40+index*35,np.uint8)
        negatives.append((f'blank-{index}',board,3.,dict(forward=0,right=0,roll=0,pitch=0,heading=0)))
    for index,(name,board,height,pose) in enumerate(negatives):
        points,_,_=project_board(camera,height,**pose)
        stamp=3_000_000_000+index*33_333_333
        rgb=effects.apply(raster_frame(board,camera,points),stamp)
        row=run_case(name,rgb,None,baseline,recovery,stamp)
        row.update(kind='negative',profile=None,height_m=height,sample=index)
        rows.append(row)
    groups=[]
    for profile in PROFILES:
        for height in HEIGHTS:
            subset=[r for r in rows if r.get('profile')==profile and r.get('height_m')==height]
            group=dict(profile=profile,height_m=height,total=len(subset),
                baseline=sum(r['baseline_detected'] for r in subset),experimental=sum(r['experimental_detected'] for r in subset),
                baseline_reasons=dict(Counter(r['baseline_reason'] for r in subset)),experimental_reasons=dict(Counter(r['experimental_reason'] for r in subset)))
            for label in ('baseline','experimental'):
                group[label+'_xy_p95_m']=percentile([r[label+'_xy_error_m'] for r in subset if r[label+'_xy_error_m'] is not None],95)
                group[label+'_abs_depth_p95_m']=percentile([abs(r[label+'_depth_error_m']) for r in subset if r[label+'_depth_error_m'] is not None],95)
            groups.append(group)
    negative_rows=[r for r in rows if r['kind']=='negative']
    positive_rows=[r for r in rows if r['kind']=='positive']
    summary=dict(kind='experimental_same_frame_recovery_NOT_PRODUCTION',seed=args.seed,
        positives=len(positive_rows),baseline_detected=sum(r['baseline_detected'] for r in positive_rows),
        experimental_detected=sum(r['experimental_detected'] for r in positive_rows),
        baseline_regressions=sum(r['baseline_detected'] and not r['experimental_detected'] for r in positive_rows),
        negatives=len(negative_rows),baseline_false_positive=[r['name'] for r in negative_rows if r['baseline_detected']],
        experimental_false_positive=[r['name'] for r in negative_rows if r['experimental_detected']],
        latency_note='Offline wall-clock timings on this host only; competing SITL load is uncontrolled.',
        baseline_median_ms=percentile([r['baseline_ms'] for r in rows],50),experimental_median_ms=percentile([r['experimental_ms'] for r in rows],50),
        baseline_p95_ms=percentile([r['baseline_ms'] for r in rows],95),experimental_p95_ms=percentile([r['experimental_ms'] for r in rows],95),
        groups=groups,limits=dict(kernels_px=list(recovery.kernels),min_code_edge_px=60,max_kernel_edge_fraction=.05,
            max_changed_pixel_fraction=.06,max_original_corner_shift_px=3,error_correction_rate=0,
            min_original_edge_support=.80,min_original_edge_contrast_dn=35),
        provenance={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__).resolve(),config_path,ROOT/'gepard_landing/vision.py',ROOT/'tools/landing_board_damage.py']},
        scope='Synthetic still images only; not qualified for live flight. No production files or prior evidence modified.')
    (out/'frames.json').write_text(json.dumps(rows,indent=2))
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    with (out/'frames.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:writer.writerow({k:json.dumps(v) if isinstance(v,(list,dict)) else v for k,v in row.items()})
    print(json.dumps({k:v for k,v in summary.items() if k not in ('groups','provenance')},indent=2),flush=True)


if __name__=='__main__':
    main()
