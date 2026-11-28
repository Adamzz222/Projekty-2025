#!/usr/bin/env python3
"""Gazebo RGB → metric relative ArUco → UDP landing bridge.

No platform position, route or GPS is read. The existing image adapter uses
own-aircraft pose stamps ONLY to bound exposure age; its pose is discarded.
PnP needs the printed code dimensions and camera calibration, not altitude.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
from pathlib import Path
import signal
import socket
import sys
import time
import tomllib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import cv2
from gepard_landing.vision import RelativeLandingVision
from gepard_vision.geolocation import CameraCalibration
from gepard_vision.gazebo_input import GazeboVisionInput
from gepard_vision.image_effects import ImageEffects


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target-port', type=int, required=True)
    parser.add_argument('--monitor-port', type=int, required=True)
    parser.add_argument('--session', required=True)
    parser.add_argument('--drop-at', type=float, default=-1)
    parser.add_argument('--drop-duration', type=float, default=0)
    parser.add_argument('--drop-after-seen', type=float, default=-1)
    parser.add_argument('--drop-after-land', type=float, default=-1,
                        help='Fault injection only: seconds after FC-confirmed LAND in landing-confirmed.json')
    parser.add_argument('--drop-after-guided', type=float, default=-1,
                        help='Fault injection only: seconds after FC-confirmed GUIDED in guided-confirmed.json')
    parser.add_argument('--reveal-at', type=float, default=-1)
    parser.add_argument('--wait-for-start', action='store_true')
    args = parser.parse_args()
    settings = tomllib.loads((args.output/'vision-config.toml').read_text())
    c = settings['camera']
    calibration = CameraCalibration(c['width'], c['height'], c['horizontal_fov_rad'],
                                    c['pitch_down_rad'], tuple(c['offset_frd_m']))
    detector = RelativeLandingVision(calibration)
    effects = ImageEffects(**settings['image_effects'])
    feed = GazeboVisionInput(c['max_pose_gap_s'])
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    args.output.mkdir(parents=True, exist_ok=True)
    fields = ('sim_time_s','capture_mono_ns','sample_time_ns','frame_age_s','status','marker_id','forward_m',
              'right_m','down_m','edge_px','reprojection_error_px','processing_ms','published','image_masked',
              'image_bounds_norm','image_margin_fraction')
    stream = (args.output/'landing-vision.csv').open('w', newline='')
    writer = csv.DictWriter(stream, fieldnames=fields)
    writer.writeheader()
    video = cv2.VideoWriter(str(args.output/'landing-camera.avi'),
                            cv2.VideoWriter_fourcc(*'MJPG'), 10, (960, 600))
    workers = ThreadPoolExecutor(max_workers=1)
    job = None
    seq, last_save, last_flush, last_video = 0, 0., 0., 0.
    start = None
    first_seen = None
    confirmed_land = None
    confirmed_guided = None
    saved = set()
    last_status = None

    def save(pixels, name):
        tmp = args.output/('.'+name+'.tmp.png')
        cv2.imwrite(str(tmp), cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_PNG_COMPRESSION, 1])
        tmp.replace(args.output/name)

    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    # The owner sends SIGTERM. Finish this exposure and close CSV/AVI together
    # so saved frame timestamps remain aligned and the AVI index is finalized.
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while not stopping:
            if feed.clock_error:
                raise RuntimeError(feed.clock_error)
            sample = feed.latest()
            if sample is None:
                time.sleep(.003)
                continue
            frame, _unused_pose, capture_ns = sample
            begin = time.monotonic()
            rgb = effects.apply(frame.rgb(), frame.sim_ns)
            if start is None and (args.output/'landing-start.json').exists():
                start = json.loads((args.output/'landing-start.json').read_text())['sim_time_s']
            if args.drop_after_land >= 0 and confirmed_land is None and (args.output/'landing-confirmed.json').exists():
                # Harness feedback schedules only an injected camera fault;
                # it never changes image geometry or supplies a target pose.
                confirmed_land = json.loads((args.output/'landing-confirmed.json').read_text())['sim_time_s']
            if args.drop_after_guided >= 0 and confirmed_guided is None and (args.output/'guided-confirmed.json').exists():
                confirmed_guided = json.loads((args.output/'guided-confirmed.json').read_text())['sim_time_s']
            elapsed = frame.sim_ns/1e9-start if start is not None else -1
            if args.drop_after_guided >= 0:
                drop_at = (confirmed_guided-start+args.drop_after_guided
                           if confirmed_guided is not None and start is not None else -1)
            elif args.drop_after_land >= 0:
                drop_at = (confirmed_land-start+args.drop_after_land
                           if confirmed_land is not None and start is not None else -1)
            else:
                drop_at = (first_seen+args.drop_after_seen if first_seen is not None and args.drop_after_seen >= 0
                           else args.drop_at)
            masked = ((args.wait_for_start and start is None)
                      or args.reveal_at >= 0 and elapsed < args.reveal_at
                      or drop_at >= 0 and drop_at <= elapsed < drop_at+args.drop_duration)
            if masked:
                rgb[:] = 0
            observation = detector.detect(rgb, capture_ns)
            row = dict.fromkeys(fields, '')
            row.update(sim_time_s=frame.sim_ns/1e9, capture_mono_ns=capture_ns, sample_time_ns=frame.sim_ns,
                       frame_age_s=(time.monotonic_ns()-capture_ns)/1e9,
                       status=detector.last_reason, published=False, image_masked=masked)
            if observation is not None:
                x,y,z = observation.position_body_m
                row.update(marker_id=observation.marker_id, forward_m=x, right_m=y, down_m=z,
                           edge_px=observation.min_edge_px, reprojection_error_px=observation.reprojection_error_px,
                           image_bounds_norm=list(observation.image_bounds_norm),
                           image_margin_fraction=observation.image_margin_fraction)
                if (time.monotonic_ns()-capture_ns)/1e9 <= c['max_frame_age_s']:
                    packet = dict(schema_version=1, session=args.session, seq=seq,
                        target_id='landing-pad', capture_mono_ns=capture_ns, frame='BODY_FRD',
                        sample_time_ns=frame.sim_ns,
                        position_body_m=list(observation.position_body_m),
                        reprojection_error_px=observation.reprojection_error_px,
                        image_bounds_norm=list(observation.image_bounds_norm))
                    tx.sendto(json.dumps(packet).encode(), ('127.0.0.1', args.target_port))
                    seq += 1
                    row['published'] = True
                    if first_seen is None and elapsed >= 0:
                        first_seen = elapsed
                else:
                    row['status'] = 'INFERENCE_TOO_LATE'
                cv2.polylines(rgb, [observation.corners.astype('int32')], True, (0,255,80), 3)
            row['processing_ms'] = (time.monotonic()-begin)*1000
            writer.writerow(row)
            tx.sendto(json.dumps(row).encode(), ('127.0.0.1', args.monitor_port))
            cv2.rectangle(rgb, (0,0), (frame.width,160), (13,23,30), -1)
            cv2.putText(rgb, f"LADOWANIE WIZYJNE | {row['status']} | GPS +7 m (test SITL)",
                        (20,40), cv2.FONT_HERSHEY_SIMPLEX, .95, (240,240,240), 2)
            detail = 'Brak pomiaru: nie wysylamy ostatniej pozycji jako nowego obrazu'
            if observation:
                detail = f"ID {observation.marker_id} | FRD [{x:+.2f}, {y:+.2f}, {z:+.2f}] m | {observation.min_edge_px:.0f} px | margines {100*observation.image_margin_fraction:.1f}%"
            cv2.putText(rgb, detail, (20,90), cv2.FONT_HERSHEY_SIMPLEX, .85, (90,245,150), 2)
            tilt_from_nadir = 90-math.degrees(c['pitch_down_rad'])
            cv2.putText(rgb, f"80x80 cm | AR0234 {tilt_from_nadir:.0f} deg od pionu | {row['frame_age_s']*1000:.0f} ms | {effects.label}",
                        (20,135), cv2.FONT_HERSHEY_SIMPLEX, .75, (210,220,230), 2)
            display = cv2.resize(rgb, (960,600), interpolation=cv2.INTER_AREA)
            feed.show(display, frame.sim_ns)
            now = time.monotonic()
            if frame.sim_ns/1e9-last_video >= .1:
                video.write(cv2.cvtColor(display, cv2.COLOR_RGB2BGR))
                last_video = frame.sim_ns/1e9
            if (now-last_save > 2 or (observation and observation.marker_id == 1 and 'small' not in saved)) and (job is None or job.done()):
                job = workers.submit(save, display.copy(), 'landing-view.png')
                last_save = now
                (args.output/'landing-vision-status.json').write_text(json.dumps(row, indent=2))
            if observation:
                for h in (30, 10, 3, 1, .3):
                    if z < h and h not in saved:
                        workers.submit(save, display.copy(), f'landing-at-{h:g}m.png')
                        saved.add(h)
                if observation.marker_id == 1 and 'small' not in saved:
                    workers.submit(save, display.copy(), 'landing-small-marker.png')
                    saved.add('small')
            if now-last_flush > 1:
                stream.flush()
                last_flush = now
            if row['status'] != last_status:
                print(f"{frame.sim_ns/1e9:.2f}s: {row['status']}", flush=True)
                last_status = row['status']
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        video.release()
        workers.shutdown(wait=True)
        tx.close()


if __name__ == '__main__':
    main()
