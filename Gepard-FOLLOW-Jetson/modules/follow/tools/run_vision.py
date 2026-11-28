#!/usr/bin/env python3
"""Camera ArUco → original Gepard geometry → causal filter → local FOLLOW input.

This process never receives car poses, future route points, or car commands.
Its simulation adapter reads only camera images and the aircraft's own pose.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
from pathlib import Path
import socket
import sys
import time
import tomllib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import cv2
from gepard_vision.detection import ArucoDetector
from gepard_vision.estimator import TargetEstimator
from gepard_vision.geolocation import CameraCalibration, DronePose, GroundPoint, GroundProjector, GeolocationError
from gepard_vision.gazebo_input import GazeboVisionInput
from gepard_vision.image_effects import ImageEffects


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target-port', type=int, required=True)
    parser.add_argument('--monitor-port', type=int, required=True)
    parser.add_argument('--session', required=True)
    parser.add_argument('--drop-at', type=float, default=-1)
    parser.add_argument('--drop-duration', type=float, default=0)
    parser.add_argument('--frame-delay', type=float, default=0)
    args = parser.parse_args()
    settings = tomllib.loads(args.config.read_text())
    camera, marker, origin = (settings[k] for k in ('camera', 'marker', 'origin'))
    calibration = CameraCalibration(camera['width'], camera['height'], camera['horizontal_fov_rad'],
        camera['pitch_down_rad'], tuple(camera['offset_frd_m']))
    projector = GroundProjector(calibration)
    detector = ArucoDetector(marker['id'], marker['dictionary'])
    estimator = TargetEstimator(**settings['estimator'])
    image_effects = ImageEffects(**settings.get('image_effects', {}))
    feed = GazeboVisionInput(camera['max_pose_gap_s'])
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    args.output.mkdir(parents=True, exist_ok=True)
    stream = (args.output / 'vision.csv').open('w', newline='')
    fields = ('sim_time_s', 'capture_mono_ns', 'frame_age_s', 'status', 'marker_id', 'u', 'v',
              'edge_px', 'measured_n', 'measured_e', 'estimated_n', 'estimated_e', 'vn', 've',
              'an', 'ae', 'heading', 'processing_ms', 'published', 'drone_agl_m')
    writer = csv.DictWriter(stream, fieldnames=fields)
    writer.writeheader()
    sequence, last_save, last_flush = 0, 0, 0
    motion_start = None
    counts = {'frames': 0, 'observed': 0, 'published': 0}
    image_writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera-evidence')
    image_job = None

    def save_images(raw, preview):
        # Compression and Windows-mounted filesystem I/O must never delay target publication.
        for name, pixels in [('vision-raw.png', raw), ('vision-view.png', preview)]:
            temporary = args.output/('.'+name+'.tmp.png')
            cv2.imwrite(str(temporary), cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR),
                        [cv2.IMWRITE_PNG_COMPRESSION, 1])
            temporary.replace(args.output/name)
    last_status = None
    try:
        while True:
            if feed.clock_error:
                raise RuntimeError(feed.clock_error)
            sample = feed.latest(args.frame_delay)
            if sample is None:
                time.sleep(.003)
                continue
            frame, timed_pose, capture_ns = sample
            started = time.monotonic()
            age = (time.monotonic_ns()-capture_ns)/1e9
            row = dict.fromkeys(fields, '')
            row.update(sim_time_s=frame.sim_ns/1e9, capture_mono_ns=capture_ns, frame_age_s=age,
                       status='NO_OBSERVATION', published=False, drone_agl_m=timed_pose.position_enu[2])
            counts['frames'] += 1
            # Degradation is part of the detector input and the saved raw image.
            rgb = image_effects.apply(frame.rgb(), frame.sim_ns)
            if motion_start is None and (args.output / 'motion-start.json').exists():
                motion_start = json.loads((args.output / 'motion-start.json').read_text())['sim_time_s']
            if (motion_start is not None and args.drop_at >= 0
                    and args.drop_at <= frame.sim_ns/1e9-motion_start < args.drop_at+args.drop_duration):
                rgb[:] = 0  # Fault injected into the image, before detection.
            observation = None
            estimate = None
            if (frame.width, frame.height) != (calibration.width, calibration.height):
                row['status'] = 'CALIBRATION_SIZE_MISMATCH'
            elif not 0 <= age <= camera['max_frame_age_s']:
                row['status'] = 'STALE_FRAME'
            else:
                observation = detector.detect(rgb)
                row['status'] = detector.last_reason
                if observation:
                    counts['observed'] += 1
                    row.update(marker_id=observation.marker_id, u=observation.center[0],
                               v=observation.center[1], edge_px=observation.min_edge_px)
                    try:
                        pose = DronePose.from_gazebo(*timed_pose.position_enu, timed_pose.quaternion_wxyz)
                        point = projector.project(*observation.center, pose, marker['surface_height_m'])
                        row.update(measured_n=point.north_m, measured_e=point.east_m)
                        front_pixel = (observation.corners[0]+observation.corners[1])/2
                        back_pixel = (observation.corners[2]+observation.corners[3])/2
                        front = projector.project(*front_pixel, pose, marker['surface_height_m'])
                        back = projector.project(*back_pixel, pose, marker['surface_height_m'])
                        measured_heading = math.atan2(front.east_m-back.east_m, front.north_m-back.north_m)
                        estimate = estimator.update(capture_ns, point.north_m, point.east_m,
                            sample_time_ns=frame.sim_ns, observed_heading_rad=measured_heading)
                        if estimate is None:
                            row['status'] = estimator.last_rejection_reason
                        elif not estimate.ready:
                            row['status'] = 'FILTER_WARMUP'
                        else:
                            row.update(status='TRACKING', estimated_n=estimate.north_m,
                                estimated_e=estimate.east_m, vn=estimate.vn_mps, ve=estimate.ve_mps,
                                an=estimate.an_mps2, ae=estimate.ae_mps2, heading=estimate.heading_rad)
                            lat, lon = projector.geodetic(GroundPoint(estimate.north_m, estimate.east_m, 0),
                                origin['latitude_deg'], origin['longitude_deg'])
                            packet = dict(schema_version=1, session=args.session, seq=sequence, target_id='car-1',
                                capture_mono_ns=capture_ns, lat_deg=lat, lon_deg=lon,
                                alt_msl_m=origin['ground_altitude_msl_m'],
                                velocity_ned_mps=[estimate.vn_mps, estimate.ve_mps, 0],
                                acceleration_ned_mps=[estimate.an_mps2, estimate.ae_mps2, 0],
                                heading_rad=estimate.heading_rad,
                                position_covariance_m2=[*estimate.position_covariance_m2, 0])
                            # Inference time counts toward freshness; no timestamp refresh.
                            if (time.monotonic_ns()-capture_ns)/1e9 <= camera['max_frame_age_s']:
                                sender.sendto(json.dumps(packet).encode(), ('127.0.0.1', args.target_port))
                                sequence += 1
                                counts['published'] += 1
                                row['published'] = True
                                if not (args.output/'vision-ready.json').exists():
                                    (args.output/'vision-ready.json').write_text(json.dumps({'capture_mono_ns': capture_ns}))
                            else:
                                row['status'] = 'INFERENCE_TOO_LATE'
                    except GeolocationError as error:
                        row['status'] = str(error)
            row['processing_ms'] = (time.monotonic()-started)*1000
            writer.writerow(row)
            sender.sendto(json.dumps(row).encode(), ('127.0.0.1', args.monitor_port))
            save_image = time.monotonic()-last_save > 2 and (image_job is None or image_job.done())
            if save_image:
                raw_snapshot = rgb.copy()
            if observation:
                cv2.polylines(rgb, [observation.corners.astype('int32')], True, (0, 255, 90), 3)
                cv2.circle(rgb, tuple(round(v) for v in observation.center), 4, (255, 20, 20), -1)
            text = f"ArUco {marker['id']} | {row['status']} | {row['drone_agl_m']:.1f} m AGL | obraz {age*1000+row['processing_ms']:.0f} ms"
            if estimate and estimate.ready:
                longitudinal = (estimate.vn_mps*math.cos(estimate.heading_rad)
                                + estimate.ve_mps*math.sin(estimate.heading_rad))
                direction = 'COFANIE' if longitudinal < -.3 else ('POSTOJ' if abs(longitudinal) < .3 else 'PRZOD')
                text += f" | {math.hypot(estimate.vn_mps, estimate.ve_mps)*3.6:.1f} km/h {direction}"
            if observation:
                text += f" | kod {observation.min_edge_px:.0f}px"
            cv2.rectangle(rgb, (0, 0), (frame.width, 110), (15, 20, 25), -1)
            cv2.putText(rgb, text, (18, 40), cv2.FONT_HERSHEY_SIMPLEX, .9, (240, 240, 240), 2)
            cv2.putText(rgb, f"AR0234 GS {frame.width}x{frame.height} {camera.get('update_rate_hz', 20):g}Hz | " + image_effects.label,
                        (18, 88), cv2.FONT_HERSHEY_SIMPLEX, .85, (200, 220, 230), 2)
            # Display is reduced to 960px; detection always uses the full frame.
            display = cv2.resize(rgb, (960, round(frame.height*960/frame.width)), interpolation=cv2.INTER_AREA)
            if observation:
                # Display-only magnification; detector/calibration always use sensor pixels.
                u = max(80, min(frame.width-80, round(observation.center[0])))
                v = max(60, min(frame.height-60, round(observation.center[1])))
                zoom = cv2.resize(rgb[v-60:v+60, u-80:u+80], (240, 180), interpolation=cv2.INTER_NEAREST)
                display[-190:-10, -250:-10] = zoom
                cv2.putText(display, 'ZOOM / tylko podglad', (715, display.shape[0]-175),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, (30, 255, 130), 1)
            feed.show(display, frame.sim_ns)
            now = time.monotonic()
            if save_image:
                image_job = image_writer.submit(save_images, raw_snapshot, display.copy())
                (args.output/'vision-status.json').write_text(json.dumps({'counts': counts, **row}, indent=2))
                last_save = now
            if now-last_flush > 1:
                stream.flush()
                last_flush = now
            if row['status'] != last_status:
                print(f"{frame.sim_ns/1e9:.2f}s: {row['status']}", flush=True)
                last_status = row['status']
    except KeyboardInterrupt:
        pass
    finally:
        image_writer.shutdown(wait=True)
        stream.close()
        sender.close()
        (args.output/'vision-result.json').write_text(json.dumps(counts, indent=2))


if __name__ == '__main__':
    main()
