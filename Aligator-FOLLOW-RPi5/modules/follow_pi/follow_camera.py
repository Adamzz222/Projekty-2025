"""Read the car marker and synchronized aircraft pose; emit local FOLLOW observations."""

import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
import socket
import time
import uuid

from gepard_follow.config import load_config
from gepard_follow.geofence import WorkAreaConfig, WorkAreaGuard
from pi_telemetry import MAX_EXPOSURE_NS, PoseReceiver


def rotate_body_to_ned(vector, quaternion):
    import numpy as np
    w, x, y, z = quaternion
    axis = np.asarray((x, y, z))
    cross = 2 * np.cross(axis, vector)
    return np.asarray(vector) + w * cross + np.cross(axis, cross)


def offset_ne(lat_deg, lon_deg, north, east):
    """Forward spherical solution matching WorkAreaGuard.local_ne."""
    lat = math.radians(lat_deg)
    angle = math.hypot(north, east) / 6378100.0
    bearing = math.atan2(east, north)
    out = math.asin(math.sin(lat) * math.cos(angle)
                    + math.cos(lat) * math.sin(angle) * math.cos(bearing))
    delta = math.atan2(math.sin(bearing) * math.sin(angle) * math.cos(lat),
                       math.cos(angle) - math.sin(lat) * math.sin(out))
    return math.degrees(out), math.remainder(lon_deg + math.degrees(delta), 360.0)


class FollowObservations:
    def __init__(self, cfg, ground_amsl_m):
        from gepard_vision.estimator import TargetEstimator
        if not math.isfinite(ground_amsl_m) or abs(ground_amsl_m) > 10_000:
            raise ValueError("invalid field elevation AMSL in metres")
        # Wysokość płaskiego terenu [m AMSL] jest odniesieniem celu dla FOLLOW.
        # Nie wyznaczamy jej z home-relative altitude ani z samego bbox obrazu.
        self.altitude = ground_amsl_m
        self.target_id = cfg.target_id
        # Limity celu pochodzą z [source] w TOML. Pozostałe nastawy filtru
        # (m.in. szum pomiaru i rozruch) mają źródło w TargetEstimator.__init__.
        self.estimator = TargetEstimator(max_speed_mps=cfg.max_speed_mps,
                                         max_acceleration_mps2=cfg.max_acceleration_mps2)
        self.origin = None
        self.session = uuid.uuid4().hex
        self.seq = 0
        self.reason = "NO_FRAME"

    def packet(self, capture, now, pose, marker_body, marker_forward_body):
        if not 0 <= now - capture <= MAX_EXPOSURE_NS:
            self.reason = "STALE_FRAME"
            return None
        if pose is None:
            self.reason = "NO_SYNCHRONIZED_POSE"
            return None
        # marker_body zawiera już zmierzony offset soczewki względem drona.
        # Najpierw obrót do NED, następnie dodanie do pozycji własnej z tej samej chwili.
        displacement = rotate_body_to_ned(marker_body, pose.quaternion_frd_to_ned)
        forward = rotate_body_to_ned(marker_forward_body, pose.quaternion_frd_to_ned)
        if not all(math.isfinite(v) for v in (*displacement, *forward)):
            self.reason = "INVALID_GEOMETRY"
            return None
        if displacement[2] <= 0 or math.hypot(*forward[:2]) < .5:
            self.reason = "MARKER_PLANE_OR_HEADING_INVALID"
            return None
        # The code's printed top points to the bonnet, including while reversing.
        heading = math.atan2(forward[1], forward[0])
        lat, lon = offset_ne(pose.lat_deg, pose.lon_deg, *displacement[:2])
        if self.origin is None:
            self.origin = WorkAreaGuard(WorkAreaConfig(origin_lat_deg=pose.lat_deg, origin_lon_deg=pose.lon_deg))
        north, east = self.origin.local_ne(lat, lon)
        estimate = self.estimator.update(capture, north, east, observed_heading_rad=heading)
        if estimate is None or not estimate.ready:
            self.reason = self.estimator.last_rejection_reason or "FILTER_WARMUP"
            return None
        ref = self.origin.config
        lat, lon = offset_ne(ref.origin_lat_deg, ref.origin_lon_deg, estimate.north_m, estimate.east_m)
        # Płaski teren oznacza stałą wysokość celu i zerową prędkość pionową.
        # Oryginalny czas ekspozycji pozostaje czasem estymaty również po filtrowaniu.
        packet = dict(schema_version=1, session=self.session, seq=self.seq, target_id=self.target_id,
                      capture_mono_ns=capture, lat_deg=lat, lon_deg=lon, alt_msl_m=self.altitude,
                      velocity_ned_mps=[estimate.vn_mps, estimate.ve_mps, 0.0],
                      acceleration_ned_mps2=[estimate.an_mps2, estimate.ae_mps2, 0.0],
                      heading_rad=estimate.heading_rad)
        self.seq += 1
        self.reason = "TRACKING"
        return packet


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--ground-amsl-m", type=float, required=True, help="surveyed flat work-area elevation")
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config/follow.toml")
    parser.add_argument("--pose-port", type=int, default=14553, help="separate bidirectional loopback MAVLink router port")
    parser.add_argument("--camera-num", type=int, default=0)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--exposure-us", type=int, help="fixed exposure time in microseconds (default: camera auto)")
    parser.add_argument("--frames", type=int, help="stop after this many captured frames")
    parser.add_argument("--publish", action="store_true", help="send observations to the local FOLLOW bridge")
    args = parser.parse_args(argv)
    try:
        from pi_camera import PiCameraSource, load_calibration, make_detector, marker_forward_body
        cfg = load_config(args.config)
        model = load_calibration(args.calibration)
        if args.publish and not model.measured:
            raise ValueError("local FOLLOW publication requires measured camera calibration for this mounting")
        if args.frames is not None and args.frames <= 0:
            raise ValueError("--frames must be positive")
        if (not 1 <= args.pose_port <= 65535 or args.pose_port == cfg.bind_port or
                (cfg.endpoint.startswith(("udpin:", "udp:")) and cfg.endpoint.rsplit(":", 1)[-1] == str(args.pose_port))):
            raise ValueError("--pose-port must be a dedicated MAVLink router output distinct from the bridge ports")
        detector = make_detector(model)
        observations = FollowObservations(cfg, args.ground_amsl_m)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if args.publish else nullcontext()
        with sender as tx, PoseReceiver(args.pose_port, cfg.fc_system, cfg.fc_component) as poses, \
             PiCameraSource(model, fps=args.fps, camera_num=args.camera_num, exposure_us=args.exposure_us) as camera:
            frames = sent = 0
            previous_reason = None
            next_report = 0
            while args.frames is None or frames < args.frames:
                poses.check_health()
                rgb, capture = camera.read()
                frames += 1
                observation = detector.detect(rgb, capture)
                reason = detector.last_reason
                packet = None
                if observation is not None:
                    # Potrzebne są próbki telemetrii przed i po ekspozycji.
                    # Interpolacja kompensuje ruch drona podczas obliczania pozycji auta.
                    pose = poses.at(capture)
                    if pose is None:
                        reason = "NO_SYNCHRONIZED_POSE"
                    else:
                        try:
                            axis = marker_forward_body(observation, model, pose.quaternion_frd_to_ned)
                        except ValueError:
                            reason = "AMBIGUOUS_MARKER_HEADING"
                        else:
                            packet = observations.packet(capture, time.monotonic_ns(), pose,
                                                         observation.body_origin_position_m, axis)
                            reason = observations.reason
                now = time.monotonic_ns()
                if packet is not None:
                    if not 0 <= now - capture <= MAX_EXPOSURE_NS:
                        reason = "INFERENCE_TOO_LATE"
                        packet = None
                    elif tx is not None:
                        tx.sendto(json.dumps(packet, allow_nan=False).encode(), (cfg.bind_host, cfg.bind_port))
                        sent += 1
                if reason != previous_reason or now >= next_report or frames == args.frames:
                    print(json.dumps(dict(frame=frames, status=reason, published=sent,
                        age_ms=round((now - capture) / 1e6, 2), target=packet), allow_nan=False), flush=True)
                    next_report = now + 1_000_000_000
                    previous_reason = reason
        return 0
    except KeyboardInterrupt:
        return 0
    except (ValueError, OSError, ImportError, RuntimeError) as exc:
        print(f"FOLLOW camera stopped: {exc}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
