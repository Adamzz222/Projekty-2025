"""Picamera2 RGB capture and camera-relative ArUco measurements for Gepard.

Picamera2 format names and SensorTimestamp are documented in
https://datasheets.raspberrypi.com/camera/picamera2-manual.pdf . Metadata and
pixels are always taken from the same completed request. Both UDP peers run on
the same Pi, so observations can use its monotonic clock for freshness.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
import sys
import time
import uuid

import cv2
import numpy as np

from gepard_landing.vision import MarkerSpec, RelativeLandingVision


ROOT = Path(__file__).resolve().parent
# Budżet od ekspozycji do publikacji [ns]. Pomiar czasu przetwarzania na Pi
# pozwala ocenić, czy cały tor mieści się w 250 ms; patrz KALIBRACJA.md.
MAX_AGE_NS = 250_000_000


def _numbers(values, sizes, label):
    if (not isinstance(values, (list, tuple)) or len(values) not in sizes
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)):
        raise ValueError(f"Invalid {label}")
    return tuple(float(v) for v in values)


def _crop(value):
    if value is None:
        return None
    # Picamera2 usually converts libcamera.Rectangle to an (x,y,w,h) tuple.
    if hasattr(value, "x"):
        value = (value.x, value.y, value.width, value.height)
    if (not isinstance(value, (list, tuple)) or len(value) != 4
            or any(type(v) is not int for v in value)
            or min(value[:2]) < 0 or min(value[2:]) <= 0):
        raise ValueError("Invalid ScalerCrop rectangle")
    return tuple(value)


@dataclass(frozen=True)
class CameraModel:
    # Parametry optyki zapisuje calibrate.py. Rozdzielczość i ScalerCrop wiążą
    # je z konkretnym strumieniem. Kąt oraz offset pochodzą z pomiaru montażu.
    width: int
    height: int
    intrinsics: tuple[float, float, float, float]  # OpenCV fx, fy, cx, cy [pixel]
    distortion_coefficients: tuple[float, ...]
    pitch_down_rad: float
    offset_frd_m: tuple[float, float, float]
    sensor_model: str
    scaler_crop: tuple[int, int, int, int] | None
    measured: bool


def load_calibration(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("Calibration must be a JSON object")
    width, height = data.get("width"), data.get("height")
    if any(type(n) is not int or not 0 < n <= 16384 for n in (width, height)):
        raise ValueError("Invalid calibration image size")
    k = _numbers([data.get(s) for s in ("fx", "fy", "cx", "cy")], (4,), "camera intrinsics")
    if min(k[:2]) <= 0 or not (0 <= k[2] < width and 0 <= k[3] < height):
        raise ValueError("Invalid focal lengths or principal point")
    d = _numbers(data.get("distortion_coefficients"), (4, 5, 8, 12, 14), "distortion coefficients")
    offset = _numbers(data.get("offset_frd_m"), (3,), "body offset")
    pitch, = _numbers([data.get("pitch_down_deg")], (1,), "mount pitch")
    if not 0 <= pitch <= 90:
        raise ValueError("Mount pitch must be in degrees below horizontal [0,90]")
    sensor = data.get("sensor_model")
    if not isinstance(sensor, str) or not sensor.strip():
        raise ValueError("Missing camera sensor model")
    # measured=True zapisuje fit po walidacji ujęć. Przykładowe fx/fy z JSON
    # służą do podglądu; sam ręczny przełącznik nie wykonuje pomiaru obiektywu.
    measured = data.get("measured")
    crop = _crop(data.get("scaler_crop"))
    if type(measured) is not bool or (measured and crop is None):
        raise ValueError("A measured camera profile must declare its calibration ScalerCrop")
    return CameraModel(width, height, k, d, math.radians(pitch), offset, sensor.strip(), crop, measured)


def boot_to_monotonic(sensor_ns, boot_now_ns, mono_now_ns):
    """Transfer libcamera's CLOCK_BOOTTIME exposure timestamp to CLOCK_MONOTONIC."""
    if type(sensor_ns) is not int or not 0 < sensor_ns <= boot_now_ns:
        raise ValueError("Missing, invalid or future SensorTimestamp")
    stamp = mono_now_ns - (boot_now_ns - sensor_ns)
    if stamp < 0:
        raise ValueError("Invalid camera timestamp clock origin")
    return stamp


class PiCameraSource:
    def __init__(self, calibration, fps=30, camera_num=0, exposure_us=None):
        if not math.isfinite(fps) or not 0 < fps <= 60 or camera_num < 0:
            raise ValueError("FPS must be in (0,60], camera number must be nonnegative")
        if exposure_us is not None and (type(exposure_us) is not int or not 0 < exposure_us <= 1e6 / fps):
            raise ValueError("Exposure must be positive microseconds within the frame period")
        self.calibration = calibration
        self.camera_num = camera_num
        self.fps = fps
        self.exposure_us = exposure_us
        self.last_exposure_us = None
        self.camera = None
        self.last_scaler_crop = None
        self.last_sensor_ns = None

    def __enter__(self):
        try:
            from picamera2 import Picamera2
        except ImportError as exc:
            raise RuntimeError("Picamera2 is required for live capture (Raspberry Pi OS python3-picamera2)") from exc
        if not hasattr(time, "CLOCK_BOOTTIME"):
            raise RuntimeError("Live capture needs Linux CLOCK_BOOTTIME")
        self.camera = Picamera2(self.camera_num)
        model = self.calibration
        try:
            reported = self.camera.camera_properties.get("Model", "")
            if str(reported).casefold() != model.sensor_model.casefold():
                raise ValueError(f"Profile for {model.sensor_model}, connected camera reports {reported!r}")
            # BGR888 gives R,G,B byte order in Picamera2's NumPy arrays.
            config = self.camera.create_video_configuration(
                main={"size": (model.width, model.height), "format": "BGR888"},
                controls={"FrameRate": self.fps}, buffer_count=3, queue=False)
            self.camera.configure(config)
            actual = self.camera.camera_configuration()["main"]
            if tuple(actual["size"]) != (model.width, model.height) or actual["format"] != "BGR888":
                raise ValueError("Negotiated camera format/size differs from calibration")
            # Wartość CLI ma jednostkę mikrosekundy. Rzeczywistą ExposureTime
            # odczytujemy ponownie z metadanych każdej ukończonej ekspozycji.
            if self.exposure_us is not None:
                minimum, maximum, _ = self.camera.camera_controls["ExposureTime"]
                if not minimum <= self.exposure_us <= maximum:
                    raise ValueError(f"Sensor supports {minimum}..{maximum} us exposure in this mode")
                self.camera.set_controls({"ExposureTime": self.exposure_us})
            self.camera.start()
        except BaseException:
            self.camera.close()
            self.camera = None
            raise
        return self

    def read(self):
        request = self.camera.capture_request()
        try:
            metadata = request.get_metadata()
            sensor_ns = metadata.get("SensorTimestamp")
            # Sample MONOTONIC before BOOTTIME so scheduler delays can only make
            # the converted image look older, never newly fresh.
            mono_now = time.monotonic_ns()
            boot_now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            stamp = boot_to_monotonic(sensor_ns, boot_now, mono_now)
            if self.last_sensor_ns is not None and sensor_ns <= self.last_sensor_ns:
                raise ValueError("Repeated or out-of-order camera SensorTimestamp")
            self.last_sensor_ns = sensor_ns
            self.last_exposure_us = metadata.get("ExposureTime")
            self.last_scaler_crop = _crop(metadata.get("ScalerCrop"))
            # Zmiana wycinka sensora zmienia odwzorowanie pikseli i K. Odrzucamy
            # taką klatkę, zamiast skalować kalibrację na podstawie samego rozmiaru.
            crop = self.calibration.scaler_crop
            if crop is not None and crop != self.last_scaler_crop:
                raise ValueError(f"Frame ScalerCrop {self.last_scaler_crop} differs from calibration {crop}")
            # make_array transfers pixels to an independent NumPy array before release().
            rgb = request.make_array("main")
            if rgb.dtype != np.uint8 or rgb.shape != (self.calibration.height, self.calibration.width, 3):
                raise ValueError("Camera returned pixels that differ from calibration")
            return rgb, stamp
        finally:
            request.release()

    def __exit__(self, *_):
        if self.camera is not None:
            try:
                self.camera.stop()
            finally:
                self.camera.close()
                self.camera = None


def make_detector(model, marker_id=0):
    # Rozmiar 0,64 m dotyczy czarnego obrysu ID 0 na białej planszy 0,80 m.
    # Zmierz wydruk. Błąd wymiaru przekłada się na skalę pozycji solvePnP.
    return RelativeLandingVision(model, markers=(MarkerSpec(marker_id, .64),),
                                 distortion_coefficients=model.distortion_coefficients)


def marker_forward_body(observation, model, quaternion_frd_to_ned=(1., 0., 0., 0.)):
    """Project corners onto the horizontal car roof, return a nose unit vector in FRD."""
    w, x, y, z = quaternion_frd_to_ned
    # NED down in aircraft axes, the third row of the body→NED rotation.
    down = np.array([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)])
    fx, fy, cx, cy = model.intrinsics
    matrix = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]])
    rays = cv2.undistortPoints(observation.corners, matrix, np.array(model.distortion_coefficients)).reshape(4, 2)
    s, c = math.sin(model.pitch_down_rad), math.cos(model.pitch_down_rad)
    body_rays = np.column_stack((c-s*rays[:, 1], rays[:, 0], s+c*rays[:, 1]))
    depth = body_rays @ down
    if not np.isfinite(depth).all() or np.min(depth) <= .05:
        raise ValueError("AMBIGUOUS_MARKER_HEADING")
    # Górna krawędź nadruku wskazuje przód auta. Model zakłada poziomy dach,
    # a quaternion opisuje postawę drona w chwili ekspozycji, również w zakręcie.
    # Scale to a plane 1m below camera. The actual roof distance cancels
    # when normalizing its front-edge minus rear-edge vector.
    plane_points = body_rays / depth[:, None]
    forward = plane_points[:2].mean(axis=0) - plane_points[2:].mean(axis=0)
    length = np.linalg.norm(forward)
    if not np.isfinite(length) or length < 1e-8:
        raise ValueError("AMBIGUOUS_MARKER_HEADING")
    return tuple(forward / length)


def landing_packet(observation, session, seq):
    # Kontrakt JSON v1 zachowuje wektor od soczewki w osiach BODY_FRD.
    # FC zastosuje PLND_CAM_POS_*, więc tu nie dodajemy offsetu montażowego.
    return dict(schema_version=1, session=session, seq=seq, target_id="landing-pad",
                capture_mono_ns=observation.capture_mono_ns, sample_time_ns=observation.capture_mono_ns,
                frame="BODY_FRD", position_body_m=list(observation.position_body_m),
                reprojection_error_px=observation.reprojection_error_px,
                image_bounds_norm=list(observation.image_bounds_norm))


def observe(source, model, detector, args, sender):
    session = args.session or uuid.uuid4().hex
    seen_frames = sequence = 0
    while not args.frames or seen_frames < args.frames:
        rgb, stamp = source.read()
        seen_frames += 1
        observation = detector.detect(rgb, stamp)
        # Kontrola także po detekcji uwzględnia czas CPU i oczekiwania systemu.
        age_ns = time.monotonic_ns() - stamp
        row = dict(frame=seen_frames, capture_mono_ns=stamp, age_ms=round(age_ns/1e6, 2),
                   scaler_crop=source.last_scaler_crop, exposure_us=source.last_exposure_us, measured=model.measured,
                   status=detector.last_reason, published=False)
        if observation is not None:
            if 0 <= age_ns <= MAX_AGE_NS:
                packet = landing_packet(observation, session, sequence)
                row.update(marker_id=observation.marker_id, position_body_m=packet["position_body_m"],
                           image_bounds_norm=packet["image_bounds_norm"], edge_px=observation.min_edge_px,
                           reprojection_error_px=observation.reprojection_error_px)
                if sender is not None:
                    sender.sendto(json.dumps(packet, allow_nan=False).encode("utf-8"), ("127.0.0.1", args.target_port))
                    row["published"] = True
                    sequence += 1
            else:
                row["status"] = "INFERENCE_TOO_LATE"
        print(json.dumps(row, allow_nan=False), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Raspberry Pi ArUco camera → local landing observations")
    parser.add_argument("--calibration", type=Path, default=ROOT/"config/camera.example.json")
    parser.add_argument("--fps", type=float, default=30)
    parser.add_argument("--exposure-us", type=int, help="request a fixed sensor exposure (default: automatic)")
    parser.add_argument("--camera-num", type=int, default=0)
    parser.add_argument("--frames", type=int, default=0, help="stop after N exposures; default continuously")
    parser.add_argument("--publish", action="store_true", help="send measurements to the local landing bridge")
    parser.add_argument("--target-port", type=int, default=14601)
    parser.add_argument("--session", help="source ID (default: unique ID per start)")
    args = parser.parse_args(argv)
    if args.frames < 0 or not 1 <= args.target_port <= 65535 or (
            args.session is not None and (not args.session.strip() or len(args.session) > 128)):
        parser.error("invalid frame count, port or session")
    try:
        model = load_calibration(args.calibration)
        if not math.isclose(model.pitch_down_rad, math.pi / 2, abs_tol=1e-6):
            raise ValueError("The centered-landing camera must point straight down (pitch_down_deg=90)")
        if args.publish and not model.measured:
            raise ValueError("Publishing needs a measured calibration for this sensor, lens and stream")
        detector = make_detector(model)
        with PiCameraSource(model, args.fps, args.camera_num, args.exposure_us) as source:
            if args.publish:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                    observe(source, model, detector, args, sender)
            else:
                observe(source, model, detector, args, None)
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"Camera stopped: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
