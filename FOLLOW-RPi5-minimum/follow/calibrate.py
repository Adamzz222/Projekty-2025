"""Capture and fit a lens calibration using the same Picamera2 stream as the detector."""
import argparse
import json
import math
from pathlib import Path
import sys
import uuid

import cv2
import numpy as np

# Liczba wewnętrznych przecięć szachownicy w osiach kolumny, wiersze.
# Bok kratki jest osobnym pomiarem --square-mm i nie wynika z liczby pól.
PATTERN = (9, 6)  # inner corners of assets/chessboard-a4.svg


def find_corners(rgb):
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, PATTERN, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
    return corners.astype(np.float32) if ok else None


def capture(args):
    from pi_camera import PiCameraSource, load_calibration
    directory = args.directory
    directory.mkdir(parents=True, exist_ok=True)
    manifest = directory / "capture.json"
    if any(directory.iterdir()):
        raise ValueError("Choose an empty directory for one camera, lens and focus setting.")
    profile = load_calibration(args.profile)
    with PiCameraSource(profile, camera_num=args.camera_num) as source:
        records = []
        crop = None
        while True:
            try:
                answer = input(f"{len(records)} saved. Move the board, Enter to capture or q to finish: ")
            except EOFError:
                break
            if answer.strip().lower() == "q":
                break
            rgb, stamp = source.read()
            current = source.last_scaler_crop
            if not current or (crop is not None and list(current) != crop):
                raise ValueError("Missing or changed sensor crop. Start a new collection.")
            crop = list(current)
            if find_corners(rgb) is None:
                print("All 9 x 6 inner corners must be visible. Frame omitted.")
                continue
            filename = f"board-{len(records):03d}.png"
            if not cv2.imwrite(str(directory / filename), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
                raise OSError(f"Could not save {filename}")
            records.append({"file": filename, "capture_mono_ns": stamp})
            # Manifest utrwala strumień, na którym wykonano pomiar. Jedna seria
            # obejmuje jeden obiektyw, ustawienie ostrości i wycinek sensora.
            data = dict(sensor_model=profile.sensor_model, width=profile.width, height=profile.height,
                        scaler_crop=crop, camera_num=args.camera_num, frames=records)
            temp = manifest.with_suffix(".tmp")
            temp.write_text(json.dumps(data, indent=2), encoding="utf-8")
            temp.replace(manifest)
    return 0


def fit_views(views, image_size, square_mm):
    if not math.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("Measured square size must be positive in mm.")
    if len(views) < 14:
        raise ValueError("Capture at least 14 different views with all corners visible.")
    width, height = image_size
    norm = np.array(image_size, dtype=np.float32)
    points = np.asarray(views).reshape(len(views), -1, 2) / norm
    # Pokrycie obrazu kontrolujemy niezależnie w X i Y. Rozrzut środków planszy
    # musi wynieść co najmniej 30% odpowiedniego wymiaru strumienia.
    centres = points.mean(axis=1)
    if min(centres.max(axis=0) - centres.min(axis=0)) < .30:
        raise ValueError("Move the board around the sensor, including corners and edges.")
    board = np.zeros((np.prod(PATTERN), 3), np.float32)
    board[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * square_mm / 1000
    # Co czwarte ujęcie pozostaje poza dopasowaniem K i dystorsji.
    # Na nim oceniamy reprojekcję po wyznaczeniu wyłącznie pozy szachownicy.
    training = [v for i, v in enumerate(views) if i % 4]
    validation = [v for i, v in enumerate(views) if not i % 4]
    rms, matrix, distortion, rotations, _ = cv2.calibrateCamera([board] * len(training), training, image_size, None, None)
    # Rozrzut składowych normalnych >=0,22 w obu osiach wymusza różne pochylenia.
    # To bezwymiarowa kontrola geometrii zbioru, osobna od RMS w pikselach.
    normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rotations])
    if min(np.ptp(normals[:, :2], axis=0)) < .22:
        raise ValueError("Tilt the board around both axes and repeat calibration.")
    metrics = []
    for view in validation:
        ok, r, t = cv2.solvePnP(board, view, matrix, distortion)
        if not ok:
            raise ValueError("Cannot recover board pose on a held-out image.")
        reprojection = cv2.projectPoints(board, r, t, matrix, distortion)[0]
        metrics.append(float(np.sqrt(np.mean(np.sum((view - reprojection) ** 2, axis=2)))))
    # Bramki odbioru kalibracji: RMS treningu <=1 px i każde odłożone ujęcie
    # <=1,5 px. Zmiana tych progów wymaga ponownej oceny błędów metrycznych.
    if (not np.isfinite(matrix).all() or not np.isfinite(distortion).all()
            or not (0 < matrix[0, 2] < width and 0 < matrix[1, 2] < height)
            or not (min(matrix[0, 0], matrix[1, 1]) > 0 and math.isfinite(rms))
            or not np.isfinite(metrics).all() or rms > 1.0 or max(metrics) > 1.5):
        raise ValueError(f"Calibration rejected. Training RMS {rms:.2f} px, held-out worst {max(metrics):.2f} px.")
    return dict(fx=matrix[0, 0], fy=matrix[1, 1], cx=matrix[0, 2], cy=matrix[1, 2],
                distortion_coefficients=distortion.ravel().tolist()), dict(
                    training_views=len(training), held_out_views=len(validation),
                    training_rms_px=rms, held_out_worst_rms_px=max(metrics), square_mm=square_mm)


def fit(args):
    from pi_camera import load_calibration
    profile = load_calibration(args.profile)
    raw = json.loads(args.profile.read_text(encoding="utf-8"))
    session = json.loads((args.directory / "capture.json").read_text(encoding="utf-8"))
    for field in ("width", "height", "sensor_model"):
        if raw[field] != session[field]:
            raise ValueError(f"Capture and selected profile disagree on {field}.")
    views = []
    for record in session["frames"]:
        path = args.directory / record["file"]
        image = cv2.imread(str(path))
        if image is None or image.shape[:2] != (profile.height, profile.width):
            raise ValueError(f"Capture missing or wrong size: {path}")
        corners = find_corners(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        if corners is None:
            raise ValueError(f"Board cannot be located: {path}")
        views.append(corners)
    intrinsics, report = fit_views(views, (profile.width, profile.height), args.square_mm)
    # Dopasowanie aktualizuje optykę. pitch_down_deg i offset_frd_m zachowują
    # wartości profilu i wymagają osobnego pomiaru rzeczywistego montażu.
    raw.update(intrinsics, measured=True, scaler_crop=session["scaler_crop"])
    if args.out.exists():
        raise ValueError(f"Output already exists. Choose a new output: {args.out}")
    temp = args.out.with_name(f".{uuid.uuid4().hex}.json")
    try:
        temp.write_text(json.dumps(raw, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        load_calibration(temp)
        with args.out.open("x", encoding="utf-8") as out:
            out.write(temp.read_text(encoding="utf-8"))
    finally:
        temp.unlink(missing_ok=True)
    print(json.dumps(report, indent=2))
    print(f"Saved {args.out}. Verify mounting pitch and lever arm on the vehicle.")
    return 0


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    modes = cli.add_subparsers(dest="mode", required=True)
    for name in ("capture", "fit"):
        p = modes.add_parser(name)
        p.add_argument("directory", type=Path)
        p.add_argument("--profile", type=Path, required=True)
        if name == "capture":
            p.add_argument("--camera-num", type=int, default=0)
        else:
            p.add_argument("--square-mm", type=float, required=True)
            p.add_argument("--out", type=Path, required=True)
    args = cli.parse_args()
    try:
        return capture(args) if args.mode == "capture" else fit(args)
    except (OSError, ValueError, KeyError, RuntimeError, ImportError, cv2.error) as exc:
        print(f"Calibration: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
