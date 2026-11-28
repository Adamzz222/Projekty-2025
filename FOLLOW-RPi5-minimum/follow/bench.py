"""Exercise the Pi detector on constructed exposures. Never opens a camera or MAVLink."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from gepard_landing.vision import RelativeLandingVision
from pi_camera import load_calibration

ROOT = Path(__file__).resolve().parent


def printed_board(size):
    """Rasterize the actual print asset including its 80 mm white border."""
    svg = ET.parse(ROOT / "assets/aruco-landing-80cm.svg").getroot()
    board = np.full((size, size), 255, np.uint8)
    for rect in svg.findall("{http://www.w3.org/2000/svg}rect"):
        if rect.get("fill") == "black":
            x, y, w, h = (float(rect.attrib[k]) for k in ("x", "y", "width", "height"))
            x0, x1, y0, y1 = (round(v * size / 800) for v in (x, x+w, y, y+h))
            board[y0:y1, x0:x1] = 0
    return board


def run(directory):
    profile = load_calibration(ROOT / "config/camera.example.json")
    detector = RelativeLandingVision(profile, distortion_coefficients=profile.distortion_coefficients)
    w, h = profile.width, profile.height
    unit = min(w, h) // 3
    board = printed_board(unit)
    cx, cy = w // 2, h // 2
    stamp = 1_000_000_000
    scenarios = [
        ("Srodek", "center", True), ("Prawa strona", "right", True),
        ("Rysa", "scratch", True), ("Dwa ID 0", "duplicate", False),
        ("Uciety kod", "clipped", False), ("Stara klatka", "stale", False),
    ]
    thumbs, results = [], []
    for title, kind, expected in scenarios:
        gray = np.full((h, w), 175, dtype=np.uint8)
        x = cx + (w // 4 if kind == "right" else 0)
        if kind == "clipped":
            x = w
        left, top = x-unit//2, cy-unit//2
        square = board.copy()
        if kind == "scratch":
            cv2.line(square, (unit//5, unit//2), (unit*3//4, unit//3), 130, 2)
        gray[top:top+unit, left:min(w,left+unit)] = square[:, :min(unit,w-left)]
        if kind == "duplicate":
            gray[top:top+unit, 15:15+unit] = square
        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
        delay = 300_000_000 if kind == "stale" else 30_000_000
        obs = detector.detect(rgb, stamp, now_ns=stamp+delay)
        passed = (obs is not None) == expected
        if obs:
            x_fwd, y_right, _ = obs.position_body_m
            passed &= abs(x_fwd) < .025 and (y_right > .30 if kind == "right" else abs(y_right) < .025)
            cv2.polylines(rgb, [np.round(obs.corners).astype(np.int32)], True, (0, 150, 40), 6)
        if kind == "duplicate":
            passed &= detector.last_reason == "AMBIGUOUS_ID"
        if kind == "stale":
            passed &= detector.last_reason == "STALE_FRAME"
        results.append(dict(scene=kind, expected_detection=expected, reason=detector.last_reason,
                            pass_test=bool(passed), position_body_m=list(obs.position_body_m) if obs else None))
        thumb = cv2.resize(rgb, (360, round(360*h/w)), interpolation=cv2.INTER_AREA)
        panel = cv2.copyMakeBorder(thumb, 0, 55, 2, 2, cv2.BORDER_CONSTANT, value=(245,245,245))
        cv2.putText(panel, title, (12, thumb.shape[0]+23), cv2.FONT_HERSHEY_SIMPLEX, .67, (21,21,21), 1, cv2.LINE_AA)
        cv2.putText(panel, detector.last_reason, (12, thumb.shape[0]+45), cv2.FONT_HERSHEY_SIMPLEX, .46, (50,80,60), 1, cv2.LINE_AA)
        thumbs.append(panel)
    directory.mkdir(parents=True, exist_ok=True)
    sheet = np.vstack([np.hstack(thumbs[:3]), np.hstack(thumbs[3:])])
    if not cv2.imwrite(str(directory / "frames.png"), cv2.cvtColor(sheet, cv2.COLOR_RGB2BGR)):
        raise OSError("Cannot write frames.png")
    report = dict(source="synthetic RGB using bundled print SVG", opencv=cv2.__version__, cases=results)
    (directory / "results.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for row in results:
        print(f"{'PASS' if row['pass_test'] else 'FAIL'} {row['scene']}: {row['reason']}")
    return int(any(not row["pass_test"] for row in results))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("logs/bench"))
    raise SystemExit(run(parser.parse_args().output))
