#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"

# Raspberry Pi OS provides mutually compatible libcamera, Picamera2 and OpenCV.
sudo apt-get update
sudo apt-get install -y python3-venv python3-picamera2 python3-opencv python3-numpy python3-lxml rpicam-apps
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python - <<'PY'
import sys
import cv2
import picamera2
from pymavlink import mavutil
if sys.version_info < (3, 11) or not hasattr(cv2, "aruco"):
    raise SystemExit("Required: Python 3.11+ and OpenCV with cv2.aruco.")
print(f"Python {sys.version.split()[0]} / OpenCV {cv2.__version__} / Picamera2 + MAVLink OK")
PY
.venv/bin/python bridge.py follow --check
.venv/bin/python bridge.py landing --check
