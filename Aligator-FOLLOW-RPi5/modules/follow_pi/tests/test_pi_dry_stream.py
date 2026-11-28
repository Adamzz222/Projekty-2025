"""Printed target -> Pi image path -> UDP -> actual dry-run bridge and journal."""
import csv
from dataclasses import replace
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

import cv2
import numpy as np

from bench import ROOT, printed_board
from follow_camera import FollowObservations
from gepard_follow.config import load_config
from pi_camera import landing_packet, load_calibration, make_detector, marker_forward_body
from pi_telemetry import AircraftPose


class LocalProcessTest(unittest.TestCase):
    def check_stream(self, mode):
        camera = "follow-camera" if mode == "follow" else "camera"
        model = load_calibration(ROOT / f"config/{camera}.example.json")
        detector = make_detector(model)
        board = printed_board(290)
        frame = np.full((model.height, model.width), 180, np.uint8)
        x, y = model.width // 2 - 145, model.height // 2 - 145
        frame[y:y+290, x:x+290] = board
        # Decode once; replay a stationary fixture with a controlled acquisition cadence.
        observation = detector.detect(cv2.cvtColor(frame, cv2.COLOR_GRAY2RGB), 1000, now_ns=1001)
        self.assertIsNotNone(observation)
        lost = detector.detect(np.full((model.height, model.width, 3), 180, np.uint8), 1100, now_ns=1101)
        self.assertIsNone(lost)
        source = FollowObservations(load_config(ROOT / "config/follow.toml"), 120.0)
        pose = AircraftPose(52.0, 20.0, (1., 0., 0., 0.))
        with tempfile.TemporaryDirectory() as temp, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            directory = Path(temp)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.bind(("127.0.0.1", 0))
                port = probe.getsockname()[1]
            cfg = (ROOT / f"config/{mode}.toml").read_text(encoding="utf-8")
            original_port = 15151 if mode == "follow" else 14601
            config_path = directory / "replay.toml"
            config_path.write_text(cfg.replace(f"bind_port = {original_port}", f"bind_port = {port}"), encoding="utf-8")
            command = [sys.executable, "-B", str(ROOT / "bridge.py"), mode, "--dry-run",
                       "--config", str(config_path), "--duration", "3"]
            with subprocess.Popen(command, cwd=temp, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as process:
                try:
                    deadline = time.monotonic() + 10
                    while not any(directory.glob("logs/*/*")) and process.poll() is None and time.monotonic() < deadline:
                        time.sleep(.02)
                    self.assertTrue(any(directory.glob("logs/*/*")), "Bridge failed to open its input and journal")
                    for seq in range(12):
                        stamp = time.monotonic_ns()
                        observation = replace(observation, capture_mono_ns=stamp)
                        if mode == "landing":
                            packet = landing_packet(observation, "bench", seq)
                        else:
                            packet = source.packet(stamp, stamp, pose, observation.body_origin_position_m,
                                                   marker_forward_body(observation, model))
                        if packet is not None:
                            tx.sendto(json.dumps(packet).encode(), ("127.0.0.1", port))
                        time.sleep(.08)
                    output, _ = process.communicate(timeout=10)
                finally:
                    if process.poll() is None:
                        process.kill()
                self.assertEqual(process.returncode, 0, output)
            journal, = directory.glob("logs/*/*")
            with journal.open(encoding="utf-8") as stream:
                if mode == "follow":
                    rows = list(csv.DictReader(stream))
                    self.assertEqual(rows[-1]["state"], "WAITING")
                else:
                    rows = [json.loads(line) for line in stream]
                    self.assertIsNone(rows[-1]["observation"])
                    self.assertTrue(all(not r["mode_command"] and not r["velocity_command"] for r in rows))
            emitted = [r for r in rows if r["command"] == "DRY_RUN_TARGET"]
            self.assertGreater(len(emitted), 1)
            self.assertFalse(any(int(r["rejected_packets"]) for r in rows))
            self.assertFalse(rows[-1]["command"])

    def test_follow_stream_and_expiry(self):
        self.check_stream("follow")

    def test_landing_stream_and_expiry(self):
        self.check_stream("landing")
