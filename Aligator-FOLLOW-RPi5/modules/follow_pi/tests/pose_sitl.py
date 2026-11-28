"""Check the Pi exposure-clock receiver against a newly launched, disarmed Linux SITL."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import socket
from statistics import median
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pi_telemetry import MAX_SYNC_RTT_NS, PoseReceiver


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def inspect_link(receiver, proc):
    counts = Counter()
    rtts = []
    armed = False
    last_pose = None
    original = receiver.history.ingest

    def ingest(msg, now):
        nonlocal armed
        counts[msg.get_type()] += 1
        if msg.get_type() == "HEARTBEAT":
            armed = armed or bool(msg.base_mode & 128)
        if msg.get_type() == "TIMESYNC" and msg.ts1 == receiver.history.pending_request:
            rtts.append((now - msg.ts1) / 1e6)
        original(msg, now)

    with receiver.condition:
        receiver.history.ingest = ingest

    started = time.monotonic()
    deadline = started + 65
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise RuntimeError("isolated SITL exited during telemetry warmup")
        last_pose = receiver.at(time.monotonic_ns())
        if last_pose is not None:
            break
    first_pose_s = time.monotonic() - started if last_pose is not None else None
    samples = 30
    valid = 0
    latency_ms = []
    if last_pose is not None:
        # Model exposure followed by 15 ms of image processing. Production
        # at() then waits for the next pose bracket using its normal deadline.
        for _ in range(samples):
            exposure = time.monotonic_ns()
            time.sleep(.015)
            pose = receiver.at(exposure)
            if pose is not None:
                valid += 1
                last_pose = pose
                latency_ms.append((time.monotonic_ns() - exposure) / 1e6)
            time.sleep(.025)
    with receiver.condition:
        pos = list(receiver.history.positions)
        att = list(receiver.history.attitudes)
        kinds, delays, was_armed = dict(counts), list(rtts), armed
    def gap_ms(history):
        gaps = [b[0] - a[0] for a, b in zip(history, history[1:])]
        return round(median(gaps) / 1e6, 2) if gaps else None
    home_error = None
    if last_pose:
        home_error = math.hypot((last_pose.lat_deg - 50) * 111_320,
            (last_pose.lon_deg - 19) * math.cos(math.radians(50)) * 111_320)
    return dict(passed=valid >= 27 and not was_armed and home_error is not None and home_error < 30,
        armed_observed=was_armed, first_pose_s=first_pose_s, samples_after_warmup=samples if first_pose_s is not None else 0,
        bracketed_poses=valid, pose_wait_median_ms=median(latency_ms) if latency_ms else None,
        timesync_matches=len(delays), timesync_within_gate=sum(0 <= value <= MAX_SYNC_RTT_NS / 1e6 for value in delays),
        timesync_rtt_median_ms=median(delays) if delays else None, timesync_rtt_max_ms=max(delays, default=None),
        attitude_timestamp_median_gap_ms=gap_ms(att), position_timestamp_median_gap_ms=gap_ms(pos),
        last_pose_error_from_sitl_home_m=home_error, received=kinds)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", required=True, type=Path, help="local x86-64 Linux ArduCopter SITL executable")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    port = free_port()
    report = dict(scenario="disarmed SITL on loopback, exposure timestamps from host monotonic clock",
        binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(), port=port, passed=False)
    with tempfile.TemporaryDirectory(prefix="gepard-pi-pose-") as temp, PoseReceiver(port) as receiver:
        log_path = Path(temp) / "sitl.log"
        with log_path.open("wb") as log:
            # The instance offsets any optional built-in peripheral ports; the
            # data port is independently allocated for this run's receiver.
            args_sitl = [str(binary), "--model", "quad", "--home", "50,19,200,0",
                "--instance", "91", "--serial0", f"udpclient:127.0.0.1:{port}",
                "--serial1", "none", "--serial2", "none", "--speedup", "1",
                "--rc-in-port", str(free_port()), "--irlock-port", str(free_port()),
                "--sim-port-in", str(free_port()), "--sim-port-out", str(free_port())]
            proc = subprocess.Popen(args_sitl, cwd=temp, stdout=log, stderr=subprocess.STDOUT)
            try:
                report.update(inspect_link(receiver, proc))
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=3)
        if not report["passed"]:
            print(log_path.read_text(errors="replace")[-2000:], file=sys.stderr)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
