#!/usr/bin/env python3
"""Isolated SITL integration. Creates its own simulator; NEVER attaches to an FC.

The production module has no arm/takeoff code. Those commands exist only in this
test, on randomly allocated loopback ports of the child simulator started here.
"""
import argparse
import csv
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim_target import state_at, sample_packet
from pymavlink import mavutil

_allocated_ports = set()


def port(kind=socket.SOCK_STREAM):
    while True:
        with socket.socket(socket.AF_INET, kind) as s:
            s.bind(("127.0.0.1", 0))
            value = s.getsockname()[1]
        if value not in _allocated_ports:
            _allocated_ports.add(value)
            return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", default=str(ROOT / ".sitl/arducopter"))
    parser.add_argument("--scenario", choices=["stationary", "constant", "accelerate", "brake", "hard_brake", "turn90", "uturn", "loss100", "loss500", "disappear", "delayed", "manual", "process_crash", "source_restart", "link_loss"], default="brake")
    parser.add_argument("--speed", type=float, default=3.0)
    parser.add_argument("--distance", type=float, default=2.0, help="test-only nominal offset in metres")
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0 < args.speed <= 40:
        parser.error("speed must be finite and in (0, 40] m/s")
    if not math.isfinite(args.distance) or not 0 < args.distance <= 50:
        parser.error("distance must be finite and in (0, 50] m")
    binary = Path(args.binary).resolve(strict=True)
    resultdir = ROOT / "test-results" / (time.strftime("%Y%m%d_%H%M%S") + "_" + args.scenario + "_" + uuid.uuid4().hex[:6])
    resultdir.mkdir(parents=True)
    p0, p1, udpport = port(), port(), port(socket.SOCK_DGRAM)
    params = """FRAME_CLASS 1
FRAME_TYPE 1
ARMING_CHECK 0
FS_THR_ENABLE 0
FS_GCS_ENABLE 0
BRD_SAFETY_DEFLT 0
SERIAL0_PROTOCOL 2
SERIAL1_PROTOCOL 2
FOLL_ENABLE 1
FOLL_SYSID 42
FOLL_OFS_TYPE 1
FOLL_OFS_X -2
FOLL_OFS_Y 0
FOLL_OFS_Z -8
FOLL_ALT_TYPE 0
FOLL_TIMEOUT 0.5
RC3_TRIM 1000
RC3_MIN 1000
RC3_MAX 2000
# Simulation calibration convention from ArduPilot Copter-4.7.1
# Tools/autotest/default_params/copter.parm (not hardware calibration).
INS_ACCOFFS_X 0.001
INS_ACCOFFS_Y 0.001
INS_ACCOFFS_Z 0.001
INS_ACCSCAL_X 1.001
INS_ACCSCAL_Y 1.001
INS_ACCSCAL_Z 1.001
INS_ACC2OFFS_X 0.001
INS_ACC2OFFS_Y 0.001
INS_ACC2OFFS_Z 0.001
INS_ACC2SCAL_X 1.001
INS_ACC2SCAL_Y 1.001
INS_ACC2SCAL_Z 1.001
"""
    params = params.replace("FOLL_OFS_X -2\n", f"FOLL_OFS_X {-args.distance}\n")
    (resultdir / "sitl-only.parm").write_text(params)
    config = (ROOT / "config/sim.toml").read_text().replace("tcp:127.0.0.1:5772", f"tcp:127.0.0.1:{p1}").replace("bind_port = 15151", f"bind_port = {udpport}")
    # Explicit test overrides allow stress tests beyond the shipped 3 m/s profile.
    config = config.replace("max_speed_mps = 3.0", f"max_speed_mps = {max(3.0, args.speed)}")
    config = config.replace("FOLL_OFS_X = -2.0", f"FOLL_OFS_X = {-args.distance}")
    config = config.replace('log_dir = "logs"', 'log_dir = "' + str(resultdir / "logs") + '"')
    (resultdir / "config.toml").write_text(config)
    handles, simulator, module, connection, proxy = [], None, None, None, None
    report = {"scenario": args.scenario, "speed_mps": args.speed, "distance_m": args.distance,
              "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
              "passed": False, "result_dir": str(resultdir)}
    report["source_sha256"] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in sorted((ROOT / "gepard_follow").glob("*.py"))}
    report["harness_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    samples = []
    try:
        simlog = (resultdir / "sitl.log").open("w")
        handles.append(simlog)
        simulator = subprocess.Popen([str(binary), "--model", "quad", "--home", "50,19,200,0",
            "--serial0", f"tcp:{p0}", "--serial1", f"tcp:{p1}", "--defaults", str(resultdir / "sitl-only.parm"),
            "--serial2", f"tcp:{port()}", "--rc-in-port", str(port(socket.SOCK_DGRAM)),
            "--sim-port-in", str(port(socket.SOCK_DGRAM)), "--sim-port-out", str(port(socket.SOCK_DGRAM)),
            "--irlock-port", str(port(socket.SOCK_DGRAM)),
            "--speedup", "1"], cwd=resultdir, stdout=simlog, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + 15
        while True:
            if simulator.poll() is not None:
                raise RuntimeError("SITL child exited before connection")
            try:
                connection = mavutil.mavlink_connection(f"tcp:127.0.0.1:{p0}", source_system=255)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.2)
        hb = connection.wait_heartbeat(timeout=15)
        if hb is None or simulator.poll() is not None:
            raise RuntimeError("No heartbeat from child SITL")
        connection.mav.request_data_stream_send(1, 1, 0, 10, 1)
        connection.mav.command_long_send(1, 1, 512, 0, 148, 0, 0, 0, 0, 0, 0)
        position = None
        position_received = 0.0
        heartbeat_received = time.monotonic()
        ekf_flags = 0
        mode, armed = hb.custom_mode, bool(hb.base_mode & 128)
        next_hb = 0
        rc_throttle = 1000
        def pump(seconds, callback=None):
            nonlocal position, mode, armed, next_hb, ekf_flags, position_received, heartbeat_received
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if simulator.poll() is not None:
                    raise RuntimeError("Child simulator exited")
                if time.monotonic() >= next_hb:
                    connection.mav.heartbeat_send(6, 8, 0, 0, 0)
                    # Simulated pilot: low throttle for arming; centred once
                    # airborne, including in LOITER/ALT_HOLD failsafe tests.
                    connection.mav.rc_channels_override_send(1, 1, 1500, 1500, rc_throttle, 1500, 0, 0, 0, 0)
                    next_hb = time.monotonic() + 1
                for _ in range(200):
                    msg = connection.recv_match(blocking=False)
                    if msg is None:
                        break
                    if msg.get_srcSystem() != 1 or msg.get_srcComponent() != 1:
                        continue
                    if msg.get_type() == "HEARTBEAT":
                        mode, armed = msg.custom_mode, bool(msg.base_mode & 128)
                        heartbeat_received = time.monotonic()
                    elif msg.get_type() == "GLOBAL_POSITION_INT":
                        if position is None or msg.time_boot_ms != position.time_boot_ms:
                            position_received = time.monotonic()
                        position = msg
                    elif msg.get_type() == "EKF_STATUS_REPORT":
                        ekf_flags = msg.flags
                    elif msg.get_type() == "AUTOPILOT_VERSION":
                        v = msg.flight_sw_version
                        report["firmware"] = f"{v >> 24}.{(v >> 16) & 255}.{(v >> 8) & 255}"
                    elif msg.get_type() == "STATUSTEXT":
                        report.setdefault("fc_messages", []).append(str(msg.text))
                    elif msg.get_type() == "COMMAND_ACK":
                        report.setdefault("command_acks", []).append([msg.command, msg.result])
                if callback:
                    callback()
                time.sleep(0.02)

        # Cold SITL can need >40 s for GPS fusion. Read estimator readiness
        # instead of relying on a machine-dependent startup sleep.
        required_ekf = (mavutil.mavlink.EKF_ATTITUDE | mavutil.mavlink.EKF_VELOCITY_HORIZ
                        | mavutil.mavlink.EKF_POS_HORIZ_ABS)
        for _ in range(90):
            pump(1)
            if position and ekf_flags & required_ekf == required_ekf:
                break
        report["startup_ekf_flags"] = ekf_flags
        if not position or ekf_flags & required_ekf != required_ekf:
            raise RuntimeError("Child SITL estimator did not acquire absolute position")
        for _ in range(10):
            connection.mav.set_mode_send(1, 1, 4)  # test child only: GUIDED takeoff
            pump(1)
            if mode == 4:
                break
        if mode != 4:
            raise RuntimeError(f"Child SITL refused GUIDED (mode={mode})")
        connection.mav.rc_channels_override_send(1, 1, 1500, 1500, 1000, 1500, 0, 0, 0, 0)
        connection.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
        for _ in range(10):
            pump(1)
            if armed:
                break
        if not armed:
            raise RuntimeError("Child SITL did not arm; inspect sitl.log")
        connection.mav.command_long_send(1, 1, 22, 0, 0, 0, 0, 0, 0, 0, 8)
        for _ in range(45):
            pump(1)
            if position and position.relative_alt >= 7400:
                break
        if not position or position.relative_alt < 7400:
            raise RuntimeError("Child SITL did not reach test altitude")
        rc_throttle = 1500
        mlog = (resultdir / "module.log").open("w")
        handles.append(mlog)
        if args.scenario == "link_loss":
            from sitl_link_proxy import SITLProxy
            proxy = SITLProxy(p1).start()
            config = config.replace(f"tcp:127.0.0.1:{p1}", f"tcp:127.0.0.1:{proxy.port}")
            (resultdir / "config.toml").write_text(config)
        module = subprocess.Popen([sys.executable, str(ROOT / "main.py"), "--config", str(resultdir / "config.toml")],
                                  cwd=ROOT, stdout=mlog, stderr=subprocess.STDOUT)
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        session, seq = uuid.uuid4().hex, 0
        delayed_packets = deque()
        def publish(t, scenario):
            nonlocal seq
            st = state_at(t, scenario, args.speed)
            packet = sample_packet(st, session=session, seq=seq, capture_mono_ns=time.monotonic_ns())
            # Place the requested offset at home before target motion begins.
            packet["lat_deg"] += math.degrees(args.distance / 6378137.0)
            seq += 1
            if not st.drop:
                if args.scenario == "delayed" and t >= 5:
                    delayed_packets.append((time.monotonic() + 0.5, packet))
                else:
                    tx.sendto(json.dumps(packet).encode(), ("127.0.0.1", udpport))
            while delayed_packets and delayed_packets[0][0] <= time.monotonic():
                _, old_packet = delayed_packets.popleft()
                tx.sendto(json.dumps(old_packet).encode(), ("127.0.0.1", udpport))
            return st
        pump(4, lambda: publish(0, "stationary"))
        if module.poll() is not None:
            raise RuntimeError("Module exited before FOLLOW; inspect module.log")
        connection.mav.set_mode_send(1, 1, 23)
        pump(2, lambda: publish(0, "stationary"))
        if mode != 23:
            raise RuntimeError("Child SITL refused FOLLOW")
        start = time.monotonic()
        special_done = False
        loss_at = None
        loop_scenario = "constant" if args.scenario in ("manual", "process_crash", "delayed", "source_restart", "link_loss") else args.scenario
        def sample():
            nonlocal special_done, loss_at, session, seq
            t = time.monotonic() - start
            if args.scenario == "source_restart" and t >= 5 and not special_done:
                session, seq = uuid.uuid4().hex, 0
                loss_at = t
                special_done = True
            st = publish(t, loop_scenario)
            if args.scenario == "manual" and t >= 5 and not special_done:
                connection.mav.set_mode_send(1, 1, 2)
                special_done = True
            if args.scenario == "process_crash" and t >= 5 and not special_done:
                module.kill()  # only the child process we just created
                special_done = True
            if args.scenario == "link_loss" and t >= 5 and not special_done:
                proxy.cut()  # cut only this test's companion link; GCS stays connected
                special_done = True
            if st.drop and loss_at is None:
                loss_at = t
            if position:
                north = math.radians(position.lat / 1e7 - 50) * 6378137.0
                east = math.radians(position.lon / 1e7 - 19) * 6378137.0 * math.cos(math.radians(50))
                desired_n = st.north_m + args.distance - args.distance * math.cos(st.heading_rad)
                desired_e = st.east_m - args.distance * math.sin(st.heading_rad)
                samples.append(dict(t=t, mode=mode, north=north, east=east,
                    position_age_s=time.monotonic()-position_received,
                    heartbeat_age_s=time.monotonic()-heartbeat_received,
                    altitude_m=position.relative_alt/1000,
                    speed=math.hypot(position.vx, position.vy)/100,
                    target_n=st.north_m+args.distance, target_e=st.east_m,
                    error=math.hypot(north-desired_n, east-desired_e)))
        event_s = 5.0
        if args.scenario == "hard_brake":
            from sim_target import hard_brake_event_s
            event_s = hard_brake_event_s(args.speed)
        pump(max(16, event_s + 11), sample)
        tx.close()
        if not samples:
            raise RuntimeError("No position samples")
        tail = samples[-40:]
        report["final_mode"] = mode
        report["max_position_age_s"] = max(s["position_age_s"] for s in samples)
        report["max_heartbeat_age_s"] = max(s["heartbeat_age_s"] for s in samples)
        report["min_altitude_m"] = min(s["altitude_m"] for s in samples)
        report["max_altitude_m"] = max(s["altitude_m"] for s in samples)
        report["final_altitude_m"] = sum(s["altitude_m"] for s in tail)/len(tail)
        report["final_error_m"] = sum(s["error"] for s in tail)/len(tail)
        report["final_speed_mps"] = sum(s["speed"] for s in tail)/len(tail)
        report["max_ahead_of_target_m"] = max(0, max(s["north"]-s["target_n"] for s in samples))
        before_event = [s for s in samples if event_s - 0.5 <= s["t"] < event_s]
        report["speed_before_event_mps"] = sum(s["speed"] for s in before_event) / len(before_event)
        report["error_before_event_m"] = sum(s["error"] for s in before_event) / len(before_event)
        report["max_event_error_m"] = max(s["error"] for s in samples if s["t"] >= event_s - 0.5)
        if args.scenario in ("loss500", "disappear", "delayed", "source_restart"):
            if args.scenario == "delayed":
                loss_at = 5.0
            holds = [s["t"] for s in samples if s["mode"] == 5]
            report["hold_latency_s"] = min(holds)-loss_at if holds and loss_at else None
            report["passed"] = (mode == 5 and report["final_speed_mps"] < 0.5 and bool(holds)
                                and 0 <= report["hold_latency_s"] < 1.8
                                and report["speed_before_event_mps"] >= 0.8 * args.speed
                                and report["error_before_event_m"] < 2.5)
        elif args.scenario == "manual":
            report["passed"] = mode == 2
        elif args.scenario in ("process_crash", "link_loss"):
            report["passed"] = (mode == 23 and report["speed_before_event_mps"] > 1
                                and report["final_speed_mps"] < 0.5)
        else:
            report["passed"] = mode == 23 and report["final_error_m"] < 2.5
            report["passed"] = report["passed"] and all(s["mode"] == 23 for s in samples)
        if args.scenario in ("turn90", "uturn", "loss100"):
            report["passed"] = report["passed"] and report["max_event_error_m"] < 2.5
        if args.scenario in ("brake", "hard_brake"):
            response = [s["t"] - event_s for s in samples if s["t"] >= event_s
                        and s["speed"] < report["speed_before_event_mps"] - 0.5]
            report["brake_response_s"] = min(response) if response else None
            report["passed"] = (report["passed"] and report["final_speed_mps"] < 0.5
                                and report["max_ahead_of_target_m"] <= 2.0
                                and report["brake_response_s"] is not None
                                and report["brake_response_s"] <= 1.0)
        if args.scenario == "hard_brake":
            # A slow drone far behind cannot accidentally pass the braking test.
            report["passed"] = (report["passed"]
                                and report["speed_before_event_mps"] >= 0.9 * args.speed
                                and report["error_before_event_m"] < 2.5)
        # A landed/crashed simulator must never pass a stopping test.
        report["passed"] = (report["passed"] and armed and report["min_altitude_m"] >= 6.0
                            and report["max_altitude_m"] <= 9.0
                            and abs(report["final_altitude_m"] - 8.0) < 0.5)
        report["passed"] = (report["passed"] and report["max_position_age_s"] < 1.0
                            and report["max_heartbeat_age_s"] < 2.5)
        if args.scenario not in ("process_crash", "link_loss"):
            report["passed"] = report["passed"] and module.poll() is None
    except Exception as exc:
        report["error"] = str(exc)
    finally:
        for child in (module, simulator):
            if child is not None and child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=3)
        if proxy:
            proxy.close()
        if connection:
            connection.close()
        for handle in handles:
            handle.close()
        if args.scenario == "manual":
            manual_seen, commands_after_manual = False, []
            for logfile in (resultdir / "logs").glob("*.csv"):
                with logfile.open() as stream:
                    for row in csv.DictReader(stream):
                        manual_seen = manual_seen or row["state"] == "MANUAL"
                        if manual_seen and row["command"]:
                            commands_after_manual.append(row["command"])
            report["commands_after_manual"] = commands_after_manual
            report["passed"] = report["passed"] and manual_seen and not commands_after_manual
        if samples:
            with (resultdir / "trajectory.csv").open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(samples[0]))
                writer.writeheader()
                writer.writerows(samples)
        (resultdir / "result.json").write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
