import argparse
import csv
from dataclasses import asdict, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import signal
import time

from .config import load_config
from .geofence import WorkAreaGuard
from .safety import Supervisor
from .target import TargetBuffer
from .udp_source import UdpSource


def fresh(stamp, now, limit):
    return stamp is not None and 0 <= now - stamp <= limit * 1e9


class Journal:
    def __init__(self, directory):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        run = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        self.path = directory / f"follow_{run}.csv"
        self.file = self.path.open("x", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, fieldnames=[
            "monotonic_ns", "state", "reason", "target_id", "session", "seq",
            "capture_mono_ns", "age_s", "target_lat_deg", "target_lon_deg", "target_alt_msl_m",
            "target_velocity_ned_mps", "target_acceleration_ned_mps", "target_heading_rad",
            "drone_position", "fc_mode", "armed", "parameters_ok", "command", "rejected_packets",
            "work_area",
        ])
        self.writer.writeheader()

    def write(self, now, decision, target, status, params_ok, command, rejected, area=None):
        row = dict(monotonic_ns=now, state=decision.state, reason=decision.reason,
                   parameters_ok=params_ok, command=command, rejected_packets=rejected,
                   fc_mode=getattr(status, "mode", None), armed=getattr(status, "armed", False))
        if target:
            row.update(target_id=target.target_id, session=target.session, seq=target.seq,
                       capture_mono_ns=target.capture_mono_ns, age_s=(now-target.capture_mono_ns)/1e9,
                       target_lat_deg=target.lat_deg, target_lon_deg=target.lon_deg,
                       target_alt_msl_m=target.alt_msl_m,
                       target_velocity_ned_mps=json.dumps(target.velocity_ned_mps),
                       target_acceleration_ned_mps=json.dumps(target.acceleration_ned_mps),
                       target_heading_rad=target.heading_rad)
        pos = getattr(status, "position", None)
        if pos:
            row["drone_position"] = json.dumps(asdict(pos))
        if area is not None:
            row["work_area"] = json.dumps(asdict(area))
        self.writer.writerow(row)
        self.file.flush()

    def close(self):
        self.file.close()


def run(cfg, dry_run=False, duration=None):
    buffer = TargetBuffer(cfg.target_id, cfg.max_age_s, cfg.max_future_skew_s,
                          cfg.max_speed_mps, cfg.max_acceleration_mps2)
    source = UdpSource(cfg.bind_host, cfg.bind_port, buffer)
    supervisor = Supervisor()
    area_guard = WorkAreaGuard(cfg.work_area)
    journal = None
    link = None
    running = True
    def stop_signal(*_):
        nonlocal running
        running = False
    old_signals = {s: signal.signal(s, stop_signal) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        journal = Journal(cfg.log_dir)
        if not dry_run:
            from .mavlink_link import MavlinkLink
            link = MavlinkLink(cfg.endpoint, cfg.baud, cfg.source_system,
                               cfg.source_component, cfg.fc_system, cfg.fc_component)
            link.require_parameters(cfg.expected_params)
            link.connect()
        print(f"Target input {cfg.bind_host}:{cfg.bind_port}; CSV {journal.path}", flush=True)
        started = time.monotonic()
        next_publish = next_params = next_hold = next_log = 0.0
        state = None
        while running and (duration is None or time.monotonic() - started < duration):
            now_ns = time.monotonic_ns()
            source.poll(now_ns)
            # Sampling/decoding takes time: validate against the current clock
            # after draining input, while preserving the capture timestamp.
            now_ns = time.monotonic_ns()
            now = now_ns / 1e9
            target = buffer.latest(now_ns)
            status = link.poll(now_ns) if link else None
            if link:
                link.heartbeat(now_ns)
                heartbeat_ok = link.heartbeat_fresh(now_ns, cfg.heartbeat_timeout_s)
                if heartbeat_ok and now >= next_params:
                    # A UDP listener only knows its router peer after receiving.
                    link.request_status()
                    link.request_parameters()
                    next_params = now + 5.0
                params_ok = link.parameters_match(now_ns=now_ns, max_age_s=15.0)
                telemetry_ok = fresh(status.position_ns, now_ns, cfg.telemetry_timeout_s)
            else:
                params_ok = heartbeat_ok = telemetry_ok = True
            # Heading-relative offsets need a measured/estimated target heading.
            target_ok = target is not None and (cfg.expected_params["FOLL_OFS_TYPE"] == 0 or target.heading_rad is not None)
            area = None
            if cfg.work_area.enabled and telemetry_ok:
                age = (now_ns - status.position_ns) / 1e9 if status else 0.0
                area = area_guard.evaluate(getattr(status, "position", None), target,
                                           cfg.expected_params, position_age_s=age)
                if not area.allowed:
                    # Catch the first FOLLOW heartbeat after READY, before
                    # step() acquires ownership on that very control tick.
                    entering_owned_follow = (supervisor.ever_ready and status is not None
                                             and status.mode == 23 and status.armed and heartbeat_ok)
                    if supervisor.owned_follow or entering_owned_follow:
                        supervisor.stop(area.reason)
                    target_ok = False
            decision = supervisor.step(target_ok=target_ok, heartbeat_ok=heartbeat_ok,
                telemetry_ok=telemetry_ok, parameters_ok=params_ok,
                mode=status.mode if status else None, armed=status.armed if status else False)
            if (area is not None and not area.allowed and decision.state == "WAITING"
                    and heartbeat_ok and telemetry_ok and params_ok):
                decision = replace(decision, reason=area.reason)
            command = ""
            if decision.request_hold and link and now >= next_hold:
                if link.request_hold(now_ns, cfg.heartbeat_timeout_s):
                    command = "REQUEST_LOITER"
                next_hold = now + cfg.hold_retry_s
            elif decision.publish and now >= next_publish:
                if target.capture_mono_ns > now_ns:
                    # A tolerated tiny clock lead is pending, not publishable.
                    # Keep its real timestamp and retry on the next control tick.
                    command = "WAIT_CAPTURE_TIME"
                elif dry_run:
                    command = "DRY_RUN_TARGET"
                elif link.send_target(target, now_ns):
                    command = "FOLLOW_TARGET"
                else:
                    supervisor.stop(f"transport refused target: {link.last_rejection}")
                    decision = supervisor.step(target_ok=False, heartbeat_ok=heartbeat_ok,
                        telemetry_ok=telemetry_ok, parameters_ok=params_ok,
                        mode=status.mode, armed=status.armed)
                    command = "TARGET_REFUSED"
                if command != "WAIT_CAPTURE_TIME":
                    next_publish = now + 1.0 / cfg.publish_hz
            if decision.state != state:
                print(f"{decision.state}: {decision.reason}", flush=True)
                state = decision.state
            if now >= next_log or command:
                journal.write(now_ns, decision, target, status, params_ok, command, source.rejected, area)
                next_log = now + 1.0 / cfg.publish_hz
            if not supervisor.ever_ready and now-started >= cfg.startup_timeout_s:
                raise RuntimeError(f"Startup timed out: {decision.reason}; packet error: {source.last_error}")
            time.sleep(1.0 / cfg.control_hz)
        return 0
    finally:
        # A bounded request, observed mode is the evidence of hold; ACK alone is not.
        if link and supervisor.owned_follow and not supervisor.pilot_takeover:
            deadline = time.monotonic() + cfg.heartbeat_timeout_s
            while time.monotonic() < deadline:
                try:
                    now_ns = time.monotonic_ns()
                    status = link.poll(now_ns)
                    if not link.heartbeat_fresh(now_ns, cfg.heartbeat_timeout_s) or status.mode != 23 or not status.armed:
                        break
                    link.request_hold(now_ns, cfg.heartbeat_timeout_s)
                    time.sleep(cfg.hold_retry_s)
                except Exception:
                    break
        if link:
            link.close()
        source.close()
        if journal:
            journal.close()
        for signum, handler in old_signals.items():
            signal.signal(signum, handler)


def main(argv=None):
    p = argparse.ArgumentParser(description="Gepard optional standalone FOLLOW module")
    p.add_argument("--config", required=True)
    p.add_argument("--check", action="store_true", help="validate config only, no sockets")
    p.add_argument("--dry-run", action="store_true", help="receive/log local targets, never connect to FC")
    p.add_argument("--duration", type=float, help="optional runtime in seconds")
    args = p.parse_args(argv)
    try:
        cfg = load_config(args.config)
        if args.check:
            print(json.dumps(asdict(cfg), indent=2))
            return 0
        if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
            raise ValueError("duration must be finite and positive")
        return run(cfg, args.dry_run, args.duration)
    except (OSError, ValueError, RuntimeError, ImportError) as exc:
        print(f"FOLLOW stopped: {exc}", flush=True)
        return 1
