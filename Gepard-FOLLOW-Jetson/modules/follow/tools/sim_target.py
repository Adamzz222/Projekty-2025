#!/usr/bin/env python3
"""Send synthetic ground-truth observations over local UDP; this is not Gazebo.

Coordinates use a small tangent-plane approximation solely for this generator.
No production geolocation, MAVLink commands, arming or flight-mode control live
here. Import ``state_at`` and ``sample_packet`` for deterministic SITL scenarios.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import ipaddress
import json
import math
from pathlib import Path
import socket
import sys
import time
import uuid


MODULE_ROOT = Path(__file__).resolve().parents[1]
if str(MODULE_ROOT) not in sys.path:
    sys.path.insert(0, str(MODULE_ROOT))

SCENARIOS = (
    "stationary", "constant", "brake", "accelerate", "hard_brake", "turn90", "uturn", "loss100",
    "loss500", "disappear", "delayed",
)
EVENT_START_S = 5.0
BRAKE_ACCELERATION_MPS2 = 3.0
RAMP_ACCELERATION_MPS2 = 2.0
HARD_BRAKE_ACCELERATION_MPS2 = 6.0
HARD_BRAKE_CRUISE_S = 8.0
TURN_RATE_RADPS = math.pi / 6.0
DELAY_S = 0.3
EARTH_RADIUS_M = 6_378_137.0


@dataclass(frozen=True)
class SimState:
    north_m: float
    east_m: float
    vn_mps: float
    ve_mps: float
    an_mps2: float
    ae_mps2: float
    heading_rad: float
    drop: bool = False


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    try:
        result = float(value)
    except (ValueError, OverflowError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


def hard_brake_event_s(speed: float) -> float:
    """Brake onset after a 2 m/s^2 ramp from rest and eight seconds cruising."""
    speed = _finite(speed, "speed")
    if speed < 0:
        raise ValueError("speed must be nonnegative")
    return speed / RAMP_ACCELERATION_MPS2 + HARD_BRAKE_CRUISE_S


def state_at(t: float, scenario: str, speed: float = 3.0) -> SimState:
    """Analytic N/E state, in metres and seconds, with loss marked by ``drop``.

    Motion begins northbound. At t=5, braking uses 3 m/s^2; turns use pi/6
    rad/s for 3 seconds (90 degrees) or 6 seconds (180 degrees). Position and
    velocity are continuous at transitions; acceleration is piecewise constant
    or analytic. ``accelerate`` starts from rest with a 2 m/s^2 ramp to speed.
    ``hard_brake`` uses the same ramp, cruises for eight seconds and then brakes
    at 6 m/s^2 to rest. Loss scenarios move while observations are dropped.
    """
    t = _finite(t, "t")
    speed = _finite(speed, "speed")
    if t < 0 or speed < 0:
        raise ValueError("t and speed must be nonnegative")
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown scenario: {scenario}")
    if scenario == "stationary":
        return SimState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    if scenario in ("accelerate", "hard_brake"):
        ramp_duration = speed / RAMP_ACCELERATION_MPS2
        if t < ramp_duration:
            return SimState(0.5 * RAMP_ACCELERATION_MPS2 * t * t, 0.0,
                            RAMP_ACCELERATION_MPS2 * t, 0.0,
                            RAMP_ACCELERATION_MPS2, 0.0, 0.0)
        ramp_distance = 0.5 * speed * ramp_duration
        brake_start = hard_brake_event_s(speed)
        if scenario == "accelerate" or t < brake_start:
            return SimState(ramp_distance + speed * (t - ramp_duration), 0.0,
                            speed, 0.0, 0.0, 0.0, 0.0)
        elapsed = t - brake_start
        stopping_time = speed / HARD_BRAKE_ACCELERATION_MPS2
        stopped = t >= brake_start + stopping_time
        tau = stopping_time if stopped else elapsed
        north = (ramp_distance + speed * HARD_BRAKE_CRUISE_S + speed * tau
                 - 0.5 * HARD_BRAKE_ACCELERATION_MPS2 * tau * tau)
        velocity = 0.0 if stopped else max(0.0, speed - HARD_BRAKE_ACCELERATION_MPS2 * tau)
        acceleration = 0.0 if stopped else -HARD_BRAKE_ACCELERATION_MPS2
        return SimState(north, 0.0, velocity, 0.0, acceleration, 0.0, 0.0)

    if scenario == "brake" and t >= EVENT_START_S:
        elapsed = t - EVENT_START_S
        stopping_time = speed / BRAKE_ACCELERATION_MPS2
        tau = min(elapsed, stopping_time)
        north = speed * EVENT_START_S + speed * tau - 0.5 * BRAKE_ACCELERATION_MPS2 * tau * tau
        velocity = max(0.0, speed - BRAKE_ACCELERATION_MPS2 * tau)
        acceleration = -BRAKE_ACCELERATION_MPS2 if elapsed < stopping_time else 0.0
        return SimState(north, 0.0, velocity, 0.0, acceleration, 0.0, 0.0)

    if scenario in ("turn90", "uturn") and t >= EVENT_START_S:
        total_angle = math.pi / 2.0 if scenario == "turn90" else math.pi
        turn_duration = total_angle / TURN_RATE_RADPS
        elapsed = t - EVENT_START_S
        theta = min(elapsed, turn_duration) * TURN_RATE_RADPS
        radius = speed / TURN_RATE_RADPS
        sin_theta, cos_theta = math.sin(theta), math.cos(theta)
        north = speed * EVENT_START_S + radius * sin_theta
        east = radius * (1.0 - cos_theta)
        vn, ve = speed * cos_theta, speed * sin_theta
        if elapsed < turn_duration:
            an = -speed * TURN_RATE_RADPS * sin_theta
            ae = speed * TURN_RATE_RADPS * cos_theta
        else:
            after_turn = elapsed - turn_duration
            north += vn * after_turn
            east += ve * after_turn
            an, ae = 0.0, 0.0
        return SimState(north, east, vn, ve, an, ae, theta)

    drop = (
        (scenario == "loss100" and EVENT_START_S <= t < EVENT_START_S + 0.1)
        or (scenario == "loss500" and EVENT_START_S <= t < EVENT_START_S + 0.5)
        or (scenario == "disappear" and t >= EVENT_START_S)
    )
    return SimState(speed * t, 0.0, speed, 0.0, 0.0, 0.0, 0.0, drop)


def sample_packet(
    state: SimState,
    *,
    session: str,
    seq: int,
    capture_mono_ns: int,
    target_id: str = "car-1",
    lat: float = 50.0,
    lon: float = 19.0,
    alt: float = 200.0,
) -> dict:
    """Build exact JSON-v1 data; callers suppress states with ``drop=True``.

    The supplied capture timestamp is copied unchanged. N/E displacement is
    approximated about the fixed origin; altitude is constant AMSL, Down=0.
    """
    lat, lon, alt = _finite(lat, "lat"), _finite(lon, "lon"), _finite(alt, "alt")
    if not -89.0 < lat < 89.0 or not -180.0 <= lon <= 180.0:
        raise ValueError("simulation origin must have abs(lat)<89 and lon in [-180,180]")
    for value, name in ((seq, "seq"), (capture_mono_ns, "capture_mono_ns")):
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(f"{name} must be a nonnegative integer")
    for value, name in ((session, "session"), (target_id, "target_id")):
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{name} must be a nonempty string")
    north = _finite(state.north_m, "north_m")
    east = _finite(state.east_m, "east_m")
    vn, ve = _finite(state.vn_mps, "vn_mps"), _finite(state.ve_mps, "ve_mps")
    an, ae = _finite(state.an_mps2, "an_mps2"), _finite(state.ae_mps2, "ae_mps2")
    heading = _finite(state.heading_rad, "heading_rad") % (2.0 * math.pi)
    target_lat = lat + math.degrees(north / EARTH_RADIUS_M)
    target_lon = lon + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(lat))))
    if not -90.0 <= target_lat <= 90.0:
        raise ValueError("synthetic trajectory left valid latitude bounds")
    target_lon = (target_lon + 180.0) % 360.0 - 180.0
    return {
        "schema_version": 1,
        "session": session,
        "seq": seq,
        "target_id": target_id,
        "capture_mono_ns": capture_mono_ns,
        "lat_deg": target_lat,
        "lon_deg": target_lon,
        "alt_msl_m": alt,
        "velocity_ned_mps": [vn, ve, 0.0],
        # The v1 field name is retained; acceleration values have units m/s^2.
        "acceleration_ned_mps": [an, ae, 0.0],
        "heading_rad": heading,
        "position_covariance_m2": [0.25, 0.25, 0.5],
    }


class PacketDelayQueue:
    """FIFO of real captured samples; popping never changes their timestamps."""

    def __init__(self, delay_s: float = DELAY_S):
        delay = _finite(delay_s, "delay_s")
        if delay < 0 or delay > 60:
            raise ValueError("delay_s must be between 0 and 60 seconds")
        self.delay_ns = int(delay * 1_000_000_000)
        self._packets = deque()

    @property
    def next_due_ns(self):
        return self._packets[0][0] if self._packets else None

    def push(self, packet: dict) -> None:
        capture = packet["capture_mono_ns"]
        due = capture + self.delay_ns
        if self._packets and due < self._packets[-1][0]:
            raise ValueError("delay queue capture timestamps must not regress")
        self._packets.append((due, packet))

    def pop_due(self, now_ns: int) -> list:
        result = []
        while self._packets and self._packets[0][0] <= now_ns:
            result.append(self._packets.popleft()[1])
        return result


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, default="constant")
    parser.add_argument("--lat", type=float, default=50.0)
    parser.add_argument("--lon", type=float, default=19.0)
    parser.add_argument("--alt", type=float, default=200.0, help="origin altitude AMSL in metres")
    parser.add_argument("--speed", type=float, default=3.0)
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--hz", type=float, default=20.0)
    parser.add_argument("--port", type=int, default=15151)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--target-id", default="car-1")
    args = parser.parse_args(argv)
    try:
        address = ipaddress.ip_address(args.host)
        if address.version != 4 or not address.is_loopback:
            raise ValueError("--host must be an IPv4 loopback address")
        if not 1 <= args.port <= 65535:
            raise ValueError("--port must be between 1 and 65535")
        duration, hz = _finite(args.duration, "duration"), _finite(args.hz, "hz")
        if duration <= 0 or not 0 < hz <= 1000:
            raise ValueError("duration must be positive and hz in (0,1000]")
        initial = state_at(0.0, args.scenario, args.speed)
        sample_packet(initial, session="validation", seq=0, capture_mono_ns=0,
                      target_id=args.target_id, lat=args.lat, lon=args.lon, alt=args.alt)
    except ValueError as exc:
        parser.error(str(exc))

    session = str(uuid.uuid4())
    delay = PacketDelayQueue(DELAY_S if args.scenario == "delayed" else 0.0)
    period_ns = round(1_000_000_000 / hz)
    start_ns = time.monotonic_ns()
    end_ns = start_ns + int(duration * 1_000_000_000)
    next_tick_ns, seq, sent = start_ns, 0, 0
    print(f"Synthetic scenario={args.scenario} session={session} target={args.target_id} "
          f"UDP={args.host}:{args.port}; not Gazebo", flush=True)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            while True:
                now_ns = time.monotonic_ns()
                if now_ns >= next_tick_ns and now_ns < end_ns:
                    state = state_at((now_ns - start_ns) / 1_000_000_000, args.scenario, args.speed)
                    if not state.drop:
                        delay.push(sample_packet(
                            state, session=session, seq=seq, capture_mono_ns=now_ns,
                            target_id=args.target_id, lat=args.lat, lon=args.lon, alt=args.alt))
                    # Preserve tick sequence gaps if scheduler stalls; never backfill
                    # an old observation with a current timestamp.
                    ticks = max(1, (now_ns - next_tick_ns) // period_ns + 1)
                    seq += ticks
                    next_tick_ns += ticks * period_ns
                for packet in delay.pop_due(now_ns):
                    payload = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode("utf-8")
                    sock.sendto(payload, (args.host, args.port))
                    sent += 1
                if now_ns >= end_ns and delay.next_due_ns is None:
                    break
                wake_ns = min(next_tick_ns, end_ns) if now_ns < end_ns else delay.next_due_ns
                if delay.next_due_ns is not None:
                    wake_ns = min(wake_ns, delay.next_due_ns)
                time.sleep(min(0.1, max(0.0, (wake_ns - time.monotonic_ns()) / 1_000_000_000)))
    except KeyboardInterrupt:
        pass
    print(f"Sent {sent} observations from {seq} capture ticks", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
