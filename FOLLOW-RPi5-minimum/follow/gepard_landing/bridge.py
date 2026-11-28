"""Companion bridge from camera observations to LANDING_TARGET.

The vector starts at the CAMERA optical centre and uses body forward/right/down
axes. Camera translation is configured on the FC with PLND_CAM_POS_*. It must
not be added here. The default passive profile never changes flight mode. An
explicitly enabled RTL policy can
request LAND after acquisition and BRAKE after loss; it never arms or writes
parameters. ArduPilot still owns the landing controller and mode acceptance.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
import json
import math
import os
from pathlib import Path
import signal
import socket
import time
import tomllib
from typing import Mapping

from gepard_follow.mavlink_link import MavlinkLink
from gepard_landing.rtl_policy import BRAKE, LAND, RtlLandingPolicy, RtlPolicyConfig
from gepard_landing.terminal import CenteringLandingPolicy, TerminalConfig


DEFAULT_PARAMETERS = {
    "PLND_ENABLED": 1.0, "PLND_TYPE": 1.0, "PLND_EST_TYPE": 1.0,
    "PLND_OPTIONS": 1.0, "PLND_STRICT": 2.0, "PLND_YAW_ALIGN": 0.0,
    "PLND_CAM_POS_X": 0.2, "PLND_CAM_POS_Y": 0.0, "PLND_CAM_POS_Z": 0.15,
    # ArduPilot lands lens-to-target by default. These centimetre offsets put
    # the vehicle centre on the marker for the camera translation above.
    "PLND_LAND_OFS_X": 20.0, "PLND_LAND_OFS_Y": 0.0,
    "PLND_XY_DIST_MAX": 0.5, "PLND_ALT_MIN": 0.0, "PLND_ALT_MAX": 0.0,
    "PLND_RET_MAX": 0.0, "PLND_TIMEOUT": 0.5, "PLND_LAG": 0.1,
}


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    try:
        result = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _integer(value, name, low=0, high=2**64 - 1):
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ValueError(f"{name} must be an integer in {low}..{high}")
    return value


def _identifier(value, name):
    if not isinstance(value, str) or not value.strip() or len(value) > 128:
        raise ValueError(f"{name} must be a nonempty identifier of at most 128 characters")
    return value


@dataclass(frozen=True)
class LandingMeasurement:
    session: str
    seq: int
    target_id: str
    capture_mono_ns: int
    received_mono_ns: int
    position_body_m: tuple[float, float, float]
    reprojection_error_px: float
    image_bounds_norm: tuple[float, float, float, float] | None = None
    # Sensor exposure clock for physical derivatives; host monotonic capture
    # above remains the only clock used for transport freshness and watchdogs.
    sample_time_ns: int | None = None

    @property
    def distance_m(self):
        return math.hypot(*self.position_body_m)


class LandingBuffer:
    """One same-host observation, with session lock and exposure replay guards."""

    def __init__(self, target_id="landing-pad", max_age_s=0.25,
                 max_distance_m=80.0, max_reprojection_error_px=2.5):
        self.target_id = _identifier(target_id, "target_id")
        self.max_age_s = _number(max_age_s, "max_age_s")
        self.max_distance_m = _number(max_distance_m, "max_distance_m")
        self.max_reprojection_error_px = _number(max_reprojection_error_px, "max_reprojection_error_px")
        if not 0 < self.max_age_s <= 0.25:
            raise ValueError("max_age_s must be in (0, 0.25]")
        if not 0 < self.max_distance_m <= 1000 or not 0 < self.max_reprojection_error_px <= 10:
            raise ValueError("invalid range or reprojection limit")
        self.latest_measurement = None

    def accept(self, packet: Mapping, now_ns: int):
        now_ns = _integer(now_ns, "now_ns")
        if not isinstance(packet, Mapping):
            raise ValueError("landing observation must be an object")
        if _integer(packet.get("schema_version"), "schema_version") != 1:
            raise ValueError("unsupported landing schema_version")
        if packet.get("frame") != "BODY_FRD":
            raise ValueError("landing vector must use BODY_FRD")
        session = _identifier(packet.get("session"), "session")
        target_id = _identifier(packet.get("target_id"), "target_id")
        if target_id != self.target_id:
            raise ValueError("wrong landing target_id")
        seq = _integer(packet.get("seq"), "seq")
        capture = _integer(packet.get("capture_mono_ns"), "capture_mono_ns")
        if not 0 <= now_ns - capture <= int(self.max_age_s * 1e9):
            raise ValueError("observation is expired or capture time is in the future")
        previous = self.latest_measurement
        sample_time = packet.get("sample_time_ns")
        if sample_time is not None:
            sample_time = _integer(sample_time, "sample_time_ns")
        if previous is not None:
            if session != previous.session:
                raise ValueError("source session is locked; restart bridge for a new session")
            if seq <= previous.seq or capture <= previous.capture_mono_ns:
                raise ValueError("sequence and capture time must strictly increase")
            if now_ns < previous.received_mono_ns:
                raise ValueError("receiver monotonic clock regressed")
            if (sample_time is None) != (previous.sample_time_ns is None):
                raise ValueError("sensor clock presence must remain constant within a session")
            if sample_time is not None and sample_time <= previous.sample_time_ns:
                raise ValueError("sensor exposure clock must strictly increase")
        values = packet.get("position_body_m")
        if not isinstance(values, (list, tuple)) or len(values) != 3:
            raise ValueError("position_body_m needs three coordinates")
        vector = tuple(_number(v, "position_body_m") for v in values)
        if vector[2] <= 0 or not 0 < math.hypot(*vector) <= self.max_distance_m:
            raise ValueError("target must be below the camera and within the range limit")
        reprojection = _number(packet.get("reprojection_error_px"), "reprojection_error_px")
        if not 0 <= reprojection <= self.max_reprojection_error_px:
            raise ValueError("reprojection error exceeds the configured limit")
        bounds = packet.get("image_bounds_norm")
        if bounds is not None:
            if not isinstance(bounds, (list, tuple)) or len(bounds) != 4:
                raise ValueError("image_bounds_norm needs xmin, ymin, xmax, ymax")
            bounds = tuple(_number(value, "image_bounds_norm") for value in bounds)
            left, top, right, bottom = bounds
            if not (0 <= left < right <= 1 and 0 <= top < bottom <= 1):
                raise ValueError("image_bounds_norm must be ordered nonempty bounds inside [0, 1]")
        measurement = LandingMeasurement(session, seq, target_id, capture, now_ns, vector, reprojection, bounds, sample_time)
        self.latest_measurement = measurement
        return measurement

    def latest(self, now_ns):
        now_ns = _integer(now_ns, "now_ns")
        value = self.latest_measurement
        if value is None or now_ns < value.received_mono_ns:
            return None
        return value if 0 <= now_ns - value.capture_mono_ns <= int(self.max_age_s * 1e9) else None


def validate_parameters(expected, *, rtl_policy_enabled=False, terminal_enabled=False):
    if not isinstance(expected, Mapping) or set(DEFAULT_PARAMETERS) - expected.keys():
        raise ValueError("all landing expected_parameters must be configured explicitly")
    values = {}
    for name, value in expected.items():
        extra = terminal_enabled and name in ("LAND_SPD_MS", "GUID_TIMEOUT", "PSC_ANGLE_MAX")
        if not isinstance(name, str) or not (name.startswith("PLND_") or extra) or not name.isascii() or len(name) > 16:
            raise ValueError("only PLND_* parameter names up to 16 ASCII characters are supported")
        values[name] = _number(value, name)
    for name, required in (("PLND_ENABLED", 1), ("PLND_TYPE", 1), ("PLND_EST_TYPE", 1),
                           ("PLND_STRICT", 0 if rtl_policy_enabled else 2), ("PLND_YAW_ALIGN", 0)):
        if values[name] != required:
            raise ValueError(f"{name} must be {required} for this bridge")
    options = 5 if terminal_enabled else 1
    if values["PLND_OPTIONS"] != options:
        raise ValueError(f"PLND_OPTIONS must be {options} for this landing profile")
    if terminal_enabled:
        if not rtl_policy_enabled:
            raise ValueError("terminal control requires the RTL supervisor")
        if values.get("LAND_SPD_MS") != .4 or values.get("GUID_TIMEOUT") != .5:
            raise ValueError("terminal control requires LAND_SPD_MS=0.4 and GUID_TIMEOUT=0.5")
        if values.get("PSC_ANGLE_MAX") != 12:
            raise ValueError("terminal control requires PSC_ANGLE_MAX=12 for bounded position-control lean")
        if values["PLND_CAM_POS_X"] != 0 or values["PLND_CAM_POS_Y"] != 0:
            raise ValueError("centered landing requires the camera below the vehicle centre")
    if values["PLND_ALT_MIN"] != 0 or values["PLND_ALT_MAX"] != 0:
        raise ValueError("PLND_ALT_MIN/MAX must be 0: this bridge does not verify a rangefinder")
    if not 0 < values["PLND_XY_DIST_MAX"] <= 1 or not 0 <= values["PLND_TIMEOUT"] <= 1:
        raise ValueError("invalid strict landing descent or loss gate")
    if values["PLND_RET_MAX"] != 0:
        raise ValueError("PLND_RET_MAX must be 0: hover on loss rather than return to a moving pad's old position")
    if not 0.02 <= values["PLND_LAG"] <= 0.25:
        raise ValueError("PLND_LAG must be 0.02..0.25 seconds")
    for axis in "XYZ":
        if abs(values[f"PLND_CAM_POS_{axis}"]) > 5:
            raise ValueError("camera translation must be within 5 metres of the vehicle origin")
    for axis in "XY":
        if not math.isclose(values[f"PLND_LAND_OFS_{axis}"], 100 * values[f"PLND_CAM_POS_{axis}"], abs_tol=1e-6):
            raise ValueError("landing offsets in centimetres must match camera translation for centre touchdown")
        if abs(values[f"PLND_LAND_OFS_{axis}"]) > 20:
            raise ValueError("PLND_LAND_OFS exceeds the documented +/-20 cm range")
    if "PLND_ORIENT" in values and values["PLND_ORIENT"] != 25:
        raise ValueError("BODY_FRD is already rotated; PLND_ORIENT must retain downward orientation 25")
    return values


@dataclass(frozen=True)
class LandingConfig:
    endpoint: str = "udpin:127.0.0.1:14600"
    baud: int = 115200
    source_system: int = 43
    source_component: int = 191
    fc_system: int = 1
    fc_component: int = 1
    bind_host: str = "127.0.0.1"
    bind_port: int = 14601
    target_id: str = "landing-pad"
    max_age_s: float = 0.25
    max_distance_m: float = 80.0
    max_reprojection_error_px: float = 2.5
    heartbeat_timeout_s: float = 2.5
    parameter_max_age_s: float = 15.0
    poll_hz: float = 100.0
    startup_timeout_s: float = 30.0
    log_dir: str = "logs/landing"
    expected_parameters: dict = field(default_factory=lambda: dict(DEFAULT_PARAMETERS))
    rtl_policy: RtlPolicyConfig = field(default_factory=RtlPolicyConfig)
    terminal: TerminalConfig = field(default_factory=TerminalConfig)

    def __post_init__(self):
        if not isinstance(self.endpoint, str) or not self.endpoint:
            raise ValueError("endpoint must be a nonempty string")
        _integer(self.baud, "baud", 1, 4_000_000)
        for name in ("source_system", "source_component", "fc_system", "fc_component"):
            _integer(getattr(self, name), name, 1, 255)
        if self.source_system == self.fc_system:
            raise ValueError("source system must differ from the FC system")
        if self.bind_host != "127.0.0.1":
            raise ValueError("camera IPC must bind the trusted local host 127.0.0.1")
        _integer(self.bind_port, "bind_port", 1, 65535)
        LandingBuffer(self.target_id, self.max_age_s, self.max_distance_m, self.max_reprojection_error_px)
        for name, low, high in (("heartbeat_timeout_s", 0.1, 2.5), ("parameter_max_age_s", 5.0, 30.0),
                                ("poll_hz", 10.0, 500.0), ("startup_timeout_s", 1.0, 300.0)):
            if not low <= _number(getattr(self, name), name) <= high:
                raise ValueError(f"{name} must be {low}..{high}")
        _identifier(self.log_dir, "log_dir")
        if not isinstance(self.rtl_policy, RtlPolicyConfig):
            raise ValueError("rtl_policy must be a RtlPolicyConfig")
        if not isinstance(self.terminal, TerminalConfig):
            raise ValueError("terminal must be a TerminalConfig")
        object.__setattr__(self, "expected_parameters", validate_parameters(
            self.expected_parameters, rtl_policy_enabled=self.rtl_policy.enabled,
            terminal_enabled=self.terminal.enabled))


def load_config(path):
    with Path(path).open("rb") as stream:
        data = tomllib.load(stream)
    if set(data) - {"bridge", "expected_parameters", "rtl_policy", "terminal"}:
        raise ValueError("unknown landing config section")
    bridge = data.get("bridge", {})
    if not isinstance(bridge, dict) or {"expected_parameters", "rtl_policy", "terminal"} & bridge.keys():
        raise ValueError("invalid bridge section")
    try:
        return LandingConfig(**bridge, expected_parameters=data.get("expected_parameters", {}),
                             rtl_policy=RtlPolicyConfig(**data.get("rtl_policy", {})),
                             terminal=TerminalConfig(**data.get("terminal", {})))
    except TypeError as exc:
        raise ValueError(f"unknown landing config setting: {exc}") from exc


class LandingPublisher:
    """Read-only FC verification and exactly-once publication of fresh exposures."""

    def __init__(self, config: LandingConfig, transport=None):
        self.config = config
        self.transport = transport if transport is not None else MavlinkLink(
            config.endpoint, config.baud, config.source_system, config.source_component,
            config.fc_system, config.fc_component)
        self._sent = None
        self.published = 0
        self.last_rejection = None
        self._velocity_sent_ns = None

    def connect(self):
        # Extended x/y/z and position_valid exist only on MAVLink 2. This bridge
        # runs in its own process, so choosing this dialect has no shared client.
        os.environ["MAVLINK20"] = "1"
        from pymavlink import mavutil
        mavutil.set_dialect("ardupilotmega")
        self.transport.connect()
        if getattr(self.transport._connection, "WIRE_PROTOCOL_VERSION", None) != "2.0":
            self.transport.close()
            raise RuntimeError("LANDING_TARGET positional fields require MAVLink 2")
        self._sent = None
        return self

    def request_inputs(self, now_ns):
        """Refresh telemetry and parameters only after learning the bidirectional route."""
        if not self.transport.heartbeat_fresh(now_ns, self.config.heartbeat_timeout_s):
            return False
        if self.config.terminal.enabled:
            self.transport.request_landing_status()
        self.transport.request_parameters(self.config.expected_parameters)
        return True

    def parameters_match(self, now_ns):
        for name, expected in self.config.expected_parameters.items():
            value = self.transport.parameters.get(name)
            stamp = self.transport.parameter_received_ns.get(name)
            if value is None or not math.isclose(value, expected, rel_tol=1e-6, abs_tol=1e-5):
                return False
            if stamp is None or not 0 <= now_ns - stamp <= self.config.parameter_max_age_s * 1e9:
                return False
        return True

    def ready(self, now_ns):
        if not self.transport.heartbeat_fresh(now_ns, self.config.heartbeat_timeout_s):
            self.last_rejection = "FC heartbeat missing, stale, incompatible or receive queue not drained"
            return False
        if not self.parameters_match(now_ns):
            self.last_rejection = "landing parameters missing, mismatched or stale"
            return False
        self.last_rejection = None
        return True

    def publish(self, observation: LandingMeasurement, now_ns):
        if not self.ready(now_ns):
            return False
        try:
            # Revalidate the immutable boundary object even when called without
            # UDP input; an integration cannot bypass geometry/freshness gates.
            buffer = LandingBuffer(self.config.target_id, self.config.max_age_s,
                                   self.config.max_distance_m, self.config.max_reprojection_error_px)
            buffer.accept({"schema_version": 1, "frame": "BODY_FRD", **asdict(observation)}, now_ns)
            if now_ns < observation.received_mono_ns:
                raise ValueError("observation receive clock is in the future")
            if self._sent is not None:
                session, seq, capture = self._sent
                if observation.session != session or observation.seq <= seq or observation.capture_mono_ns <= capture:
                    raise ValueError("source switch, replay or already published exposure")
        except (ValueError, TypeError, AttributeError) as exc:
            self.last_rejection = str(exc)
            return False
        x, y, z = observation.position_body_m
        # BODY_FRD=12; VISION_FIDUCIAL=2. Quaternion is unused in Copter precision
        # landing; zeros indicate unavailable orientation, not measured yaw.
        # AP's GCS layer jitter-corrects time_usec into its local clock before
        # passing the timestamp to PrecLand. Preserve the exposure timestamp;
        # never retransmit an old frame as a new observation.
        self.transport._mav().landing_target_send(
            observation.capture_mono_ns // 1000, 0, 12,
            math.atan2(y, z), math.atan2(-x, z), observation.distance_m,
            0.0, 0.0, x, y, z, (0.0, 0.0, 0.0, 0.0), 2, 1)
        self._sent = (observation.session, observation.seq, observation.capture_mono_ns)
        self.published += 1
        self.last_rejection = None
        return True

    def request_policy_mode(self, request, now_ns):
        """Recheck queued pilot changes and request only the opt-in policy modes.

        A successful send says nothing about FC acceptance. The policy waits for
        a later heartbeat. BRAKE after loss does not depend on parameter replies.
        """
        allowed_modes = (4, LAND, BRAKE) if self.config.terminal.enabled else (LAND, BRAKE)
        if not self.config.rtl_policy.enabled or request.mode not in allowed_modes:
            self.last_rejection = "mode request requires the explicit RTL policy"
            return False
        permitted = {6} if request.mode == LAND else {6, LAND}
        if self.config.terminal.enabled:
            permitted = {6, 4} if request.mode == LAND else ({LAND} if request.mode == 4 else {6, LAND, 4})
        if not request.allowed_from or not set(request.allowed_from) <= permitted:
            self.last_rejection = "mode request has an invalid predecessor"
            return False
        self.transport.poll(now_ns)
        if (not self.transport.heartbeat_fresh(now_ns, self.config.heartbeat_timeout_s)
                or not self.transport.status.armed
                or self.transport.status.mode not in request.allowed_from):
            self.last_rejection = "mode request withheld: fresh armed FC no longer in expected mode"
            return False
        if request.mode != BRAKE and not self.parameters_match(now_ns):
            self.last_rejection = "LAND request withheld: parameters not verified"
            return False
        # MAV_CMD_DO_SET_MODE=176, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED=1.
        self.transport._mav().command_long_send(
            self.config.fc_system, self.config.fc_component, 176, 0,
            1, request.mode, 0, 0, 0, 0, 0)
        self.last_rejection = None
        return True

    def send_velocity(self, velocity_ned_mps, now_ns):
        """Bounded opt-in terminal setpoints; recheck operator ownership at send."""
        if not self.config.terminal.enabled or not self.config.rtl_policy.enabled:
            self.last_rejection = "terminal velocity control is disabled"
            return False
        try:
            if not isinstance(velocity_ned_mps, (tuple, list)) or len(velocity_ned_mps) != 3:
                raise ValueError("velocity requires three components")
            vx, vy, vz = (_number(v, "velocity") for v in velocity_ned_mps)
            if math.hypot(vx, vy) > 1.5 + 1e-9 or abs(vz) > .4 + 1e-9:
                raise ValueError("terminal velocity exceeds its hard limit")
        except (ValueError, TypeError) as exc:
            self.last_rejection = str(exc)
            return False
        self.transport.poll(now_ns)
        status = self.transport.status
        fresh = lambda t, age: t is not None and 0 <= now_ns-t <= age*1e9
        if (not self.ready(now_ns) or not status.armed or status.mode != 4
                or status.attitude is None or status.position is None
                or type(status.attitude_boot_ms) is not int or not 0 <= status.attitude_boot_ms <= 0xffffffff
                or status.landed_state not in (1, 2, 3, 4)
                or not fresh(status.attitude_ns, .25) or not fresh(status.position_ns, .25)
                or not fresh(status.landed_state_ns, .5)):
            self.last_rejection = "terminal setpoint withheld: FC state not fresh, armed GUIDED"
            return False
        if self._velocity_sent_ns is not None and 0 <= now_ns-self._velocity_sent_ns < 50_000_000:
            return False
        # LOCAL_NED=1, velocity-only mask=3527: ignore position, acceleration, yaw.
        self.transport._mav().set_position_target_local_ned_send(
            (now_ns//1_000_000) & 0xffffffff, self.config.fc_system, self.config.fc_component,
            1, 3527, 0, 0, 0, vx, vy, vz, 0, 0, 0, 0, 0)
        self._velocity_sent_ns = now_ns
        self.last_rejection = None
        return True


def _unique_json(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def _invalid_constant(value):
    raise ValueError(f"invalid JSON numeric constant: {value}")


class LandingUdpSource:
    def __init__(self, config, buffer):
        self.buffer = buffer
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind((config.bind_host, config.bind_port))
            self.socket.setblocking(False)
        except Exception:
            self.socket.close()
            raise
        self.accepted = self.rejected = 0
        self.last_error = None
        self.drained = True

    def poll(self, now_ns, max_packets=100):
        _integer(max_packets, "max_packets", 1, 1000)
        self.drained = False
        for _ in range(max_packets):
            try:
                payload, sender = self.socket.recvfrom(8193)
            except BlockingIOError:
                self.drained = True
                break
            try:
                if sender[0] != "127.0.0.1" or len(payload) > 8192:
                    raise ValueError("landing UDP source must be local and packet at most 8192 bytes")
                packet = json.loads(payload, object_pairs_hook=_unique_json, parse_constant=_invalid_constant)
                self.buffer.accept(packet, now_ns)
                self.accepted += 1
                self.last_error = None
            except (ValueError, UnicodeError, TypeError) as exc:
                self.rejected += 1
                self.last_error = str(exc)

    def close(self):
        self.socket.close()


def run(config, dry_run=False, duration=None):
    buffer = LandingBuffer(config.target_id, config.max_age_s, config.max_distance_m,
                           config.max_reprojection_error_px)
    source = LandingUdpSource(config, buffer)
    publisher = None
    policy = (CenteringLandingPolicy(config.rtl_policy, config.terminal,
              camera_offset_body_m=tuple(config.expected_parameters[f"PLND_CAM_POS_{axis}"] for axis in "XYZ"))
              if config.terminal.enabled else RtlLandingPolicy(config.rtl_policy))
    journal = None
    running = True

    def stop(*_):
        nonlocal running
        running = False

    old_signals = {}
    try:
        old_signals = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
        directory = Path(config.log_dir)
        directory.mkdir(parents=True, exist_ok=True)
        journal_path = directory / f"landing_{time.time_ns()}.jsonl"
        journal = journal_path.open("x", encoding="utf-8")
        if not dry_run:
            publisher = LandingPublisher(config).connect()
        print(f"Landing input {config.bind_host}:{config.bind_port}; journal {journal_path}", flush=True)
        started = time.monotonic()
        next_parameters = next_log = 0.0
        state = None
        ever_ready = False
        dry_last = None
        while running and (duration is None or time.monotonic() - started < duration):
            source.poll(time.monotonic_ns())
            now_ns = time.monotonic_ns()
            now = now_ns / 1e9
            target = buffer.latest(now_ns) if source.drained else None
            fc_ready = dry_run
            if publisher:
                publisher.transport.poll(now_ns)
                publisher.transport.heartbeat(now_ns)
                if now >= next_parameters and publisher.request_inputs(now_ns):
                    next_parameters = now + 5.0
                fc_ready = publisher.ready(now_ns)
            # Startup means verified FC readiness, not first sight of a marker.
            # The never-seen branch may run through an entire normal RTL landing.
            ever_ready = ever_ready or fc_ready
            command = None
            mode_command = None
            velocity_command = None
            published_capture_ns = None
            request = None
            if publisher and config.rtl_policy.enabled:
                status = publisher.transport.status
                # Observe loss and pilot takeover before considering another
                # publication. A returning frame must not erase a timed-out gap.
                request = policy.update(now_ns,
                    fc_fresh=publisher.transport.heartbeat_fresh(now_ns, config.heartbeat_timeout_s),
                    heartbeat_ns=status.heartbeat_ns, armed=status.armed, mode=status.mode,
                    parameters_ready=publisher.parameters_match(now_ns),
                    **({"target": target, "status": status} if config.terminal.enabled else {}))
            reason = "waiting for a fresh camera exposure"
            current = "WAITING_TARGET"
            if not fc_ready:
                current, reason = "WAITING_FC", publisher.last_rejection
            elif target is not None:
                current, reason = "TRACKING", "fresh camera-relative observation; landing remains FC-owned"
                if dry_run:
                    key = (target.session, target.seq, target.capture_mono_ns)
                    if key != dry_last:
                        command, dry_last = "DRY_RUN_TARGET", key
                elif policy.can_publish(armed=publisher.transport.status.armed,
                                        mode=publisher.transport.status.mode,
                                        image_bounds_norm=target.image_bounds_norm) and publisher.publish(target, now_ns):
                    command = "LANDING_TARGET"
                    published_capture_ns = target.capture_mono_ns
            if publisher and config.rtl_policy.enabled:
                status = publisher.transport.status
                if published_capture_ns is not None:
                    published_request = policy.update(now_ns,
                        fc_fresh=publisher.transport.heartbeat_fresh(now_ns, config.heartbeat_timeout_s),
                        heartbeat_ns=status.heartbeat_ns, armed=status.armed, mode=status.mode,
                        parameters_ready=publisher.parameters_match(now_ns),
                        published_capture_ns=published_capture_ns,
                        **({"target": target, "status": status} if config.terminal.enabled else {}))
                    request = published_request or request
                if request:
                    sent = publisher.request_policy_mode(request, now_ns)
                    policy.record_request_result(sent, publisher.last_rejection)
                    mode_command = {"requested_mode": request.mode, "sent": sent,
                                    "reason": publisher.last_rejection}
                if config.terminal.enabled and policy.velocity_ned_mps is not None:
                    if publisher.send_velocity(policy.velocity_ned_mps, now_ns):
                        velocity_command = list(policy.velocity_ned_mps)
                current, reason = policy.state, policy.reason
            if current != state:
                print(f"{current}: {reason}", flush=True)
                state = current
            if now >= next_log or command or mode_command or velocity_command:
                journal.write(json.dumps({"monotonic_ns": now_ns, "state": current, "reason": reason,
                    "command": command, "accepted_packets": source.accepted, "rejected_packets": source.rejected,
                    "mode_command": mode_command,
                    "velocity_command_ned_mps": velocity_command,
                    "velocity_command": ({"sent": True, "velocity_ned_mps": velocity_command}
                                         if velocity_command is not None else None),
                    "rtl_policy": policy.snapshot() if config.rtl_policy.enabled and not dry_run else None,
                    "acquisition_qualified": (policy.acquisition_qualified(target.image_bounds_norm)
                        if config.rtl_policy.enabled and target is not None else None),
                    "published": publisher.published if publisher else 0, "source_error": source.last_error,
                    "observation": asdict(target) if target else None,
                    "fc_mode": publisher.transport.status.mode if publisher else None,
                    "fc_attitude_boot_ms": getattr(publisher.transport.status, "attitude_boot_ms", None) if publisher else None,
                    "fc_landed_state": getattr(publisher.transport.status, "landed_state", None) if publisher else None,
                    "fc_landed_state_ns": getattr(publisher.transport.status, "landed_state_ns", None) if publisher else None,
                    "armed": publisher.transport.status.armed if publisher else None}) + "\n")
                journal.flush()
                next_log = now + 0.2
            if not ever_ready and now - started > config.startup_timeout_s:
                raise RuntimeError(f"landing startup timed out: {reason}; source error: {source.last_error}")
            time.sleep(1.0 / config.poll_hz)
        return 0
    finally:
        # No last target, mode command or parameter write on shutdown.
        if publisher:
            publisher.transport.close()
        source.close()
        if journal:
            journal.close()
        for signum, previous in old_signals.items():
            signal.signal(signum, previous)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Standalone Gepard camera precision-landing bridge")
    parser.add_argument("--config", required=True)
    parser.add_argument("--check", action="store_true", help="validate config without opening sockets")
    parser.add_argument("--dry-run", action="store_true", help="receive and log camera observations without FC connection")
    parser.add_argument("--duration", type=float)
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        if args.check:
            print(json.dumps(asdict(config), indent=2))
            return 0
        if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
            raise ValueError("duration must be finite and positive")
        return run(config, args.dry_run, args.duration)
    except (OSError, ValueError, RuntimeError, ImportError) as exc:
        print(f"Landing bridge stopped: {exc}", flush=True)
        return 1
