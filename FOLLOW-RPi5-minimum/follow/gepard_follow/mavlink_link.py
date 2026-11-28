"""Small pymavlink transport for ArduCopter's existing FOLLOW mode.

No arming, takeoff, parameter writes or entry into FOLLOW is implemented here.
The caller owns target quality/freshness and the follow state machine. Parameter
verification and a fresh, identified flight controller are also enforced here.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import time
from typing import Iterable, Mapping


FOLLOW_MODE = 23
LOITER_MODE = 5
ARDUPILOT = 3
COPTER_TYPES = frozenset((2, 13, 14, 15, 29))
REQUIRED_PARAMETERS = frozenset((
    "FOLL_ENABLE", "FOLL_SYSID", "FOLL_OFS_TYPE", "FOLL_OFS_X",
    "FOLL_OFS_Y", "FOLL_OFS_Z", "FOLL_ALT_TYPE", "FOLL_TIMEOUT",
))
_FLOAT32_MAX = 3.4028234663852886e38


@dataclass(frozen=True)
class FcPosition:
    lat_deg: float
    lon_deg: float
    alt_msl_m: float
    relative_alt_m: float
    velocity_ned_mps: tuple[float, float, float]
    heading_rad: float | None


@dataclass(frozen=True)
class FcAttitude:
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    angular_velocity_body_rps: tuple[float, float, float]


@dataclass(frozen=True)
class FcStatus:
    heartbeat_ns: int | None = None
    mode: int | None = None
    armed: bool = False
    position: FcPosition | None = None
    position_ns: int | None = None
    flight_sw_version: int | None = None
    autopilot: int | None = None
    vehicle_type: int | None = None
    attitude: FcAttitude | None = None
    attitude_ns: int | None = None
    landed_state: int | None = None
    landed_state_ns: int | None = None
    # Validated FC boot clock; host receive time above still governs freshness.
    attitude_boot_ms: int | None = None


def _finite(value: object) -> float:
    if isinstance(value, bool):
        raise ValueError("boolean is not a numeric target value")
    result = float(value)
    if not math.isfinite(result) or abs(result) > _FLOAT32_MAX:
        raise ValueError("target values must be finite and fit float32")
    return result


def _vector(value: object) -> tuple[float, float, float]:
    values = tuple(value)
    if len(values) != 3:
        raise ValueError("a NED vector must contain three values")
    return tuple(_finite(v) for v in values)


class MavlinkLink:
    """An explicitly addressed, single-flight-controller MAVLink link.

    Importing this module never imports pymavlink or opens a connection. Reconnect
    is explicit and clears all received state. ``poll`` drains at most 100
    packets; if that bound is reached, publishing and hold requests are withheld
    until a later poll reaches the end of the queue.
    """

    def __init__(self, endpoint: str, baud: int = 115200,
                 source_system: int = 42, source_component: int = 191,
                 fc_system: int = 1, fc_component: int = 1):
        if not endpoint or not isinstance(endpoint, str):
            raise ValueError("endpoint must be a nonempty string")
        for name, value in (("source_system", source_system),
                            ("source_component", source_component),
                            ("fc_system", fc_system), ("fc_component", fc_component)):
            if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 255:
                raise ValueError(f"{name} must be an integer in 1..255")
        if source_system == fc_system:
            raise ValueError("FOLLOW_TARGET requires a system id distinct from the FC")
        if isinstance(baud, bool) or not isinstance(baud, int) or baud <= 0:
            raise ValueError("baud must be a positive integer")
        self.endpoint, self.baud = endpoint, baud
        self.source_system, self.source_component = source_system, source_component
        self.fc_system, self.fc_component = fc_system, fc_component
        self._connection = None
        self.status = FcStatus()
        self.parameters: dict[str, float] = {}
        self.parameter_received_ns: dict[str, int] = {}
        self.required_parameters: dict[str, float] = {}
        self._last_heartbeat_sent_ns: int | None = None
        self._last_boot_ms: dict[str, int] = {}
        self._rx_backlog = False
        self.last_rejection: str | None = None

    def connect(self) -> MavlinkLink:
        if self._connection is not None:
            raise RuntimeError("already connected; close explicitly before reconnecting")
        from pymavlink import mavutil
        self._connection = mavutil.mavlink_connection(
            self.endpoint, baud=self.baud, source_system=self.source_system,
            source_component=self.source_component, dialect="ardupilotmega",
            autoreconnect=False,
        )
        self.status = FcStatus()
        self.parameters.clear()
        self.parameter_received_ns.clear()
        self._last_heartbeat_sent_ns = None
        self._last_boot_ms.clear()
        self._rx_backlog = False
        self.last_rejection = None
        return self

    def close(self) -> None:
        connection, self._connection = self._connection, None
        self.status = FcStatus()
        self.parameters.clear()
        self.parameter_received_ns.clear()
        self._last_boot_ms.clear()
        self._rx_backlog = False
        if connection is not None:
            connection.close()

    def _mav(self):
        if self._connection is None:
            raise RuntimeError("MAVLink connection is not open")
        return self._connection.mav

    @property
    def compatible_fc(self) -> bool:
        return self.status.autopilot == ARDUPILOT and self.status.vehicle_type in COPTER_TYPES

    def heartbeat_fresh(self, now_ns: int, max_age_s: float = 2.5) -> bool:
        timestamp = self.status.heartbeat_ns
        return (self._connection is not None and not self._rx_backlog
                and self.compatible_fc and timestamp is not None
                and 0 <= now_ns - timestamp <= max_age_s * 1e9)

    def poll(self, now_ns: int, max_messages: int = 100) -> FcStatus:
        if not 1 <= max_messages <= 1000:
            raise ValueError("max_messages must be in 1..1000")
        self._mav()
        self._rx_backlog = True
        for _ in range(max_messages):
            message = self._connection.recv_match(blocking=False)
            if message is None:
                self._rx_backlog = False
                break
            if (message.get_srcSystem() != self.fc_system
                    or message.get_srcComponent() != self.fc_component):
                continue
            kind = message.get_type()
            try:
                if kind == "HEARTBEAT":
                    base_mode = int(message.base_mode)
                    self.status = replace(
                        self.status, heartbeat_ns=now_ns,
                        mode=int(message.custom_mode) if base_mode & 1 else None,
                        armed=bool(base_mode & 128), autopilot=int(message.autopilot),
                        vehicle_type=int(message.type),
                    )
                elif kind == "GLOBAL_POSITION_INT":
                    lat = _finite(message.lat) / 1e7
                    lon = _finite(message.lon) / 1e7
                    if not -90 <= lat <= 90 or not -180 <= lon <= 180:
                        continue
                    heading = int(message.hdg)
                    position = FcPosition(
                        lat, lon, _finite(message.alt) / 1000.0,
                        _finite(message.relative_alt) / 1000.0,
                        tuple(_finite(v) / 100.0 for v in (message.vx, message.vy, message.vz)),
                        math.radians(heading / 100.0) if 0 <= heading <= 36000 else None,
                    )
                    self.status = replace(self.status, position=position, position_ns=now_ns)
                elif kind == "ATTITUDE":
                    boot_ms = message.time_boot_ms
                    if (isinstance(boot_ms, bool) or not isinstance(boot_ms, int)
                            or not 0 <= boot_ms <= 0xFFFFFFFF):
                        continue
                    previous_boot_ms = self._last_boot_ms.get(kind)
                    # Serial-number arithmetic accepts the uint32 rollover but
                    # rejects duplicates and older packets. A restarted FC needs
                    # an explicit reconnect, like the rest of the link contract.
                    if (previous_boot_ms is not None
                            and not 0 < (boot_ms - previous_boot_ms) % 2**32 < 2**31):
                        continue
                    attitude = FcAttitude(
                        _finite(message.roll), _finite(message.pitch), _finite(message.yaw),
                        tuple(_finite(v) for v in (
                            message.rollspeed, message.pitchspeed, message.yawspeed)),
                    )
                    self.status = replace(self.status, attitude=attitude, attitude_ns=now_ns,
                                          attitude_boot_ms=boot_ms)
                    self._last_boot_ms[kind] = boot_ms
                elif kind == "EXTENDED_SYS_STATE":
                    landed_state = message.landed_state
                    if (isinstance(landed_state, bool) or not isinstance(landed_state, int)
                            or not 0 <= landed_state <= 4):
                        continue
                    # EXTENDED_SYS_STATE has no capture clock; retain the host
                    # receive time separately so callers can bound its age.
                    self.status = replace(
                        self.status, landed_state=landed_state, landed_state_ns=now_ns)
                elif kind == "PARAM_VALUE":
                    name = message.param_id
                    if isinstance(name, bytes):
                        name = name.decode("ascii")
                    name = name.rstrip("\x00")
                    value = _finite(message.param_value)
                    self.parameters[name] = value
                    self.parameter_received_ns[name] = now_ns
                elif kind == "AUTOPILOT_VERSION":
                    self.status = replace(self.status, flight_sw_version=int(message.flight_sw_version))
            except (ValueError, TypeError, AttributeError, OverflowError):
                # A partial/corrupt packet never refreshes a prior valid sample.
                continue
        return self.status

    def heartbeat(self, now_ns: int) -> bool:
        """Send an onboard-controller heartbeat at most once per second."""
        if (self._last_heartbeat_sent_ns is not None
                and 0 <= now_ns - self._last_heartbeat_sent_ns < 1_000_000_000):
            return False
        # ONBOARD_CONTROLLER, AUTOPILOT_INVALID, no mode/arming flags, ACTIVE.
        self._mav().heartbeat_send(18, 8, 0, 0, 4)
        self._last_heartbeat_sent_ns = now_ns
        return True

    def require_parameters(self, expected: Mapping[str, float]) -> None:
        """Set the read-only startup contract; no FC parameters are written."""
        missing = REQUIRED_PARAMETERS - expected.keys()
        if missing:
            raise ValueError(f"missing expected FOLLOW parameters: {', '.join(sorted(missing))}")
        values = {name: _finite(value) for name, value in expected.items()}
        if values["FOLL_ENABLE"] != 1 or values["FOLL_SYSID"] != self.source_system:
            raise ValueError("FOLL_ENABLE must be 1 and FOLL_SYSID must equal source_system")
        if values["FOLL_OFS_TYPE"] not in (0, 1) or values["FOLL_ALT_TYPE"] not in (0, 1, 3):
            raise ValueError("invalid FOLLOW offset or altitude type")
        if not 0 < values["FOLL_TIMEOUT"] <= 1.0:
            raise ValueError("FOLL_TIMEOUT must be greater than zero and at most one second")
        for name in values:
            if not name.isascii() or not 1 <= len(name) <= 16:
                raise ValueError("MAVLink parameter names must be 1..16 ASCII characters")
        self.required_parameters = values
        # A changed contract must be checked against new FC replies.
        self.parameters.clear()
        self.parameter_received_ns.clear()

    def request_parameters(self, names: Iterable[str] | None = None) -> None:
        names = tuple(self.required_parameters if names is None else names)
        if not names:
            raise ValueError("no parameters requested; configure require_parameters first")
        encoded = []
        for name in names:
            if not name.isascii() or not 1 <= len(name) <= 16:
                raise ValueError("MAVLink parameter names must be 1..16 ASCII characters")
            encoded.append(name.encode("ascii"))
        for name in encoded:
            self._mav().param_request_read_send(self.fc_system, self.fc_component, name, -1)

    def parameters_match(self, *, now_ns: int | None = None, max_age_s: float = 15.0) -> bool:
        if not REQUIRED_PARAMETERS <= self.required_parameters.keys():
            return False
        for name, expected in self.required_parameters.items():
            received = self.parameters.get(name)
            if received is None or not math.isclose(received, expected, rel_tol=1e-6, abs_tol=1e-5):
                return False
            if now_ns is not None:
                timestamp = self.parameter_received_ns.get(name)
                if timestamp is None or not 0 <= now_ns - timestamp <= max_age_s * 1e9:
                    return False
        return True

    def request_status(self) -> None:
        """Request position at the Pi pose receiver's 20 Hz and the optional firmware version."""
        self._mav().command_long_send(
            self.fc_system, self.fc_component, 511, 0, 33, 50000, 0, 0, 0, 0, 0,
        )
        self._mav().command_long_send(
            self.fc_system, self.fc_component, 512, 0, 148, 0, 0, 0, 0, 0, 0,
        )

    def request_landing_status(self) -> None:
        """Request attitude/position at 20 Hz and landed-state telemetry at 5 Hz.

        This opt-in stream request is separate from FOLLOW's existing rates.
        It changes no vehicle parameters, modes or arming state.
        """
        for message_id, interval_us in ((30, 50000), (33, 50000), (245, 200000)):
            self._mav().command_long_send(
                self.fc_system, self.fc_component, 511, 0,
                message_id, interval_us, 0, 0, 0, 0, 0,
            )

    def _refuse(self, reason: str) -> bool:
        self.last_rejection = reason
        return False

    def send_target(self, target, now_ns: int) -> bool:
        """Publish one captured target; the caller must enforce its age/quality limit.

        FOLLOW_TARGET's timestamp stays at capture time, including on retransmit.
        The covariance field has no standardized unknown sentinel; absent values
        use a zero placeholder, never evidence of perfect certainty. ArduPilot's
        AP_Follow does not consume it. Quality gating belongs to the source record.
        Optional acceleration and heading are advertised only when supplied.
        """
        if not self.heartbeat_fresh(now_ns):
            return self._refuse("flight-controller heartbeat missing, stale or incompatible")
        if not self.parameters_match(now_ns=now_ns):
            return self._refuse("FOLLOW parameters are not verified or their replies are stale")
        try:
            captured = target.capture_mono_ns
            if (isinstance(captured, bool) or not isinstance(captured, int)
                    or not 0 <= captured <= now_ns or captured // 1_000_000 > 2**64 - 1):
                raise ValueError("invalid capture timestamp")
            lat, lon, alt = (_finite(target.lat_deg), _finite(target.lon_deg), _finite(target.alt_msl_m))
            if not -90 <= lat <= 90 or not -180 <= lon <= 180 or (lat == 0 and lon == 0):
                raise ValueError("invalid target global position")
            velocity = _vector(target.velocity_ned_mps)
            capabilities = 1 | 2
            acceleration = (0.0, 0.0, 0.0)
            supplied_acceleration = getattr(target, "acceleration_ned_mps", None)
            if supplied_acceleration is not None:
                acceleration = _vector(supplied_acceleration)
                capabilities |= 4
            quaternion = (0.0, 0.0, 0.0, 0.0)
            heading = getattr(target, "heading_rad", None)
            if heading is not None:
                half_heading = math.remainder(_finite(heading), math.tau) / 2.0
                quaternion = (math.cos(half_heading), 0.0, 0.0, math.sin(half_heading))
                capabilities |= 8
            supplied_covariance = getattr(target, "position_covariance_m2", None)
            covariance = ((0.0, 0.0, 0.0) if supplied_covariance is None
                          else _vector(supplied_covariance))
            if any(value < 0 for value in covariance):
                raise ValueError("position variances cannot be negative")
        except (ValueError, TypeError, AttributeError, OverflowError) as error:
            return self._refuse(str(error))
        self._mav().follow_target_send(
            captured // 1_000_000, capabilities, round(lat * 1e7), round(lon * 1e7),
            alt, velocity, acceleration, quaternion, (0.0, 0.0, 0.0), covariance, 0,
        )
        self.last_rejection = None
        return True

    def request_hold(self, now_ns: int | None = None, max_age_s: float = 2.5) -> bool:
        """Request LOITER only while the latest fresh FC heartbeat says FOLLOW.

        Re-check queued telemetry before sending so a received pilot mode change
        is respected. This is a request, not confirmation of a mode transition.
        """
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        if self._connection is None:
            return self._refuse("MAVLink connection is not open")
        self.poll(now_ns)
        if not self.heartbeat_fresh(now_ns, max_age_s) or self.status.mode != FOLLOW_MODE or not self.status.armed:
            return self._refuse("hold withheld: latest fresh FC mode is not FOLLOW")
        self._mav().command_long_send(
            self.fc_system, self.fc_component, 176, 0, 1, LOITER_MODE, 0, 0, 0, 0, 0,
        )
        self.last_rejection = None
        return True
