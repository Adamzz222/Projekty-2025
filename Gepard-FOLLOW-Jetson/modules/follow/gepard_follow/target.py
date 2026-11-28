"""Validate same-host target observations before publishing FOLLOW_TARGET.

``capture_mono_ns`` is the observation time on the receiver's monotonic clock
domain (Linux CLOCK_MONOTONIC on the same host), not the JSON send time. This
module never extrapolates or refreshes that timestamp when data is repeated.
"""

from collections.abc import Mapping
from dataclasses import dataclass
import math
from typing import Optional, Tuple


Vector3 = Tuple[float, float, float]
_NS_PER_SECOND = 1_000_000_000


def _integer(value: object, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer")
    return value


def _number(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    try:
        result = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


def _identifier(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a nonempty string")
    return value


def _vector(value: object, name: str) -> Vector3:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{name} must contain exactly three numbers")
    return tuple(_number(item, f"{name}[{index}]")
                 for index, item in enumerate(value))


@dataclass(frozen=True)
class TargetMeasurement:
    """Immutable observation; altitude is AMSL and all vectors use N/E/Down."""

    schema_version: int
    session: str
    seq: int
    target_id: str
    capture_mono_ns: int
    received_mono_ns: int
    lat_deg: float
    lon_deg: float
    alt_msl_m: float
    velocity_ned_mps: Vector3
    acceleration_ned_mps: Optional[Vector3] = None
    heading_rad: Optional[float] = None
    position_covariance_m2: Optional[Vector3] = None


class TargetBuffer:
    """Hold one validated target with explicit session and replay protection.

    A first accepted packet locks the sender session. Loss of freshness does
    not release that lock. Only ``reset()`` permits a new session or sequence
    restart; the configured target ID never changes. Callers serialize access.
    """

    def __init__(
        self,
        target_id: str,
        max_age_s: float = 0.3,
        max_future_skew_s: float = 0.05,
        max_speed_mps: float = 40.0,
        max_acceleration_mps2: float = 30.0,
        max_altitude_abs_m: float = 10000.0,
    ) -> None:
        self.target_id = _identifier(target_id, "target_id")
        max_age = _number(max_age_s, "max_age_s")
        future_skew = _number(max_future_skew_s, "max_future_skew_s")
        self.max_speed_mps = _number(max_speed_mps, "max_speed_mps")
        self.max_acceleration_mps2 = _number(
            max_acceleration_mps2, "max_acceleration_mps2")
        self.max_altitude_abs_m = _number(max_altitude_abs_m, "max_altitude_abs_m")
        if max_age <= 0 or future_skew < 0:
            raise ValueError("max_age_s must be positive and future skew nonnegative")
        if min(self.max_speed_mps, self.max_acceleration_mps2,
               self.max_altitude_abs_m) <= 0:
            raise ValueError("speed, acceleration and altitude limits must be positive")
        # Convert once so freshness checks and exact boundary tests use integers.
        try:
            self._max_age_ns = int(max_age * _NS_PER_SECOND)
            self._max_future_skew_ns = int(future_skew * _NS_PER_SECOND)
        except (OverflowError, ValueError) as exc:
            raise ValueError("time limits are too large") from exc
        if self._max_age_ns < 1:
            raise ValueError("max_age_s must be at least one nanosecond")
        self._target: Optional[TargetMeasurement] = None

    def reset(self) -> None:
        """Explicitly clear the observation, session lock and replay watermark."""
        self._target = None

    def accept(self, packet: Mapping, now_ns: int) -> TargetMeasurement:
        """Validate a decoded schema-v1 packet; on failure leave state unchanged."""
        now = _integer(now_ns, "now_ns")
        if not isinstance(packet, Mapping):
            raise ValueError("target packet must be an object")
        schema = _integer(packet.get("schema_version"), "schema_version")
        if schema != 1:
            raise ValueError("unsupported schema_version")
        session = _identifier(packet.get("session"), "session")
        seq = _integer(packet.get("seq"), "seq")
        target_id = _identifier(packet.get("target_id"), "target_id")
        if target_id != self.target_id:
            raise ValueError("packet does not match the selected target_id")
        capture = _integer(packet.get("capture_mono_ns"), "capture_mono_ns")
        age = now - capture
        if age > self._max_age_ns:
            raise ValueError("target observation is expired")
        if age < -self._max_future_skew_ns:
            raise ValueError("capture_mono_ns exceeds permitted future clock skew")

        previous = self._target
        if previous is not None:
            if session != previous.session:
                raise ValueError("session is locked; explicit reset is required")
            if seq <= previous.seq:
                raise ValueError("seq must strictly increase; replay or out-of-order packet")
            if capture < previous.capture_mono_ns:
                raise ValueError("capture_mono_ns must not regress")
            if now < previous.received_mono_ns:
                raise ValueError("receiver monotonic clock must not regress")

        lat = _number(packet.get("lat_deg"), "lat_deg")
        lon = _number(packet.get("lon_deg"), "lon_deg")
        alt = _number(packet.get("alt_msl_m"), "alt_msl_m")
        if not -90 <= lat <= 90 or not -180 <= lon <= 180:
            raise ValueError("latitude or longitude is out of range")
        if abs(alt) > self.max_altitude_abs_m:
            raise ValueError("alt_msl_m exceeds the absolute altitude limit")
        velocity = _vector(packet.get("velocity_ned_mps"), "velocity_ned_mps")
        speed = math.hypot(*velocity)
        if speed > self.max_speed_mps and not math.isclose(speed, self.max_speed_mps, rel_tol=1e-12):
            raise ValueError("velocity exceeds the speed limit")

        acceleration = None
        if packet.get("acceleration_ned_mps") is not None:
            acceleration = _vector(packet["acceleration_ned_mps"], "acceleration_ned_mps")
            if math.hypot(*acceleration) > self.max_acceleration_mps2:
                raise ValueError("acceleration exceeds the acceleration limit")
        heading = None
        if packet.get("heading_rad") is not None:
            heading = _number(packet["heading_rad"], "heading_rad")
        covariance = None
        if packet.get("position_covariance_m2") is not None:
            covariance = _vector(packet["position_covariance_m2"], "position_covariance_m2")
            if any(variance < 0 for variance in covariance):
                raise ValueError("position covariance diagonal must be nonnegative")

        candidate = TargetMeasurement(
            schema, session, seq, target_id, capture, now, lat, lon, alt,
            velocity, acceleration, heading, covariance)
        self._target = candidate
        return candidate

    def latest(self, now_ns: int) -> Optional[TargetMeasurement]:
        """Return the still-fresh observation, never a predicted or retimed one."""
        now = _integer(now_ns, "now_ns")
        target = self._target
        if target is None:
            return None
        # Fail closed if a caller supplies a clock from before receipt.
        if now < target.received_mono_ns:
            return None
        age = now - target.capture_mono_ns
        if age > self._max_age_ns or age < -self._max_future_skew_ns:
            return None
        return target
