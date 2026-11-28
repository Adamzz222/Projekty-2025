"""Causal ground-target filtering from geolocated camera observations.

The six-state Kalman model estimates N/E position, velocity and acceleration.
Its process noise is continuous white jerk, integrated over the actual capture
interval. These are the standard constant-acceleration equations documented at
https://filterpy.readthedocs.io/en/latest/common/common.html . No future target
path, simulator pose, commanded velocity, or frame arrival time is an input.

Only a new accepted image observation produces an estimate. In particular,
internal prediction is never exposed as a fresh target observation.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class EstimatedTarget:
    capture_mono_ns: int
    north_m: float
    east_m: float
    vn_mps: float
    ve_mps: float
    an_mps2: float
    ae_mps2: float
    heading_rad: Optional[float]
    ready: bool
    position_covariance_m2: Tuple[float, float]
    reset: bool = False


def _positive(value: float, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be finite and positive")
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


class TargetEstimator:
    """Filter one selected target, without extrapolated output during misses.

    ``initial_heading_rad`` is an explicit startup assumption, not a measured
    vehicle orientation. Leave it unset when no such assumption is available;
    ``ready`` then remains false until motion establishes a reliable heading.
    Without measured orientation, direction is course over ground and retained
    at stops. Supplying ``observed_heading_rad`` selects measured body heading;
    this stays independent of velocity during reversing, including angle misses.

    ``quality`` is a confidence in (0, 1]. Lower confidence increases measurement
    variance. Observations below ``min_quality`` are rejected. A long gap resets
    the kinematic estimate and requires a new warmup; it does not extrapolate
    across target loss. A gap reset assumes the caller retained target identity.
    """

    def __init__(
        self,
        *,
        measurement_std_m: float = 0.25,
        jerk_spectral_density: float = 4.0,
        max_speed_mps: float = 10.0,
        max_acceleration_mps2: float = 4.0,
        initial_heading_rad: Optional[float] = None,
        max_gap_s: float = 0.8,
        warmup_s: float = 0.5,
        min_observations: int = 6,
        min_quality: float = 0.25,
        innovation_gate_sigma: float = 4.0,
        heading_min_speed_mps: float = 0.8,
        heading_time_constant_s: float = 0.2,
    ) -> None:
        self.measurement_std_m = _positive(measurement_std_m, "measurement_std_m")
        self.jerk_spectral_density = _positive(jerk_spectral_density, "jerk_spectral_density")
        self.max_speed_mps = _positive(max_speed_mps, "max_speed_mps")
        self.max_acceleration_mps2 = _positive(max_acceleration_mps2, "max_acceleration_mps2")
        self.max_gap_s = _positive(max_gap_s, "max_gap_s")
        self.warmup_s = _positive(warmup_s, "warmup_s")
        self.innovation_gate_sigma = _positive(innovation_gate_sigma, "innovation_gate_sigma")
        self.heading_min_speed_mps = _positive(heading_min_speed_mps, "heading_min_speed_mps")
        self.heading_time_constant_s = _positive(heading_time_constant_s, "heading_time_constant_s")
        if isinstance(min_observations, bool) or not isinstance(min_observations, int) or min_observations < 2:
            raise ValueError("min_observations must be an integer of at least two")
        self.min_observations = min_observations
        self.min_quality = _positive(min_quality, "min_quality")
        if self.min_quality > 1:
            raise ValueError("min_quality must not exceed one")
        if initial_heading_rad is not None:
            if isinstance(initial_heading_rad, bool) or not math.isfinite(initial_heading_rad):
                raise ValueError("initial_heading_rad must be finite or None")
            initial_heading_rad = math.atan2(math.sin(initial_heading_rad), math.cos(initial_heading_rad))
        self.initial_heading_rad = initial_heading_rad
        self._h = np.zeros((2, 6))
        self._h[:, :2] = np.eye(2)
        self.reset()

    def reset(self) -> None:
        """Clear identity-specific history; use when the selected target changes."""
        self._x = None
        self._p = None
        self._capture_ns = None
        self._sample_ns = None
        self._last_sample_ns = None
        self._last_seen_ns = None
        self._started_ns = None
        self._count = 0
        self._heading = self.initial_heading_rad
        self._body_heading_observed = False
        self._latest = None
        self.last_rejection_reason = None

    @property
    def latest(self) -> Optional[EstimatedTarget]:
        """Last accepted observation, with its original capture timestamp."""
        return self._latest

    @staticmethod
    def _transition(dt: float):
        f = np.eye(6)
        f[:2, 2:4] = np.eye(2) * dt
        f[:2, 4:6] = np.eye(2) * (dt * dt / 2)
        f[2:4, 4:6] = np.eye(2) * dt
        q_axis = np.array(((dt**5 / 20, dt**4 / 8, dt**3 / 6),
                           (dt**4 / 8, dt**3 / 3, dt**2 / 2),
                           (dt**3 / 6, dt**2 / 2, dt)))
        return f, np.kron(q_axis, np.eye(2))

    @staticmethod
    def _limit(vector, maximum):
        magnitude = float(np.linalg.norm(vector))
        if magnitude > maximum:
            vector *= maximum / magnitude

    def update(self, capture_mono_ns: int, north_m: float, east_m: float,
               quality: float = 1.0, *, sample_time_ns: Optional[int] = None,
               observed_heading_rad: Optional[float] = None) -> Optional[EstimatedTarget]:
        """Accept a camera measurement at its capture time, or return ``None``.

        Malformed values raise ``ValueError``. Repeated/out-of-order frames,
        insufficient quality and innovation outliers return ``None``, leaving
        ``latest`` unchanged. The chronological input watermark still advances
        on an outlier, so a later delivery cannot replay that rejected frame.
        """
        if isinstance(capture_mono_ns, bool) or not isinstance(capture_mono_ns, int) or capture_mono_ns < 0:
            raise ValueError("capture_mono_ns must be a nonnegative integer")
        # Simulation dynamics use the exposure's simulation clock even when
        # rendering runs slower than real time. Freshness keeps host monotonic
        # time. A real camera normally uses the same clock for both purposes.
        sample_time_ns = capture_mono_ns if sample_time_ns is None else sample_time_ns
        if isinstance(sample_time_ns, bool) or not isinstance(sample_time_ns, int) or sample_time_ns < 0:
            raise ValueError("sample_time_ns must be a nonnegative integer")
        if any(isinstance(value, bool) or not math.isfinite(value)
               for value in (north_m, east_m, quality)):
            raise ValueError("position and quality must be finite numbers")
        if not 0 < quality <= 1:
            raise ValueError("quality must be in (0, 1]")
        if observed_heading_rad is not None and (isinstance(observed_heading_rad, bool)
                                                or not math.isfinite(observed_heading_rad)):
            raise ValueError("observed_heading_rad must be finite or None")
        if self._last_seen_ns is not None and capture_mono_ns <= self._last_seen_ns:
            self.last_rejection_reason = "non_increasing_capture_time"
            return None
        if self._last_sample_ns is not None and sample_time_ns <= self._last_sample_ns:
            self.last_rejection_reason = "non_increasing_sample_time"
            return None
        self._last_seen_ns = capture_mono_ns
        self._last_sample_ns = sample_time_ns
        if quality < self.min_quality:
            self.last_rejection_reason = "low_quality"
            return None

        measurement = np.array((north_m, east_m), dtype=float)
        variance = (self.measurement_std_m / quality) ** 2
        dt = 0.0 if self._sample_ns is None else (sample_time_ns - self._sample_ns) / 1e9
        is_reset = self._x is None or dt > self.max_gap_s
        if is_reset:
            self._x = np.zeros(6)
            self._x[:2] = measurement
            self._p = np.diag((variance, variance, 9.0, 9.0, 4.0, 4.0))
            self._started_ns = sample_time_ns
            self._count = 1
            # A previous course is useful through a short occlusion. It remains
            # an old heading, never an inferred new heading at this position.
        else:
            f, q = self._transition(dt)
            predicted_x = f @ self._x
            predicted_p = f @ self._p @ f.T + q * self.jerk_spectral_density
            r = np.eye(2) * variance
            residual = measurement - self._h @ predicted_x
            s = self._h @ predicted_p @ self._h.T + r
            mahalanobis_squared = float(residual @ np.linalg.solve(s, residual))
            if mahalanobis_squared > self.innovation_gate_sigma**2:
                self.last_rejection_reason = "innovation_outlier"
                return None
            gain = np.linalg.solve(s, self._h @ predicted_p).T
            self._x = predicted_x + gain @ residual
            # Joseph form keeps covariance positive under floating-point error.
            correction = np.eye(6) - gain @ self._h
            self._p = correction @ predicted_p @ correction.T + gain @ r @ gain.T
            self._p = (self._p + self._p.T) / 2
            self._limit(self._x[2:4], self.max_speed_mps)
            self._limit(self._x[4:6], self.max_acceleration_mps2)
            self._count += 1

            speed = float(np.linalg.norm(self._x[2:4]))
            speed_uncertainty = math.sqrt(max(0.0, float(np.trace(self._p[2:4, 2:4]))))
            if (observed_heading_rad is None and not self._body_heading_observed
                    and speed >= max(self.heading_min_speed_mps, 2 * speed_uncertainty)):
                measured_heading = math.atan2(self._x[3], self._x[2])
                if self._heading is None:
                    self._heading = measured_heading
                else:
                    delta = math.atan2(math.sin(measured_heading - self._heading),
                                       math.cos(measured_heading - self._heading))
                    self._heading += -math.expm1(-dt / self.heading_time_constant_s) * delta
                    self._heading = math.atan2(math.sin(self._heading), math.cos(self._heading))

        # Vehicle orientation is independent of course over ground when reversing.
        # Only an accepted observation may update it or select this mode.
        if observed_heading_rad is not None:
            if not self._body_heading_observed or self._heading is None or is_reset:
                self._heading = observed_heading_rad
            else:
                delta = math.atan2(math.sin(observed_heading_rad - self._heading),
                                   math.cos(observed_heading_rad - self._heading))
                self._heading += -math.expm1(-dt / self.heading_time_constant_s) * delta
            self._heading = math.atan2(math.sin(self._heading), math.cos(self._heading))
            self._body_heading_observed = True

        self._capture_ns = capture_mono_ns
        self._sample_ns = sample_time_ns
        self.last_rejection_reason = None
        ready = (self._count >= self.min_observations and
                 sample_time_ns - self._started_ns >= round(self.warmup_s * 1e9) and
                 self._heading is not None)
        self._latest = EstimatedTarget(
            capture_mono_ns, *(float(v) for v in self._x), self._heading, ready,
            (float(self._p[0, 0]), float(self._p[1, 1])), is_reset)
        return self._latest
