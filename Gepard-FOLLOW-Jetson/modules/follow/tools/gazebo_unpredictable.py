"""Seeded, smooth car motion for the Gazebo demonstration only.

The car follows a bounded, irregular circuit. Three independently seeded,
non-integer radial frequencies make successive circuits different; reversals
and changing curvature vary the apparent left/right turns.
The positive radius guarantees a nonzero tangent, so a stopped car never spins
and restarting always follows its existing heading. This is a kinematic target,
not a tyre/steering dynamics model or a route planner for a real vehicle.

A separate seeded schedule alternates acceleration, cruising, partial braking
and occasional complete stops. Half-cosine transitions give analytic position,
velocity and acceleration, continuous across every schedule boundary. The
schedule grows deterministically on demand, so querying it out of time order
does not change the trajectory. No external random/global state is used.
"""
from bisect import bisect_right
from dataclasses import dataclass
import math
import random

from sim_target import SimState


@dataclass(frozen=True)
class _Segment:
    start: float
    duration: float
    travel: float
    rate_start: float
    rate_end: float
    label: str

    def state(self, t: float) -> tuple[float, float, float]:
        """Integrated normalised travel, rate and rate derivative."""
        elapsed = min(self.duration, max(0.0, t - self.start))
        angle = math.pi * elapsed / self.duration
        delta = self.rate_end - self.rate_start
        travel = self.travel + self.rate_start * elapsed
        travel += delta * (elapsed - self.duration * math.sin(angle) / math.pi) / 2
        rate = self.rate_start + delta * (1 - math.cos(angle)) / 2
        derivative = delta * math.pi * math.sin(angle) / (2 * self.duration)
        return travel, rate, derivative


class RandomRoute:
    """Pure deterministic route(t, speed=6) and phase(t), selected by integer seed.

    ``speed`` is an upper bound in m/s, supported in (0, 100/9] (40 km/h). The car slows in
    compressed bends because its curve-parameter rate is bounded using the
    global maximum tangent length. Coordinates fit within a 136 x 136 m area:
    north [-66, 70], east [0, 136], before any launcher-applied translation.
    The first stop occurs after about 23-27 s; later intervals and braking depth
    vary by seed. A seed is reproducible, not a source of fresh random steering
    on each call. This makes logs and follower comparisons repeatable.
    """

    def __init__(self, seed: int = 17):
        if isinstance(seed, bool) or not isinstance(seed, int):
            raise ValueError("seed must be an integer")
        self.seed = seed
        self._rng = random.Random(seed)
        self.radius = self._rng.uniform(62.4, 67.6)
        self.harmonics = (
            (self._rng.uniform(0.72, 0.855), self._rng.uniform(2.5, 2.9)),
            (self._rng.uniform(0.27, 0.3375), self._rng.uniform(4.0, 4.4)),
            (self._rng.uniform(0.10125, 0.135), self._rng.uniform(5.2, 5.8)),
        )
        radial_derivative_bound = sum(a * k for a, k in self.harmonics)
        self.max_tangent = math.hypot(self.radius, radial_derivative_bound)
        self._segments: list[_Segment] = []
        self._starts: list[float] = []
        self._append(self._rng.uniform(9.0, 10.0), 1.0, "ROZPEDZANIE")
        self._append(self._rng.uniform(5.0, 7.0), 1.0, "MANEWRY")
        self._append(self._rng.uniform(9.0, 10.0), 0.0, "HAMOWANIE")
        self._append(self._rng.uniform(1.2, 3.0), 0.0, "POSTOJ")
        # First manoeuvre visibly selects reverse after a complete stop.
        self._append(9.5, -1.0, "ROZPEDZANIE_WSTECZ")
        self._append(7.0, -1.0, "COFANIE")
        self._append(9.5, 0.0, "HAMOWANIE_WSTECZ")
        self._append(1.5, 0.0, "POSTOJ")
        self._cycle = 0

    def _append(self, duration: float, rate_end: float, label: str) -> None:
        if self._segments:
            previous = self._segments[-1]
            start = previous.start + previous.duration
            travel = previous.travel + previous.duration * (previous.rate_start + previous.rate_end) / 2
            rate_start = previous.rate_end
        else:
            start, travel, rate_start = 0.0, 0.0, 0.0
        self._starts.append(start)
        self._segments.append(_Segment(start, duration, travel, rate_start, rate_end, label))

    def _extend(self) -> None:
        reverse = self._cycle % 3 == 2
        self._cycle += 1
        if reverse and self._segments[-1].rate_end != 0:
            self._append(9.5, 0.0, "HAMOWANIE")
            self._append(1.5, 0.0, "POSTOJ")
        peak = self._rng.uniform(0.75, 1.0) * (-1 if reverse else 1)
        self._append(self._rng.uniform(9.0, 11.0), peak, "ROZPEDZANIE_WSTECZ" if reverse else "ROZPEDZANIE")
        self._append(self._rng.uniform(7.0, 16.0), peak, "COFANIE" if reverse else "MANEWRY")
        minimum = 0.0 if reverse or self._rng.random() < 0.45 else self._rng.uniform(0.2, 0.45)
        self._append(self._rng.uniform(9.0, 11.0), minimum, "HAMOWANIE_WSTECZ" if reverse else "HAMOWANIE")
        self._append(self._rng.uniform(1.2, 3.5), minimum,
                     "POSTOJ" if minimum == 0 else "WOLNA_JAZDA")

    def _segment(self, t: float) -> _Segment:
        if not math.isfinite(t) or t < 0:
            raise ValueError("t must be finite and nonnegative")
        while t >= self._segments[-1].start + self._segments[-1].duration:
            self._extend()
        return self._segments[bisect_right(self._starts, t) - 1]

    def phase(self, t: float) -> str:
        return self._segment(t).label

    def geometry(self, theta: float) -> tuple[float, float, float, float, float, float]:
        """N/E and first/second derivatives with respect to curve parameter."""
        if not math.isfinite(theta):
            raise ValueError("theta must be finite")
        radius, derivative, second = self.radius, 0.0, 0.0
        for amplitude, frequency in self.harmonics:
            angle = frequency * theta
            radius += amplitude * (math.cos(angle) - 1)
            derivative -= amplitude * frequency * math.sin(angle)
            second -= amplitude * frequency ** 2 * math.cos(angle)
        sn, cs = math.sin(theta), math.cos(theta)
        return (2 + radius * sn, self.radius - radius * cs,
                derivative * sn + radius * cs, -derivative * cs + radius * sn,
                (second - radius) * sn + 2 * derivative * cs,
                (radius - second) * cs + 2 * derivative * sn)

    def __call__(self, t: float, speed: float = 6.0) -> SimState:
        if not math.isfinite(speed) or not 0 < speed <= 100 / 9:
            raise ValueError("speed must be in (0, 100/9] m/s (40 km/h)")
        travel, rate, rate_derivative = self._segment(t).state(t)
        omega = speed / self.max_tangent
        theta, theta_dot, theta_ddot = omega * travel, omega * rate, omega * rate_derivative
        n, e, dn, de, ddn, dde = self.geometry(theta)
        return SimState(n, e, dn * theta_dot, de * theta_dot,
                        ddn * theta_dot ** 2 + dn * theta_ddot,
                        dde * theta_dot ** 2 + de * theta_ddot,
                        math.atan2(de, dn) % (2 * math.pi))
