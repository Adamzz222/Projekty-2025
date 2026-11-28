"""Analytic, bounded ground-truth route used only by the Gazebo demo."""
import math

from sim_target import SimState

RADIUS_M = 15.0
START_NORTH_M = 2.0
RAMP_S = 4.0
DEMO_CRUISE_S = 8.0
DEMO_BRAKE_S = 2.0
DEMO_HOLD_S = 3.0
DEMO_TURN_S = 2.0
DEMO_HALF_PERIOD_S = RAMP_S + DEMO_CRUISE_S + DEMO_BRAKE_S + DEMO_HOLD_S + DEMO_TURN_S
DEMO_PERIOD_S = 2 * DEMO_HALF_PERIOD_S

# A closed figure eight with a smooth tangent everywhere. Rotating the curve
# aligns its starting tangent with north, matching the demo's initial car pose.
SLALOM_NORTH_RADIUS_M = 45.0
SLALOM_EAST_RADIUS_M = 14.0
SLALOM_ROTATION_RAD = math.atan2(2 * SLALOM_EAST_RADIUS_M, SLALOM_NORTH_RADIUS_M)
SLALOM_MAX_DERIVATIVE_M = math.hypot(SLALOM_NORTH_RADIUS_M, 2 * SLALOM_EAST_RADIUS_M)
SLALOM_CRUISE_S = 32.0
SLALOM_BRAKE_S = 4.0
SLALOM_HOLD_S = 3.0
SLALOM_PERIOD_S = RAMP_S + SLALOM_CRUISE_S + SLALOM_BRAKE_S + SLALOM_HOLD_S
SLALOM_TRAVEL_S = RAMP_S / 2 + SLALOM_CRUISE_S + SLALOM_BRAKE_S / 2


def slalom_geometry(theta: float) -> tuple[float, float, float, float, float, float]:
    """Return N, E and their first and second derivatives with respect to theta.

    The same analytic geometry can draw the road and drive the target. Positions
    and derivatives are metres; derivatives are with respect to the curve
    parameter, not time. The curve closes every 2*pi and starts at N=2, E=0.
    """
    if not math.isfinite(theta):
        raise ValueError("theta must be finite")
    sn, cs = math.sin(theta), math.cos(theta)
    sn2, cs2 = math.sin(2 * theta), math.cos(2 * theta)
    c, s = math.cos(SLALOM_ROTATION_RAD), math.sin(SLALOM_ROTATION_RAD)
    n, e = SLALOM_NORTH_RADIUS_M * sn, SLALOM_EAST_RADIUS_M * sn2
    dn, de = SLALOM_NORTH_RADIUS_M * cs, 2 * SLALOM_EAST_RADIUS_M * cs2
    ddn, dde = -SLALOM_NORTH_RADIUS_M * sn, -4 * SLALOM_EAST_RADIUS_M * sn2
    return (START_NORTH_M + c * n + s * e, -s * n + c * e,
            c * dn + s * de, -s * dn + c * de,
            c * ddn + s * dde, -s * ddn + c * dde)


def slalom_phase(t: float) -> str:
    """Label the repeating acceleration, slalom, braking and stop sequence."""
    if not math.isfinite(t) or t < 0:
        raise ValueError("t must be finite and nonnegative")
    phase_t = t % SLALOM_PERIOD_S
    if phase_t < RAMP_S:
        return "ROZPEDZANIE"
    if phase_t < RAMP_S + SLALOM_CRUISE_S:
        return "SLALOM"
    if phase_t < RAMP_S + SLALOM_CRUISE_S + SLALOM_BRAKE_S:
        return "HAMOWANIE"
    return "POSTOJ"


def slalom_state(t: float, speed: float = 3.0) -> SimState:
    """Smooth figure-eight slalom with periodic braking and no stationary turns.

    ``speed`` caps ground speed, rather than prescribing a constant speed. A
    constant curve-parameter rate naturally slows the car through the bends.
    Half-cosine acceleration/braking ramps keep position, velocity and
    acceleration continuous. Each 43-second cycle advances along the existing
    route; restarting after a stop never resets position or heading.
    """
    slalom_phase(t)  # Validate simulation time consistently with phase labels.
    if not math.isfinite(speed) or not 0 < speed <= 10:
        raise ValueError("speed must be in (0, 10] m/s")
    cycles, phase_t = divmod(t, SLALOM_PERIOD_S)
    brake_start = RAMP_S + SLALOM_CRUISE_S
    brake_end = brake_start + SLALOM_BRAKE_S
    if phase_t < RAMP_S:
        angle = math.pi * phase_t / RAMP_S
        travel = (phase_t - RAMP_S * math.sin(angle) / math.pi) / 2
        rate = (1 - math.cos(angle)) / 2
        rate_derivative = math.pi * math.sin(angle) / (2 * RAMP_S)
    elif phase_t < brake_start:
        travel = phase_t - RAMP_S / 2
        rate, rate_derivative = 1.0, 0.0
    elif phase_t < brake_end:
        brake_t = phase_t - brake_start
        angle = math.pi * brake_t / SLALOM_BRAKE_S
        travel = RAMP_S / 2 + SLALOM_CRUISE_S
        travel += (brake_t + SLALOM_BRAKE_S * math.sin(angle) / math.pi) / 2
        rate = (1 + math.cos(angle)) / 2
        rate_derivative = -math.pi * math.sin(angle) / (2 * SLALOM_BRAKE_S)
    else:
        travel, rate, rate_derivative = SLALOM_TRAVEL_S, 0.0, 0.0
    omega = speed / SLALOM_MAX_DERIVATIVE_M
    theta = omega * (cycles * SLALOM_TRAVEL_S + travel)
    theta_dot, theta_ddot = omega * rate, omega * rate_derivative
    n, e, dn, de, ddn, dde = slalom_geometry(theta)
    return SimState(n, e, dn * theta_dot, de * theta_dot,
                    ddn * theta_dot ** 2 + dn * theta_ddot,
                    dde * theta_dot ** 2 + de * theta_ddot,
                    math.atan2(de, dn) % (2 * math.pi))


def circle_state(t: float, speed: float = 3.0) -> SimState:
    """Circle centred at ENU (15, 2), starting northbound at ENU (0, 2).

    A half-cosine ramp gives continuous position, velocity and acceleration.
    ``t`` is Gazebo simulation time, not elapsed wall time.
    """
    if not math.isfinite(t) or not math.isfinite(speed) or t < 0 or not 0 < speed <= 3:
        raise ValueError("t must be nonnegative and speed in (0, 3] m/s")
    if t < RAMP_S:
        phase = math.pi * t / RAMP_S
        velocity = speed * (1 - math.cos(phase)) / 2
        acceleration = speed * math.pi * math.sin(phase) / (2 * RAMP_S)
        distance = speed * (t - RAMP_S * math.sin(phase) / math.pi) / 2
    else:
        velocity, acceleration = speed, 0.0
        distance = speed * (t - RAMP_S / 2)
    heading = distance / RADIUS_M
    sn, cs = math.sin(heading), math.cos(heading)
    centripetal = velocity * velocity / RADIUS_M
    return SimState(
        START_NORTH_M + RADIUS_M * sn, RADIUS_M * (1 - cs),
        velocity * cs, velocity * sn,
        acceleration * cs - centripetal * sn,
        acceleration * sn + centripetal * cs,
        heading % (2 * math.pi),
    )


def _demo_leg(t: float) -> tuple[float, float]:
    if not math.isfinite(t) or t < 0:
        raise ValueError("t must be finite and nonnegative")
    cycle_t = t % DEMO_PERIOD_S
    if cycle_t < DEMO_HALF_PERIOD_S:
        return cycle_t, 1.0
    return cycle_t - DEMO_HALF_PERIOD_S, -1.0


def demo_phase(t: float) -> str:
    """Human-readable phase label for the repeatable 38-second manoeuvre."""
    leg_t, _ = _demo_leg(t)
    if leg_t < RAMP_S:
        return "ROZPEDZANIE"
    if leg_t < RAMP_S + DEMO_CRUISE_S:
        return "JAZDA"
    if leg_t < RAMP_S + DEMO_CRUISE_S + DEMO_BRAKE_S:
        return "HAMOWANIE"
    if leg_t < DEMO_HALF_PERIOD_S - DEMO_TURN_S:
        return "POSTOJ"
    return "ZMIANA_KIERUNKU"


def demo_state(t: float, speed: float = 3.0) -> SimState:
    """Drive, brake, stop and turn around on the existing circular road.

    Each 19-second leg accelerates for 4 seconds, cruises for 8, brakes for
    2, holds for 3 and turns its heading through 180 degrees while stationary
    for 2. The next leg retraces the same arc. At 3 m/s the car travels 33 m
    along the road before reversing. Position, velocity and acceleration are
    continuous, including the repeat boundary. This is a kinematic target,
    so the stationary heading change does not model vehicle tyre dynamics.
    """
    leg_t, direction = _demo_leg(t)
    if not math.isfinite(speed) or not 0 < speed <= 3:
        raise ValueError("speed must be in (0, 3] m/s")
    brake_start = RAMP_S + DEMO_CRUISE_S
    brake_end = brake_start + DEMO_BRAKE_S
    leg_distance = speed * (RAMP_S / 2 + DEMO_CRUISE_S + DEMO_BRAKE_S / 2)

    if leg_t < RAMP_S:
        angle = math.pi * leg_t / RAMP_S
        velocity = speed * (1 - math.cos(angle)) / 2
        acceleration = speed * math.pi * math.sin(angle) / (2 * RAMP_S)
        distance = speed * (leg_t - RAMP_S * math.sin(angle) / math.pi) / 2
    elif leg_t < brake_start:
        distance = speed * (leg_t - RAMP_S / 2)
        velocity, acceleration = speed, 0.0
    elif leg_t < brake_end:
        brake_t = leg_t - brake_start
        angle = math.pi * brake_t / DEMO_BRAKE_S
        velocity = speed * (1 + math.cos(angle)) / 2
        acceleration = -speed * math.pi * math.sin(angle) / (2 * DEMO_BRAKE_S)
        distance = speed * (RAMP_S / 2 + DEMO_CRUISE_S)
        distance += speed * (brake_t + DEMO_BRAKE_S * math.sin(angle) / math.pi) / 2
    else:
        distance, velocity, acceleration = leg_distance, 0.0, 0.0

    road_distance = distance if direction > 0 else leg_distance - distance
    road_angle = road_distance / RADIUS_M
    sn, cs = math.sin(road_angle), math.cos(road_angle)
    signed_velocity, signed_acceleration = direction * velocity, direction * acceleration
    centripetal = velocity * velocity / RADIUS_M
    heading = road_angle + (math.pi if direction < 0 else 0.0)
    turn_start = DEMO_HALF_PERIOD_S - DEMO_TURN_S
    if leg_t >= turn_start:
        turn_angle = math.pi * (leg_t - turn_start) / DEMO_TURN_S
        heading += math.pi * (1 - math.cos(turn_angle)) / 2
    return SimState(
        START_NORTH_M + RADIUS_M * sn, RADIUS_M * (1 - cs),
        signed_velocity * cs, signed_velocity * sn,
        signed_acceleration * cs - centripetal * sn,
        signed_acceleration * sn + centripetal * cs,
        heading % (2 * math.pi),
    )
