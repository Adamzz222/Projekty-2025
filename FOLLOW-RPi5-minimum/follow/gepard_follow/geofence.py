"""Optional horizontal work area; no FC commands or parameter writes.

The guard requests a stop before the rectangle's boundary. Its prediction assumes
the configured horizontal braking deceleration after reaction time, and includes
the age of the received position. This is a conservative planning envelope, not a
replacement for the autopilot's independently configured geofence.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WorkAreaConfig:
    enabled: bool = False
    origin_lat_deg: float = 0.0
    origin_lon_deg: float = 0.0
    north_min_m: float = -100.0
    north_max_m: float = 100.0
    east_min_m: float = -100.0
    east_max_m: float = 100.0
    margin_m: float = 5.0
    reaction_time_s: float = 0.7
    braking_deceleration_mps2: float = 1.5

    def __post_init__(self):
        if type(self.enabled) is not bool:
            raise ValueError("work_area.enabled must be boolean")
        for name, value in vars(self).items():
            if name != "enabled" and (type(value) not in (int, float) or not math.isfinite(value)):
                raise ValueError(f"work_area.{name} must be finite numeric")
        if not -85 <= self.origin_lat_deg <= 85 or not -180 <= self.origin_lon_deg <= 180:
            raise ValueError("work_area origin must have latitude in [-85, 85] and longitude in [-180, 180]")
        if self.margin_m <= 0 or self.reaction_time_s <= 0 or self.braking_deceleration_mps2 <= 0:
            raise ValueError("work_area margin, reaction time and braking deceleration must be positive")
        if (self.north_max_m - self.north_min_m <= 2 * self.margin_m
                or self.east_max_m - self.east_min_m <= 2 * self.margin_m):
            raise ValueError("work_area must have ordered bounds and nonempty interior after margin")
        if any(abs(getattr(self, name)) > 10000 for name in (
                "north_min_m", "north_max_m", "east_min_m", "east_max_m")):
            raise ValueError("work_area local bounds must be within 10 km of the origin")


@dataclass(frozen=True)
class AreaDecision:
    allowed: bool
    reason: str = ""
    clearance_m: float | None = None
    required_clearance_m: float | None = None
    stop_buffer_m: float | None = None
    boundary: str | None = None
    drone_north_m: float | None = None
    drone_east_m: float | None = None
    desired_north_m: float | None = None
    desired_east_m: float | None = None


class WorkAreaGuard:
    def __init__(self, config: WorkAreaConfig):
        self.config = config

    def local_ne(self, lat_deg, lon_deg):
        """Inverse great-circle offset, matching Gepard geo::offsetNE radius."""
        if (type(lat_deg) not in (int, float) or type(lon_deg) not in (int, float)
                or not math.isfinite(lat_deg) or not math.isfinite(lon_deg)
                or not -90 <= lat_deg <= 90 or not -180 <= lon_deg <= 180):
            raise ValueError("invalid geographic position")
        f1, f2 = math.radians(self.config.origin_lat_deg), math.radians(lat_deg)
        df = f2 - f1
        dl = math.remainder(math.radians(lon_deg - self.config.origin_lon_deg), math.tau)
        h = math.sin(df / 2) ** 2 + math.cos(f1) * math.cos(f2) * math.sin(dl / 2) ** 2
        distance = 2 * 6378100.0 * math.asin(math.sqrt(min(1.0, max(0.0, h))))
        bearing = math.atan2(math.sin(dl) * math.cos(f2),
                             math.cos(f1) * math.sin(f2) - math.sin(f1) * math.cos(f2) * math.cos(dl))
        return distance * math.cos(bearing), distance * math.sin(bearing)

    def clearances(self, north, east):
        c = self.config
        return (north - c.north_min_m, c.north_max_m - north,
                east - c.east_min_m, c.east_max_m - east)

    def evaluate(self, position, target, parameters, *, position_age_s=0.0):
        c = self.config
        if not c.enabled:
            return AreaDecision(True)
        if position is None:
            return AreaDecision(False, "work area: own position unavailable")
        try:
            if not math.isfinite(position_age_s) or position_age_s < 0:
                raise ValueError("invalid position age")
            north, east = self.local_ne(position.lat_deg, position.lon_deg)
            vn, ve, vd = position.velocity_ned_mps
            if not all(math.isfinite(v) for v in (vn, ve, vd)):
                raise ValueError("invalid own velocity")
            speed = math.hypot(vn, ve)
            # Project the full-vector stopping distance onto each boundary's
            # normal. Per-axis v^2/(2a) would underestimate diagonal braking.
            horizon = c.reaction_time_s + position_age_s + speed / (2 * c.braking_deceleration_mps2)
            clearances = self.clearances(north, east)
            required = tuple(c.margin_m + max(0.0, v) * horizon for v in (-vn, vn, -ve, ve))
            buffers = tuple(distance - limit for distance, limit in zip(clearances, required))
            index = min(range(4), key=lambda i: buffers[i])
            details = dict(clearance_m=clearances[index], required_clearance_m=required[index],
                           stop_buffer_m=buffers[index], boundary=("south", "north", "west", "east")[index],
                           drone_north_m=north, drone_east_m=east)
            if min(clearances) < 0:
                return AreaDecision(False, "work area: drone outside boundary", **details)
            if buffers[index] <= 0:
                return AreaDecision(False, f"work area: braking reserve at {details['boundary']} boundary", **details)
            if target is not None:
                tn, te = self.local_ne(target.lat_deg, target.lon_deg)
                if min(self.clearances(tn, te)) <= c.margin_m:
                    return AreaDecision(False, "work area: target outside permitted interior", **details)
                ox, oy = parameters["FOLL_OFS_X"], parameters["FOLL_OFS_Y"]
                if parameters["FOLL_OFS_TYPE"] == 1:
                    heading = target.heading_rad
                    if heading is None or not math.isfinite(heading):
                        return AreaDecision(False, "work area: target heading unavailable", **details)
                    ox, oy = (ox * math.cos(heading) - oy * math.sin(heading),
                              ox * math.sin(heading) + oy * math.cos(heading))
                elif parameters["FOLL_OFS_TYPE"] != 0:
                    raise ValueError("invalid FOLLOW offset type")
                if not math.isfinite(ox) or not math.isfinite(oy):
                    raise ValueError("invalid FOLLOW offset")
                dn, de = tn + ox, te + oy
                details.update(desired_north_m=dn, desired_east_m=de)
                if min(self.clearances(dn, de)) <= c.margin_m:
                    return AreaDecision(False, "work area: FOLLOW point outside permitted interior", **details)
            return AreaDecision(True, **details)
        except (ValueError, TypeError, AttributeError, KeyError, OverflowError) as exc:
            return AreaDecision(False, f"work area: invalid input ({exc})")
