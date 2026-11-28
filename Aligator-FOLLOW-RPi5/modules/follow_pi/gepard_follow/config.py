"""Strict configuration; loading never connects to the aircraft."""
from dataclasses import dataclass, field, fields
import math
import tomllib

from .geofence import WorkAreaConfig


@dataclass(frozen=True)
class Config:
    endpoint: str = "tcp:127.0.0.1:5772"
    baud: int = 115200
    source_system: int = 42
    source_component: int = 191
    fc_system: int = 1
    fc_component: int = 1
    bind_host: str = "127.0.0.1"
    bind_port: int = 15151
    target_id: str = "car-1"
    max_age_s: float = 0.3
    max_future_skew_s: float = 0.02
    max_speed_mps: float = 3.0
    max_acceleration_mps2: float = 30.0
    heartbeat_timeout_s: float = 2.5
    telemetry_timeout_s: float = 1.0
    hold_retry_s: float = 0.5
    startup_timeout_s: float = 20.0
    publish_hz: float = 10.0
    control_hz: float = 50.0
    log_dir: str = "logs"
    expected_params: dict | None = None
    work_area: WorkAreaConfig = field(default_factory=WorkAreaConfig)


SECTIONS = {
    "mavlink": {"endpoint", "baud", "source_system", "source_component", "fc_system", "fc_component"},
    "source": {"bind_host", "bind_port", "target_id", "max_age_s", "max_future_skew_s", "max_speed_mps", "max_acceleration_mps2"},
    "safety": {"heartbeat_timeout_s", "telemetry_timeout_s", "hold_retry_s", "startup_timeout_s"},
    "runtime": {"publish_hz", "control_hz", "log_dir"},
}


def load_config(path):
    with open(path, "rb") as file:
        raw = tomllib.load(file)
    unknown = set(raw) - set(SECTIONS) - {"fc_parameters", "work_area"}
    if unknown:
        raise ValueError(f"Unknown config sections: {sorted(unknown)}")
    values = {}
    for section, allowed in SECTIONS.items():
        table = raw.get(section, {})
        if not isinstance(table, dict) or set(table) - allowed:
            raise ValueError(f"Unknown keys or invalid table [{section}]")
        values.update(table)
    area = raw.get("work_area", {})
    if not isinstance(area, dict) or set(area) - {f.name for f in fields(WorkAreaConfig)}:
        raise ValueError("Unknown keys or invalid table [work_area]")
    if area.get("enabled") is True and not {
            "origin_lat_deg", "origin_lon_deg", "north_min_m", "north_max_m",
            "east_min_m", "east_max_m"} <= set(area):
        raise ValueError("Enabled [work_area] requires explicit origin and all four bounds")
    values["work_area"] = WorkAreaConfig(**area)
    params = raw.get("fc_parameters")
    mandatory = {"FOLL_ENABLE", "FOLL_SYSID", "FOLL_OFS_TYPE", "FOLL_OFS_X", "FOLL_OFS_Y", "FOLL_OFS_Z", "FOLL_ALT_TYPE", "FOLL_TIMEOUT"}
    if not isinstance(params, dict) or not mandatory <= set(params):
        raise ValueError("[fc_parameters] must specify enable, sysid, offset type/XYZ, altitude type and timeout")
    for name, value in params.items():
        if not name.startswith("FOLL_") or type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"Invalid FC parameter {name}")
    values["expected_params"] = params
    cfg = Config(**values)
    for key in ("baud", "bind_port", "source_system", "source_component", "fc_system", "fc_component"):
        val = getattr(cfg, key)
        if type(val) is not int or val < 1:
            raise ValueError(f"{key} must be a positive integer")
    if cfg.bind_port > 65535 or any(getattr(cfg, k) > 255 for k in ("source_system", "source_component", "fc_system", "fc_component")):
        raise ValueError("Port or MAVLink ID out of range")
    if cfg.source_system == cfg.fc_system:
        raise ValueError("Virtual target sysid must differ from FC sysid")
    if cfg.bind_host != "127.0.0.1":
        raise ValueError("Target input must use 127.0.0.1: timestamps require the same host/clock")
    for key in ("endpoint", "target_id", "log_dir"):
        if not isinstance(getattr(cfg, key), str) or not getattr(cfg, key).strip():
            raise ValueError(f"{key} must be nonempty")
    for key in ("max_age_s", "max_speed_mps", "max_acceleration_mps2", "heartbeat_timeout_s", "telemetry_timeout_s", "hold_retry_s", "startup_timeout_s", "publish_hz", "control_hz"):
        val = getattr(cfg, key)
        if type(val) not in (int, float) or not math.isfinite(val) or val <= 0:
            raise ValueError(f"{key} must be finite and positive")
    if type(cfg.max_future_skew_s) not in (int, float) or not math.isfinite(cfg.max_future_skew_s) or not 0 <= cfg.max_future_skew_s <= cfg.max_age_s:
        raise ValueError("Invalid max_future_skew_s")
    if not 1 <= cfg.publish_hz <= 50 or not cfg.publish_hz <= cfg.control_hz <= 200:
        raise ValueError("Expected 1 <= publish_hz <= control_hz <= 200; publish_hz <= 50")
    if cfg.heartbeat_timeout_s > 2.5:
        raise ValueError("heartbeat_timeout_s cannot exceed transport's 2.5 s limit")
    if params["FOLL_ENABLE"] != 1 or params["FOLL_SYSID"] != cfg.source_system:
        raise ValueError("FC must enable FOLLOW and follow the configured source_system")
    if params["FOLL_ALT_TYPE"] != 0:
        raise ValueError("This version uses absolute AMSL altitude: FOLL_ALT_TYPE must be 0")
    if params["FOLL_OFS_TYPE"] not in (0, 1):
        raise ValueError("FOLL_OFS_TYPE must be NED (0) or target heading (1)")
    if not 2.0 / cfg.publish_hz <= params["FOLL_TIMEOUT"] <= 1.0:
        raise ValueError("FOLL_TIMEOUT must cover two publication periods and not exceed 1 s")
    return cfg
