"""Own-aircraft pose at a camera exposure, sampled from a routed local MAVLink feed.

ATTITUDE and GLOBAL_POSITION_INT carry FC boot milliseconds. TIMESYNC matches
that clock to the Pi monotonic clock. Each stream must bracket the exposure.
https://mavlink.io/en/services/timesync.html
"""

from collections import deque
from dataclasses import dataclass
import math
from statistics import median
import threading
import time

from gepard_follow.mavlink_link import ARDUPILOT, COPTER_TYPES
from gepard_vision.synchronization import slerp


# Budżety jakości czasowej [ns], oceniane z pomiaru opóźnień na złożonym torze.
# 250 ms obejmuje cały obraz, 150 ms przerwę między próbkami, 30 ms obieg TIMESYNC.
MAX_EXPOSURE_NS = 250_000_000
MAX_POSE_GAP_NS = 150_000_000
MAX_SYNC_RTT_NS = 30_000_000
# Tożsamość tej odnogi MAVLink. Numery muszą być wolne w lokalnej sieci pojazdu.
# Typów wiadomości i numerów trybów FC nie kalibruje się do mechaniki.
SOURCE_SYSTEM = 44
SOURCE_COMPONENT = 191
_BOOT_ROLLOVER = (1 << 32) * 1_000_000


def _quaternion(roll, pitch, yaw):
    sr, sp, sy = (math.sin(a / 2) for a in (roll, pitch, yaw))
    cr, cp, cy = (math.cos(a / 2) for a in (roll, pitch, yaw))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def _bracket(history, stamp):
    for index in range(len(history) - 1, -1, -1):
        left, value = history[index]
        if left == stamp:
            return value, value, 0.0
        if left < stamp:
            if index + 1 == len(history):
                return None
            right, following = history[index + 1]
            if right - left > MAX_POSE_GAP_NS:
                return None
            return value, following, (stamp - left) / (right - left)
    return None


@dataclass(frozen=True)
class AircraftPose:
    lat_deg: float
    lon_deg: float
    quaternion_frd_to_ned: tuple


class PoseHistory:
    def __init__(self):
        self.offsets = deque(maxlen=8)
        self.positions = deque(maxlen=64)
        self.attitudes = deque(maxlen=64)
        self.heartbeat_ns = None
        self.pending_request = None
        self.clock_resets = 0

    def _offset(self, now):
        # Co najmniej trzy świeże odpowiedzi tworzą medianę przesunięcia zegarów.
        # Stara synchronizacja nie może utrzymywać nowych pomiarów jako ważnych.
        valid = [value for received, value in self.offsets if 0 <= now - received <= 2_000_000_000]
        return round(median(valid)) if len(valid) >= 3 else None

    def ingest(self, msg, now):
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            self.heartbeat_ns = now if msg.autopilot == ARDUPILOT and msg.type in COPTER_TYPES else None
            return
        if kind == "TIMESYNC":
            if self.pending_request is None or msg.ts1 != self.pending_request or msg.tc1 <= 0:
                return
            if (getattr(msg, "target_system", 0) not in (0, SOURCE_SYSTEM) or
                    getattr(msg, "target_component", 0) not in (0, SOURCE_COMPONENT)):
                return
            self.pending_request = None
            if not 0 <= now - msg.ts1 <= MAX_SYNC_RTT_NS:
                return
            # Połowa obiegu przybliża moment odpowiedzi FC na zegarze hosta.
            # Ograniczenie RTT wyżej ogranicza błąd przy nierównej drodze pakietów.
            offset = (now + msg.ts1) // 2 - msg.tc1
            if self.offsets and abs(self.offsets[-1][1] - offset) > MAX_SYNC_RTT_NS:
                self.clock_resets += 1
                self.offsets.clear()
                self.positions.clear()
                self.attitudes.clear()
            self.offsets.append((now, offset))
            return
        if kind not in ("ATTITUDE", "GLOBAL_POSITION_INT"):
            return
        offset = self._offset(now)
        if offset is None or not 0 <= msg.time_boot_ms < (1 << 32):
            return
        # Resolve the uint32 millisecond rollover against the 64-bit FC clock.
        raw = msg.time_boot_ms * 1_000_000
        remote = raw + round((now - offset - raw) / _BOOT_ROLLOVER) * _BOOT_ROLLOVER
        if not -MAX_SYNC_RTT_NS <= now - (remote + offset) <= MAX_EXPOSURE_NS:
            return
        if kind == "ATTITUDE":
            if not all(math.isfinite(a) for a in (msg.roll, msg.pitch, msg.yaw)):
                return
            value = _quaternion(msg.roll, msg.pitch, msg.yaw)
            history = self.attitudes
        else:
            lat, lon = msg.lat / 1e7, msg.lon / 1e7
            if not -85 <= lat <= 85 or not -180 <= lon <= 180 or (lat == 0 and lon == 0):
                return
            value = (lat, lon)
            history = self.positions
        if not history or remote > history[-1][0]:
            history.append((remote, value))

    def at(self, exposure, now):
        if (self.heartbeat_ns is None or not 0 <= now - self.heartbeat_ns <= 2_500_000_000 or
                not 0 <= now - exposure <= MAX_EXPOSURE_NS):
            return None
        offset = self._offset(now)
        if offset is None:
            return None
        # Każdy strumień musi niezależnie obejmować żądany czas ekspozycji.
        # Brak prawej próbki pozostawia wynik pusty do czasu jej otrzymania.
        position = _bracket(self.positions, exposure - offset)
        attitude = _bracket(self.attitudes, exposure - offset)
        if position is None or attitude is None:
            return None
        (lat1, lon1), (lat2, lon2), part = position
        lon = lon1 + part * math.remainder(lon2 - lon1, 360.0)
        return AircraftPose(lat1 + part * (lat2 - lat1), math.remainder(lon, 360.0), slerp(*attitude))

    def streams_ready(self, now):
        offset = self._offset(now)
        return (offset is not None and self.heartbeat_ns is not None
                and 0 <= now - self.heartbeat_ns <= 2_500_000_000
                and all(len(stream) >= 2 and -MAX_SYNC_RTT_NS <= now - (stream[-1][0] + offset) <= MAX_POSE_GAP_NS
                        for stream in (self.attitudes, self.positions)))


class PoseReceiver:
    """Only clock and telemetry interval requests go to the FC from this socket."""

    def __init__(self, port, fc_system=1, fc_component=1):
        if not 1 <= port <= 65535 or fc_system == SOURCE_SYSTEM:
            raise ValueError("invalid routed pose port or conflicting MAVLink system ID")
        self.port = port
        self.fc_system = fc_system
        self.fc_component = fc_component
        self.history = PoseHistory()
        self.condition = threading.Condition()
        self.stopping = threading.Event()
        self.error = None

    def __enter__(self):
        from pymavlink import mavutil
        self.link = mavutil.mavlink_connection(f"udpin:127.0.0.1:{self.port}",
                source_system=SOURCE_SYSTEM, source_component=SOURCE_COMPONENT,
                dialect="ardupilotmega", autoreconnect=False)
        self.worker = threading.Thread(target=self._receive, name="gepard-pi-pose", daemon=True)
        self.worker.start()
        return self

    def _receive(self):
        next_sync = next_rates = 0
        started = time.monotonic_ns()
        last_ready = None
        try:
            while not self.stopping.is_set():
                msg = self.link.recv_match(blocking=True, timeout=.015)
                now = time.monotonic_ns()
                if msg and (msg.get_srcSystem(), msg.get_srcComponent()) == (self.fc_system, self.fc_component):
                    with self.condition:
                        clock_resets = self.history.clock_resets
                        self.history.ingest(msg, now)
                        if last_ready is not None and self.history.clock_resets != clock_resets:
                            raise RuntimeError("FC clock discontinuity after acquiring pose; restart explicitly")
                        self.condition.notify_all()
                # 20 s jest budżetem pierwszego połączenia, a 2,5 s limitem
                # utraty gotowych strumieni. Późniejszy powrót FC wymaga restartu.
                if self.history.streams_ready(now):
                    last_ready = now
                elif last_ready is not None and now - last_ready > 2_500_000_000:
                    raise RuntimeError("lost FC heartbeat, synchronized clock or pose streams; restart explicitly")
                elif last_ready is None and now - started > 20_000_000_000:
                    raise RuntimeError("startup timed out waiting for routed FC heartbeat, TIMESYNC and 20 Hz pose")
                heartbeat = self.history.heartbeat_ns
                if heartbeat is None or now - heartbeat > 2_500_000_000:
                    continue
                if now >= next_sync:
                    self.history.pending_request = now
                    self.link.mav.timesync_send(0, now)
                    next_sync = now + 250_000_000
                if now >= next_rates:
                    # MAV_CMD_SET_MESSAGE_INTERVAL (511), żądany okres 50 000 µs.
                    # ID 30 i 33 to ATTITUDE i GLOBAL_POSITION_INT w MAVLink.
                    for msg_id in (30, 33):
                        self.link.mav.command_long_send(self.fc_system, self.fc_component,
                            511, 0, msg_id, 50_000, 0, 0, 0, 0, 0)
                    next_rates = now + 10_000_000_000
        except Exception as exc:
            with self.condition:
                self.error = exc
                self.condition.notify_all()

    def at(self, exposure):
        # Wait for the second bracket, while leaving time for UDP publication.
        deadline = exposure + MAX_EXPOSURE_NS - 10_000_000
        with self.condition:
            while True:
                if self.error is not None:
                    raise RuntimeError(f"pose receiver stopped: {self.error}") from self.error
                now = time.monotonic_ns()
                result = self.history.at(exposure, now)
                if result is not None or now >= deadline:
                    return result
                self.condition.wait((deadline - now) / 1e9)

    def check_health(self):
        with self.condition:
            if self.error is not None:
                raise RuntimeError(f"pose receiver stopped: {self.error}") from self.error

    def __exit__(self, *exc):
        self.stopping.set()
        self.worker.join()
        self.link.close()
