"""Image-centred terminal landing supervised by fresh flight-controller state.

Only measured camera vectors and FC attitude/velocity enter this controller.
It never receives simulation positions, arms, disarms, or declares touchdown
from a timer. ArduPilot remains responsible for its attitude and landing loops.
"""

from dataclasses import dataclass
import math

from gepard_landing.rtl_policy import BRAKE, LAND, RTL, ModeRequest, RtlLandingPolicy, RtlPolicyConfig


# Stałe protokołu ArduCopter/MAVLink. Są identyfikatorami stanów, bez jednostek.
GUIDED = 4
ON_GROUND, IN_AIR = 1, 2


@dataclass(frozen=True)
class TerminalConfig:
    # [terminal] w config/landing.toml nadpisuje wybrane pola poniżej.
    # Pominięte pola przyjmują te wartości; jednostki i pomiary opisuje KALIBRACJA.md.
    enabled: bool = False
    # Odległość pionowa początku BODY_FRD od planszy [m] w lokalnej osi NED dół.
    entry_height_m: float = 3.0
    alignment_height_m: float = 1.5
    # Prędkości pionowe [m/s]. Dodatnia składowa NED dół oznacza zniżanie.
    descent_speed_mps: float = .25
    alignment_descent_speed_mps: float = .15
    # Wszystkie bramki wyrównania muszą przejść bez przerwy przez ten czas [s].
    stable_duration_s: float = 2.0
    # Końcowy LAND używa pionowej odległości od soczewki [m]. Obrys obrazu
    # wybiera próg w poniższym przedziale, uwzględniając margines kadru.
    commit_camera_down_m: float = .65
    commit_max_camera_down_m: float = .9
    commit_frame_margin_norm: float = .08
    commit_stable_duration_s: float = .5
    # Includes the FC's contact/settling detector after the short blind descent.
    # It never replaces ON_GROUND; pre-commit loss still aborts after 0.5 s.
    commit_loss_timeout_s: float = 5.0
    commit_max_duration_s: float = 8.0
    # Błąd środka obrazu jako ułamek pełnej szerokości i wysokości, osobno X/Y.
    center_tolerance_norm: float = .04
    # Błąd położenia poziomego dron–plansza [m] oraz prędkości względnej [m/s].
    xy_tolerance_m: float = .08
    relative_speed_tolerance_mps: float = .10
    # Największe |roll|, |pitch| [°] i największa składowa prędkości kątowej [°/s].
    tilt_tolerance_deg: float = 4.0
    angular_rate_tolerance_deg_s: float = 3.0
    # Tolerancja pionowej prędkości względnej [m/s] i wysokości wyrównania [m].
    vertical_speed_tolerance_mps: float = .08
    height_tolerance_m: float = .08
    # Wzmocnienia położenie → prędkość [1/s]. W poziomie wynik dodawany jest
    # do oszacowanej prędkości platformy, następnie ograniczany poniższymi limitami.
    horizontal_kp: float = .8
    vertical_kp: float = .7
    # Stała czasowa filtru prędkości platformy [s]. Większa bardziej wygładza
    # pochodną pomiaru, ale zwiększa opóźnienie reakcji na zmianę ruchu platformy.
    velocity_filter_tau_s: float = .6
    # Ograniczenie normy żądanej prędkości N/E [m/s] i tempa jej zmiany [m/s²].
    max_horizontal_speed_mps: float = 1.5
    max_horizontal_accel_mps2: float = .4
    # Dopuszczalny wiek postawy/pozycji oraz stanu kontaktu z ziemią [s].
    telemetry_timeout_s: float = .25
    landed_timeout_s: float = .5

    def __post_init__(self):
        if type(self.enabled) is not bool:
            raise ValueError("terminal.enabled must be a boolean")
        # Zakresy walidatora określają akceptowany profil tej implementacji.
        # Wpis poza zakresem przerywa wczytanie konfiguracji przed lotem.
        limits = {
            "entry_height_m": (1, 3), "alignment_height_m": (1, 2),
            "descent_speed_mps": (.05, .3), "alignment_descent_speed_mps": (.05, .3),
            "stable_duration_s": (1, 5), "commit_camera_down_m": (.5, .8),
            "commit_max_camera_down_m": (.65, .9), "commit_frame_margin_norm": (.04, .12),
            "commit_stable_duration_s": (.3, 2), "commit_loss_timeout_s": (2, 5),
            "commit_max_duration_s": (3, 10), "center_tolerance_norm": (.01, .08),
            "xy_tolerance_m": (.02, .15), "relative_speed_tolerance_mps": (.03, .2),
            "tilt_tolerance_deg": (1, 6), "angular_rate_tolerance_deg_s": (1, 6),
            "vertical_speed_tolerance_mps": (.02, .15), "height_tolerance_m": (.03, .15),
            "horizontal_kp": (.1, 2), "vertical_kp": (.1, 2),
            "velocity_filter_tau_s": (.1, 2), "max_horizontal_speed_mps": (.2, 1.5),
            "max_horizontal_accel_mps2": (.1, 1), "telemetry_timeout_s": (.05, .25),
            "landed_timeout_s": (.2, .5),
        }
        for name, (low, high) in limits.items():
            value = getattr(self, name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or not low <= value <= high):
                raise ValueError(f"terminal.{name} must be {low}..{high}")
        if self.entry_height_m < self.alignment_height_m + self.height_tolerance_m:
            raise ValueError("terminal entry height must exceed alignment height and tolerance")
        if self.commit_camera_down_m >= self.alignment_height_m - self.height_tolerance_m:
            raise ValueError("terminal commit height must be below alignment height")
        if not self.commit_camera_down_m <= self.commit_max_camera_down_m < self.alignment_height_m - self.height_tolerance_m:
            raise ValueError("adaptive commit cap must lie between base commit and alignment height")
        if self.commit_max_duration_s <= self.commit_loss_timeout_s:
            raise ValueError("terminal maximum commit duration must exceed its loss timeout")


def _fresh(stamp, now_ns, seconds):
    return type(stamp) is int and 0 <= now_ns - stamp <= seconds * 1e9


def _fc_elapsed_s(current, previous):
    if any(type(value) is not int or not 0 <= value <= 0xffffffff for value in (current, previous)):
        return None
    elapsed_ms = (current - previous) % 2**32
    return elapsed_ms / 1000.0 if elapsed_ms < 2**31 else None


def _finite_vector(values, size=3):
    return (isinstance(values, (tuple, list)) and len(values) == size
            and all(not isinstance(v, bool) and isinstance(v, (int, float))
                    and math.isfinite(v) for v in values))


def _rotate(vector, attitude):
    """Body FRD to local NED, using the FC's aerospace Euler convention."""
    cr, sr = math.cos(attitude.roll_rad), math.sin(attitude.roll_rad)
    cp, sp = math.cos(attitude.pitch_rad), math.sin(attitude.pitch_rad)
    cy, sy = math.cos(attitude.yaw_rad), math.sin(attitude.yaw_rad)
    x, y, z = vector
    return (cp * cy * x + (sr * sp * cy - cr * sy) * y + (cr * sp * cy + sr * sy) * z,
            cp * sy * x + (sr * sp * sy + cr * cy) * y + (cr * sp * sy - sr * cy) * z,
            -sp * x + sr * cp * y + cr * cp * z)


class CenteringLandingPolicy(RtlLandingPolicy):
    """RTL -> LAND -> GUIDED centring/descent -> LAND touchdown.

    ``target`` is a LandingMeasurement corresponding to an actually published
    ``published_capture_ns``. New captures update the target-motion estimate;
    duplicate loop ticks never manufacture another observation. The public
    velocity property is non-None only with a confirmed GUIDED heartbeat and
    currently fresh vision/telemetry. The caller must repeat transport guards.
    """

    _REQUEST_STATES = ("ALIGN_REQUESTED", "COMMIT_REQUESTED")
    _TERMINAL_STATES = ("ALIGN_REQUESTED", "ALIGN", "DESCEND", "COMMIT_REQUESTED", "COMMIT", "LANDED")

    def __init__(self, config=RtlPolicyConfig(), terminal=TerminalConfig(),
                 camera_offset_body_m=(0.0, 0.0, .15)):
        if terminal.enabled and not config.enabled:
            raise ValueError("terminal landing requires the RTL policy to be enabled")
        if not _finite_vector(camera_offset_body_m) or any(abs(v) > 5 for v in camera_offset_body_m):
            raise ValueError("camera translation must be a finite FRD vector within 5 m")
        self.terminal = terminal
        self.camera_offset_body_m = tuple(camera_offset_body_m)
        super().__init__(config)

    def reset(self):
        super().reset()
        self.velocity_ned_mps = None
        self.relative_ned_m = None
        self.camera_down_m = self.height_m = None
        self.platform_velocity_ned_mps = None
        self.relative_speed_mps = None
        self.image_center_error_norm = None
        self.image_bounds_norm = self.image_margin_norm = None
        self.commit_threshold_m = self.terminal.commit_camera_down_m
        self.tilt_deg = self.angular_rate_deg_s = self.vertical_speed_mps = None
        self.attitude_deg = self.angular_rates_deg_s = None
        self.alignment_height_m = self.terminal.alignment_height_m
        self.stability_gates = {}
        self.stable_horizontal = self.stable_alignment = False
        self.stable_for_s = self.commit_stable_for_s = 0.0
        self.commit_start_ns = None
        self.commit_start_fc_boot_ms = self.last_visual_fc_boot_ms = None
        self.commit_visual_age_s = None
        self.observed_in_air = False
        self._measurement_ns = None
        self._sample_time_ns = None
        self._uses_sample_clock = None
        self._previous_relative = None
        self._stable_since_ns = self._commit_stable_since_ns = None
        self._last_velocity_ns = None
        self._previous_velocity = None
        self._full_marker = False

    def snapshot(self):
        result = super().snapshot()
        result["terminal_enabled"] = self.terminal.enabled
        result.update({name: getattr(self, name) for name in (
            "height_m", "camera_down_m", "relative_ned_m", "platform_velocity_ned_mps",
            "relative_speed_mps", "image_center_error_norm", "image_bounds_norm", "image_margin_norm",
            "commit_threshold_m", "tilt_deg", "angular_rate_deg_s",
            "vertical_speed_mps", "alignment_height_m", "stable_horizontal", "stable_alignment",
            "attitude_deg", "angular_rates_deg_s",
            "stable_for_s", "commit_stable_for_s", "velocity_ned_mps", "commit_start_ns",
            "commit_start_fc_boot_ms", "last_visual_fc_boot_ms", "commit_visual_age_s",
            "observed_in_air", "stability_gates")})
        return result

    def can_publish(self, *, armed, mode, image_bounds_norm=None):
        if not self.terminal.enabled or self.state not in self._TERMINAL_STATES:
            return super().can_publish(armed=armed, mode=mode, image_bounds_norm=image_bounds_norm)
        modes = {"ALIGN_REQUESTED": (LAND, GUIDED), "ALIGN": (GUIDED,), "DESCEND": (GUIDED,),
                 "COMMIT_REQUESTED": (GUIDED, LAND), "COMMIT": (LAND,), "LANDED": ()}
        return bool(armed and mode in modes[self.state])

    def _telemetry_ready(self, status, now_ns):
        if status is None:
            return False
        attitude, position = getattr(status, "attitude", None), getattr(status, "position", None)
        boot_ms = getattr(status, "attitude_boot_ms", None)
        if not (attitude is not None and position is not None
                and type(boot_ms) is int and 0 <= boot_ms <= 0xffffffff
                and _fresh(getattr(status, "attitude_ns", None), now_ns, self.terminal.telemetry_timeout_s)
                and _fresh(getattr(status, "position_ns", None), now_ns, self.terminal.telemetry_timeout_s)
                and _fresh(getattr(status, "landed_state_ns", None), now_ns, self.terminal.landed_timeout_s)
                and getattr(status, "landed_state", None) in (ON_GROUND, IN_AIR, 3, 4)):
            return False
        return (_finite_vector((attitude.roll_rad, attitude.pitch_rad, attitude.yaw_rad))
                and _finite_vector(attitude.angular_velocity_body_rps)
                and _finite_vector(position.velocity_ned_mps))

    def _measurement(self, target, capture_ns, status, now_ns):
        if (target is None or capture_ns is None
                or getattr(target, "capture_mono_ns", None) != capture_ns
                or not _fresh(capture_ns, now_ns, .25)
                or self._measurement_ns is not None and capture_ns <= self._measurement_ns):
            return
        sensor_ns = getattr(target, "sample_time_ns", None)
        uses_sample_clock = sensor_ns is not None
        sample_ns = sensor_ns if uses_sample_clock else capture_ns
        # Exposure time has its own domain in simulation (and may on hardware).
        # Only differences in that clock measure physical target velocity; the
        # host capture clock above continues to bound freshness and all dwell.
        if (type(sample_ns) is not int or sample_ns < 0
                or self._uses_sample_clock is not None and uses_sample_clock != self._uses_sample_clock
                or self._sample_time_ns is not None and sample_ns <= self._sample_time_ns):
            return
        vector, bounds = getattr(target, "position_body_m", None), getattr(target, "image_bounds_norm", None)
        if not _finite_vector(vector) or vector[2] <= 0 or not _finite_vector(bounds, 4):
            return
        left, top, right, bottom = bounds
        if not (0 <= left < right <= 1 and 0 <= top < bottom <= 1):
            return
        # Wektor obserwacji zaczyna się w soczewce. Tylko obliczenia własnego
        # centrowania dodają lever arm; wysyłany LANDING_TARGET zachowuje swój kontrakt.
        relative = _rotate(tuple(v + offset for v, offset in zip(vector, self.camera_offset_body_m)),
                           status.attitude)
        camera_down = _rotate(vector, status.attitude)[2]
        if relative[2] <= 0 or camera_down <= 0:
            return
        velocity = status.position.velocity_ned_mps
        if self._measurement_ns is not None and self._previous_relative is not None:
            dt = (sample_ns - self._sample_time_ns) / 1e9
            measured = tuple((v - old) / dt + speed
                             for v, old, speed in zip(relative, self._previous_relative, velocity))
            alpha = dt / (self.terminal.velocity_filter_tau_s + dt)
            self.platform_velocity_ned_mps = tuple(old + alpha * (new - old)
                for old, new in zip(self.platform_velocity_ned_mps, measured))
        else:
            self.platform_velocity_ned_mps = tuple(velocity)
        self._previous_relative = self.relative_ned_m = relative
        self._measurement_ns = capture_ns
        self.last_visual_fc_boot_ms = status.attitude_boot_ms
        self._sample_time_ns = sample_ns
        self._uses_sample_clock = uses_sample_clock
        self.height_m, self.camera_down_m = relative[2], camera_down
        self.image_center_error_norm = ((left + right) / 2 - .5, (top + bottom) / 2 - .5)
        self.image_bounds_norm = tuple(bounds)
        self.image_margin_norm = min(left, top, 1-right, 1-bottom)
        # Project the current measured outline towards the image boundary.
        # This includes marker rotation (a diagonal needs more vertical FOV).
        # It only chooses the final LAND height: no predicted pose is published.
        radius = max(.5-left, right-.5, .5-top, bottom-.5)
        projected_clip_height = 2 * radius * camera_down
        self.commit_threshold_m = max(self.terminal.commit_camera_down_m, min(
            self.terminal.commit_max_camera_down_m,
            projected_clip_height / (1 - 2*self.terminal.commit_frame_margin_norm)))
        # Strict interior bounds distinguish a fully imaged marker from one
        # touching an image border. No synthetic target is used after clipping.
        self._full_marker = 0 < left < right < 1 and 0 < top < bottom < 1

    def _gates(self, status):
        cfg, attitude = self.terminal, status.attitude
        velocity = status.position.velocity_ned_mps
        self.relative_speed_mps = math.hypot(*(v - p for v, p in zip(velocity[:2], self.platform_velocity_ned_mps[:2])))
        self.vertical_speed_mps = abs(velocity[2] - self.platform_velocity_ned_mps[2])
        self.attitude_deg = tuple(math.degrees(v) for v in
                                  (attitude.roll_rad, attitude.pitch_rad, attitude.yaw_rad))
        self.angular_rates_deg_s = tuple(math.degrees(v) for v in attitude.angular_velocity_body_rps)
        self.tilt_deg = math.degrees(max(abs(attitude.roll_rad), abs(attitude.pitch_rad)))
        self.angular_rate_deg_s = math.degrees(max(abs(v) for v in attitude.angular_velocity_body_rps))
        self.stability_gates = {
            "center": max(abs(v) for v in self.image_center_error_norm) <= cfg.center_tolerance_norm,
            "xy": math.hypot(*self.relative_ned_m[:2]) <= cfg.xy_tolerance_m,
            "speed": self.relative_speed_mps <= cfg.relative_speed_tolerance_mps,
            "attitude": self.tilt_deg <= cfg.tilt_tolerance_deg,
            "rates": self.angular_rate_deg_s <= cfg.angular_rate_tolerance_deg_s,
            "vertical": self.vertical_speed_mps <= cfg.vertical_speed_tolerance_mps,
            "height": abs(self.height_m - self.alignment_height_m) <= cfg.height_tolerance_m,
        }
        self.stable_horizontal = all(self.stability_gates[k] for k in ("center", "xy", "speed", "attitude", "rates"))
        self.stable_alignment = all(self.stability_gates.values())

    def _clear_dwell(self):
        self._stable_since_ns = self._commit_stable_since_ns = None
        self.stable_for_s = self.commit_stable_for_s = 0.0

    def _abort(self, reason, now_ns, mode):
        self.velocity_ned_mps = None
        self._clear_dwell()
        self._request(BRAKE, (mode,), now_ns)
        self.reason = reason + "; requesting latched BRAKE"

    def _terminal_request(self, mode, state, predecessor, now_ns):
        self._request(mode, (predecessor,), now_ns)
        self.state = state
        self.velocity_ned_mps = None

    def _emit_request(self, now_ns, parameters_ready):
        if now_ns - self.first_request_ns >= self.config.mode_confirmation_timeout_s * 1e9:
            self.state, self.reason = "ERROR", "terminal mode was not confirmed before timeout"
            self.velocity_ned_mps = None
            return None
        if self.requested_mode != BRAKE and not parameters_ready:
            self.reason = "terminal mode request withheld: landing parameters unavailable"
            return None
        if self.last_request_ns is None or now_ns - self.last_request_ns >= self.config.mode_retry_interval_s * 1e9:
            self.last_request_ns = now_ns
            self.attempts += 1
            return ModeRequest(self.requested_mode, self.allowed_from)
        return None

    def _velocity(self, status, now_ns):
        cfg, relative = self.terminal, self.relative_ned_m
        desired = tuple(p + cfg.horizontal_kp * r
                        for p, r in zip(self.platform_velocity_ned_mps[:2], relative[:2]))
        norm = math.hypot(*desired)
        if norm > cfg.max_horizontal_speed_mps:
            desired = tuple(v * cfg.max_horizontal_speed_mps / norm for v in desired)
        if self._previous_velocity is None:
            self._previous_velocity = tuple(status.position.velocity_ned_mps[:2])
            self._last_velocity_ns = now_ns
        dt = max(0, min(.1, (now_ns - self._last_velocity_ns) / 1e9))
        change = tuple(v - old for v, old in zip(desired, self._previous_velocity))
        length, limit = math.hypot(*change), cfg.max_horizontal_accel_mps2 * dt
        if length > limit:
            desired = tuple(old + dv * limit / length for old, dv in zip(self._previous_velocity, change))
        self._previous_velocity, self._last_velocity_ns = desired, now_ns
        if self.state == "DESCEND":
            down = cfg.descent_speed_mps
        else:
            down = max(-cfg.alignment_descent_speed_mps, min(cfg.alignment_descent_speed_mps,
                cfg.vertical_kp * (self.height_m - self.alignment_height_m)))
            if not self.stable_horizontal:
                down = min(0, down)
        self.velocity_ned_mps = (*desired, down)

    def update(self, now_ns, *, fc_fresh, heartbeat_ns, armed, mode,
               parameters_ready, published_capture_ns=None, target=None, status=None):
        args = dict(fc_fresh=fc_fresh, heartbeat_ns=heartbeat_ns, armed=armed, mode=mode,
                    parameters_ready=parameters_ready, published_capture_ns=published_capture_ns)
        if not self.terminal.enabled:
            return super().update(now_ns, **args)
        self.velocity_ned_mps = None
        if not fc_fresh:
            self._clear_dwell()
            if self.state in self._REQUEST_STATES:
                if now_ns - self.first_request_ns >= self.config.mode_confirmation_timeout_s * 1e9:
                    self.state, self.reason = "ERROR", "terminal mode confirmation timed out with stale FC"
                return None
            return super().update(now_ns, **args)
        if not armed:
            return super().update(now_ns, **args)
        telemetry_ready = self._telemetry_ready(status, now_ns)
        if telemetry_ready and status.landed_state == IN_AIR:
            self.observed_in_air = True
        if self.state not in self._TERMINAL_STATES:
            request = super().update(now_ns, **args)
            if self.state not in ("LAND_REQUESTED", "TRACKING"):
                return request
            if not telemetry_ready:
                self._abort("terminal attitude, velocity or landed-state telemetry stale", now_ns, mode)
                return self._emit_request(now_ns, parameters_ready)
            self._measurement(target, published_capture_ns, status, now_ns)
            if self.relative_ned_m is not None:
                self._gates(status)
            if (self.state == "TRACKING" and self.height_m is not None
                    and self.height_m <= self.terminal.entry_height_m
                    and _fresh(self._measurement_ns, now_ns, .25)):
                self._terminal_request(GUIDED, "ALIGN_REQUESTED", LAND, now_ns)
                self.reason = "approach height reached; requesting early GUIDED braking and centring"
                return self._emit_request(now_ns, parameters_ready)
            return request
        expected = {"ALIGN_REQUESTED": (LAND, GUIDED), "ALIGN": (GUIDED,), "DESCEND": (GUIDED,),
                    "COMMIT_REQUESTED": (GUIDED, LAND), "COMMIT": (LAND,), "LANDED": (LAND,)}
        if mode not in expected[self.state]:
            self._override(mode)
            self._clear_dwell()
            return None
        if self.state == "LANDED":
            return None
        if self.state in self._REQUEST_STATES and mode == self.requested_mode and heartbeat_ns > self.first_request_ns:
            self.confirmed_mode = mode
            if mode == GUIDED:
                self.state, self.reason = "ALIGN", "GUIDED confirmed; centring before descent"
                self._clear_dwell()
                self._previous_velocity = None
            else:
                self.state, self.reason = "COMMIT", "LAND confirmed; completing the final short descent"
                self.commit_start_ns = now_ns
                self.commit_start_fc_boot_ms = getattr(status, "attitude_boot_ms", None)
        if not telemetry_ready:
            self._abort("terminal attitude, velocity or landed-state telemetry stale", now_ns, mode)
            return self._emit_request(now_ns, parameters_ready)
        if (self.state == "COMMIT" and self.observed_in_air and status.landed_state == ON_GROUND
                and status.landed_state_ns > self.commit_start_ns):
            self.state, self.reason = "LANDED", "fresh FC ON_GROUND after flight and terminal LAND"
            return None
        if not parameters_ready:
            self._abort("terminal landing parameter verification lost", now_ns, mode)
            return self._emit_request(now_ns, parameters_ready)
        # An arriving frame must not erase an already expired capture gap.
        if self.state in ("COMMIT_REQUESTED", "COMMIT"):
            # Physical landing/detector time follows the FC clock. A slowed
            # simulator must not consume this budget before its motors settle.
            # Host telemetry freshness above and the hard host deadline below
            # remain independent; missing/frozen telemetry cannot extend LAND.
            self.commit_visual_age_s = _fc_elapsed_s(status.attitude_boot_ms, self.last_visual_fc_boot_ms)
            lost = (self.commit_visual_age_s is None
                    or self.commit_visual_age_s > self.terminal.commit_loss_timeout_s)
        else:
            lost = (self.last_capture_mono_ns is None
                    or now_ns - self.last_capture_mono_ns > self.config.target_loss_timeout_s * 1e9)
        if lost:
            self._abort("terminal camera observation lost", now_ns, mode)
            return self._emit_request(now_ns, parameters_ready)
        if (published_capture_ns is not None and _fresh(published_capture_ns, now_ns, .25)
                and published_capture_ns > self.last_capture_mono_ns):
            self.last_capture_mono_ns = published_capture_ns
            self._measurement(target, published_capture_ns, status, now_ns)
        if self.state == "COMMIT":
            if now_ns - self.commit_start_ns > self.terminal.commit_max_duration_s * 1e9:
                self._abort("terminal LAND did not report ground contact before timeout", now_ns, mode)
                return self._emit_request(now_ns, parameters_ready)
            return None
        if self.state in self._REQUEST_STATES:
            return self._emit_request(now_ns, parameters_ready)
        if self.relative_ned_m is None or not _fresh(self._measurement_ns, now_ns, .25):
            self._clear_dwell()
            if self.state == "DESCEND":
                self.state = "ALIGN"
                self.alignment_height_m = self.height_m
            self.stable_horizontal = self.stable_alignment = False
            self.reason = "waiting for a fresh measured image before GUIDED control"
            return None
        self._gates(status)
        if self.state == "DESCEND" and not self.stable_horizontal:
            self.state, self.reason = "ALIGN", "image or motion gate lost; descent paused for re-centring"
            self.alignment_height_m = self.height_m
            self._clear_dwell()
            self._gates(status)
        if self.state == "ALIGN":
            if self.stable_alignment:
                if self._stable_since_ns is None:
                    self._stable_since_ns = now_ns
                self.stable_for_s = (now_ns - self._stable_since_ns) / 1e9
                if self.stable_for_s >= self.terminal.stable_duration_s:
                    self.state, self.reason = "DESCEND", "centred and stable for the complete dwell; descending"
                    self._commit_stable_since_ns = now_ns
            else:
                self._stable_since_ns, self.stable_for_s = None, 0.0
        if self.state == "DESCEND":
            if self.stable_horizontal:
                if self._commit_stable_since_ns is None:
                    self._commit_stable_since_ns = now_ns
                self.commit_stable_for_s = (now_ns - self._commit_stable_since_ns) / 1e9
            else:
                self._commit_stable_since_ns, self.commit_stable_for_s = None, 0.0
            if (self.camera_down_m <= self.commit_threshold_m and self._full_marker
                    and self.commit_stable_for_s >= self.terminal.commit_stable_duration_s
                    and _fresh(self._measurement_ns, now_ns, .25)):
                self._terminal_request(LAND, "COMMIT_REQUESTED", GUIDED, now_ns)
                self.reason = "fresh full marker centred near ground; requesting final LAND"
                return self._emit_request(now_ns, parameters_ready)
        self._velocity(status, now_ns)
        return None
