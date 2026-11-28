"""Opt-in RTL landing supervision, independent of the image detector.

The policy never requests RTL, arms a vehicle or changes parameters. Its only
requests are LAND after a successfully published exposure and BRAKE after loss.
A request is not confirmation: only a later FC heartbeat confirms a transition.
"""

from dataclasses import dataclass
import math


RTL, LAND, BRAKE = 6, 9, 17


@dataclass(frozen=True)
class RtlPolicyConfig:
    enabled: bool = False
    acquisition_frame_fraction: float = 0.5
    target_loss_timeout_s: float = 0.5
    mode_retry_interval_s: float = 0.5
    mode_confirmation_timeout_s: float = 5.0

    def __post_init__(self):
        if type(self.enabled) is not bool:
            raise ValueError("rtl_policy.enabled must be a boolean")
        fraction = self.acquisition_frame_fraction
        if (isinstance(fraction, bool) or not isinstance(fraction, (int, float))
                or not math.isfinite(fraction) or not 0 < fraction <= 1):
            raise ValueError("rtl_policy.acquisition_frame_fraction must be in (0, 1]")
        limits = (("target_loss_timeout_s", 0.25, 1.0),
                  ("mode_retry_interval_s", 0.1, 1.0),
                  ("mode_confirmation_timeout_s", 1.0, 10.0))
        for name, low, high in limits:
            value = getattr(self, name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or not low <= value <= high):
                raise ValueError(f"rtl_policy.{name} must be {low}..{high}")
        if self.mode_confirmation_timeout_s <= self.mode_retry_interval_s:
            raise ValueError("mode confirmation timeout must exceed retry interval")


@dataclass(frozen=True)
class ModeRequest:
    mode: int
    allowed_from: tuple[int, ...]


class RtlLandingPolicy:
    """One armed flight cycle; HOLD/OVERRIDDEN/ERROR remain latched until disarm.

    ``published_capture_ns`` must come from a successful LANDING_TARGET send,
    never just a detection or a buffered packet. All clocks are host monotonic.
    ``update`` emits bounded requests; the caller rechecks fresh FC telemetry
    immediately before sending, then reports the transport result separately.
    """

    def __init__(self, config=RtlPolicyConfig()):
        self.config = config
        self.reset()

    def reset(self):
        self.state = "IDLE" if self.config.enabled else "DISABLED"
        self.reason = "waiting for armed RTL" if self.config.enabled else "RTL policy disabled"
        self.seen = False
        self.last_capture_mono_ns = None
        self.requested_mode = None
        self.confirmed_mode = None
        self.first_request_ns = None
        self.last_request_ns = None
        self.allowed_from = ()
        self.attempts = 0
        self.last_request_sent = None
        self.last_request_error = None

    def acquisition_qualified(self, image_bounds_norm):
        """Require the whole measured code inside the configured central ROI.

        The image producer supplies normalized bounds from the same exposure
        as PnP. This policy owns the flight cycle; the producer remains stateless.
        """
        if not isinstance(image_bounds_norm, (tuple, list)) or len(image_bounds_norm) != 4:
            return False
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in image_bounds_norm):
            return False
        left, top, right, bottom = image_bounds_norm
        margin = (1 - self.config.acquisition_frame_fraction) / 2
        return margin <= left < right <= 1 - margin and margin <= top < bottom <= 1 - margin

    def can_publish(self, *, armed, mode, image_bounds_norm=None):
        if not self.config.enabled:
            return True
        allowed = armed and ((self.state in ("IDLE", "SEARCHING") and mode == RTL)
                             or (self.state == "LAND_REQUESTED" and mode in (RTL, LAND))
                             or (self.state == "TRACKING" and mode == LAND))
        if allowed and not self.seen and not self.acquisition_qualified(image_bounds_norm):
            self.reason = ("RTL continues: first acquisition needs measured code bounds inside "
                           f"the central {self.config.acquisition_frame_fraction:.0%} of the image")
            return False
        return allowed

    def snapshot(self):
        return {name: getattr(self, name) for name in (
            "state", "reason", "seen", "last_capture_mono_ns", "requested_mode",
            "confirmed_mode", "first_request_ns", "last_request_ns", "attempts",
            "last_request_sent", "last_request_error")}

    def record_request_result(self, sent, reason=None):
        self.last_request_sent = bool(sent)
        self.last_request_error = None if sent else str(reason or "request withheld")

    def _request(self, mode, allowed_from, now_ns):
        self.state = "LAND_REQUESTED" if mode == LAND else "HOLD_REQUESTED"
        self.requested_mode = mode
        self.first_request_ns = now_ns
        self.last_request_ns = None
        self.allowed_from = tuple(allowed_from)
        self.attempts = 0

    def _override(self, mode):
        self.state = "OVERRIDDEN"
        self.reason = f"FC mode {mode} leaves the supervised sequence; operator owns control"
        self.requested_mode = None

    def update(self, now_ns, *, fc_fresh, heartbeat_ns, armed, mode,
               parameters_ready, published_capture_ns=None):
        if not self.config.enabled:
            return None
        # Stale disarmed flags cannot erase an armed-flight latch.
        if not fc_fresh:
            self.reason = "FC heartbeat unavailable, stale, incompatible or RX not drained"
            if (self.state in ("LAND_REQUESTED", "HOLD_REQUESTED")
                    and now_ns - self.first_request_ns >= self.config.mode_confirmation_timeout_s * 1e9):
                self.state = "ERROR"
                self.reason = "requested mode was not confirmed before timeout; FC unavailable"
            return None
        if not armed:
            self.reset()
            self.reason = "disarmed; waiting for the next armed RTL cycle"
            return None
        if self.state in ("OVERRIDDEN", "ERROR"):
            return None
        if self.state == "IDLE":
            if mode != RTL:
                return None
            self.state, self.reason = "SEARCHING", "RTL continues normal descent until a marker is first seen"
        if self.state == "SEARCHING" and mode != RTL:
            self._override(mode)
            return None
        if self.state == "TRACKING" and mode != LAND:
            self._override(mode)
            return None
        if self.state == "HOLD":
            if mode != BRAKE:
                self._override(mode)
            else:
                self.reason = "BRAKE confirmed; target reappearance cannot resume descent"
            return None
        if self.state in ("LAND_REQUESTED", "HOLD_REQUESTED"):
            if mode == self.requested_mode and heartbeat_ns > self.first_request_ns:
                self.confirmed_mode = mode
                self.state = "TRACKING" if mode == LAND else "HOLD"
                self.reason = "LAND confirmed by FC heartbeat" if mode == LAND else "BRAKE confirmed; hold latched"
                if self.state == "HOLD":
                    return None
            elif mode not in self.allowed_from and mode != self.requested_mode:
                self._override(mode)
                return None
        # Check the gap before accepting a returning exposure. Otherwise a
        # delayed loop iteration (or reconnect) could erase an already expired
        # loss timeout by publishing the first returning image.
        if (self.seen and self.state in ("LAND_REQUESTED", "TRACKING")
                and now_ns - self.last_capture_mono_ns > self.config.target_loss_timeout_s * 1e9):
            # No altitude exception: an oversized/clipped marker counts as loss.
            self._request(BRAKE, (RTL, LAND) if self.state == "LAND_REQUESTED" else (LAND,), now_ns)
            self.reason = "previously acquired marker lost; requesting latched BRAKE"
        if (published_capture_ns is not None and self.state in ("SEARCHING", "LAND_REQUESTED", "TRACKING")
                and parameters_ready and type(published_capture_ns) is int
                and 0 <= now_ns - published_capture_ns <= 250_000_000
                and (self.last_capture_mono_ns is None or published_capture_ns > self.last_capture_mono_ns)):
            self.seen = True
            self.last_capture_mono_ns = published_capture_ns
            if self.state == "SEARCHING":
                self._request(LAND, (RTL,), now_ns)
                self.reason = "first fresh exposure published; requesting precision LAND"
        if self.state not in ("LAND_REQUESTED", "HOLD_REQUESTED"):
            return None
        if now_ns - self.first_request_ns >= self.config.mode_confirmation_timeout_s * 1e9:
            self.state = "ERROR"
            self.reason = f"mode {self.requested_mode} not confirmed before timeout; no hold claimed"
            return None
        if self.requested_mode == LAND and not parameters_ready:
            self.reason = "LAND request withheld: landing parameter verification unavailable"
            return None
        if self.last_request_ns is None or now_ns - self.last_request_ns >= self.config.mode_retry_interval_s * 1e9:
            self.last_request_ns = now_ns
            self.attempts += 1
            return ModeRequest(self.requested_mode, self.allowed_from)
        return None
