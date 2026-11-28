"""Pure state machine. No reconnection or observation can clear a stop latch."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Decision:
    state: str
    publish: bool = False
    request_hold: bool = False
    reason: str = ""


class Supervisor:
    def __init__(self):
        self.owned_follow = False
        self.ever_ready = False
        self.stop_reason = ""
        self.pilot_takeover = False

    def stop(self, reason):
        self.stop_reason = self.stop_reason or reason

    def step(self, *, target_ok, heartbeat_ok, telemetry_ok, parameters_ok, mode, armed):
        if self.pilot_takeover:
            return Decision("MANUAL", reason="pilot takeover; restart required")
        # LOITER after a stop can acknowledge our own hold request. Other modes
        # or disarming relinquish control even if a fault was already latched.
        pilot_mode_change = mode != 23 and (not self.stop_reason or mode != 5)
        if self.owned_follow and heartbeat_ok and (pilot_mode_change or not armed):
            self.pilot_takeover = True
            return Decision("MANUAL", reason="pilot changed mode or disarmed")
        # READY means the configured virtual source has been accepted before entry.
        if self.ever_ready and heartbeat_ok and mode == 23 and armed:
            self.owned_follow = True
        if self.stop_reason:
            if not self.owned_follow:
                return Decision("STOPPED", reason=self.stop_reason)
            if not heartbeat_ok:
                return Decision("FAILSAFE", reason=self.stop_reason)
            if mode == 23 and armed:
                return Decision("HOLD_REQUESTED", request_hold=True, reason=self.stop_reason)
            return Decision("HOLD" if mode == 5 else "MANUAL", reason=self.stop_reason)
        why = ("FC heartbeat stale" if not heartbeat_ok else
               "FC parameters unverified or changed" if not parameters_ok else
               "FC position stale" if not telemetry_ok else
               "target missing or stale" if not target_ok else "")
        if why:
            if self.owned_follow:
                self.stop(why)
                return self.step(target_ok=target_ok, heartbeat_ok=heartbeat_ok,
                                 telemetry_ok=telemetry_ok, parameters_ok=parameters_ok,
                                 mode=mode, armed=armed)
            return Decision("WAITING", reason=why)
        self.ever_ready = True
        if mode == 23 and armed:
            self.owned_follow = True
        return Decision("FOLLOWING" if self.owned_follow else "READY", publish=True)
