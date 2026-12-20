"""Pan/tilt controller (hardware-free: testable on any PC).

- Converts image error to ANGULAR error (uses the camera field of view)
- Central dead zone: the camera stays still inside it
- Corrects a fraction of the error per image (GAIN), with a maximum step (MAX_STEP_DEG)
- Respects the movement limits of each axis
- Target lost: TRACKING -> HOLD (stays still for HOLD_TIME_S) -> HOMING (slowly returns to 0,0)
"""
from embeddedeye import config

IDLE, TRACKING, HOLD, HOMING = "IDLE", "TRACKING", "HOLD", "HOMING"


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class PanTiltController:
    def __init__(self, pan_limits=(-60.0, 60.0), tilt_limits=(-30.0, 30.0)):
        self.pan_limits, self.tilt_limits = pan_limits, tilt_limits
        self.pan = 0.0     # degrees relative to the initial position (+ = right)
        self.tilt = 0.0    # degrees relative to the initial position (+ = up)
        self.state = IDLE
        self._last_seen = None
        self._last_time = None

    def _step(self, err_deg):
        if err_deg == 0.0:
            return 0.0
        return _clamp(config.GAIN * err_deg, -config.MAX_STEP_DEG, config.MAX_STEP_DEG)

    def update(self, target, now, active=True):
        """target: (ex, ey) of the target, or None if no target is present.
        Return (pan_deg, tilt_deg, state)."""
        dt = 0.0 if self._last_time is None else max(0.0, now - self._last_time)
        self._last_time = now
        if not active:
            self.state = IDLE
            return self.pan, self.tilt, self.state

        if target is not None:
            ex, ey = target
            self._last_seen = now
            self.state = TRACKING
            ex = 0.0 if abs(ex) < config.DEAD_ZONE else ex
            ey = 0.0 if abs(ey) < config.DEAD_ZONE else ey
            # target to the right (ex>0) -> pan +; target up (ey<0) -> tilt +
            self.pan = _clamp(self.pan + self._step(ex * config.HFOV_DEG / 2), *self.pan_limits)
            self.tilt = _clamp(self.tilt + self._step(-ey * config.VFOV_DEG / 2), *self.tilt_limits)
        elif self._last_seen is not None and now - self._last_seen < config.HOLD_TIME_S:
            self.state = HOLD
        else:
            self.state = HOMING
            s = config.HOME_SPEED_DEG_S * dt
            self.pan -= _clamp(self.pan, -s, s)
            self.tilt -= _clamp(self.tilt, -s, s)
        return self.pan, self.tilt, self.state

    def reset(self):
        self.pan = self.tilt = 0.0
        self._last_seen = None
        self.state = IDLE
