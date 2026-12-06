"""ROS-free thermal guard with hysteresis for Yantra humanoid missions."""

from dataclasses import dataclass
import math

THERMAL_NORMAL = 'NORMAL'
THERMAL_WARN = 'WARN'
THERMAL_SLOW = 'SLOW'
THERMAL_PAUSED = 'PAUSED'


@dataclass
class ThermalParams:
    """Servo temperature thresholds (Celsius) and speed scaling."""

    enabled: bool = False
    warn_c: float = 60.0
    slow_c: float = 65.0
    pause_c: float = 70.0
    resume_c: float = 58.0
    slow_factor: float = 0.6


class ThermalGuard:
    """Tracks max servo temperature and computes speed scaling / pause hysteresis."""

    def __init__(self, params=None):
        self.p = params or ThermalParams()
        self.state = THERMAL_NORMAL
        self.last_temp_c = None

    @property
    def speed_scale(self) -> float:
        """Current velocity multiplier implied by the active thermal state."""
        if not self.p.enabled:
            return 1.0
        if self.state == THERMAL_PAUSED:
            return 0.0
        if self.state == THERMAL_SLOW:
            return max(0.0, min(1.0, float(self.p.slow_factor)))
        return 1.0

    def update(self, temp_c: float):
        """Feed one max-servo temperature sample (C).

        Returns (state_changed, new_state, speed_scale, should_pause).
        """
        prev_state = self.state
        if not self.p.enabled or temp_c is None or not math.isfinite(temp_c):
            self.state = THERMAL_NORMAL
            return (self.state != prev_state, self.state, 1.0, False)

        self.last_temp_c = float(temp_c)
        t = self.last_temp_c
        p = self.p

        if t >= p.pause_c:
            self.state = THERMAL_PAUSED
        elif self.state == THERMAL_PAUSED:
            if t <= p.resume_c:
                self.state = THERMAL_NORMAL
        elif t >= p.slow_c:
            self.state = THERMAL_SLOW
        elif t >= p.warn_c:
            if self.state != THERMAL_SLOW:
                self.state = THERMAL_WARN
        else:
            if t <= p.resume_c or self.state == THERMAL_WARN:
                self.state = THERMAL_NORMAL

        should_pause = self.state == THERMAL_PAUSED
        return (self.state != prev_state, self.state, self.speed_scale, should_pause)
