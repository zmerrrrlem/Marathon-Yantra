"""ROS-free fall detection logic (unit-testable without a ROS install).

Tilt is the angle between the robot's up axis and gravity, computed from the IMU
orientation quaternion as acos(1 - 2(x^2 + y^2)). It covers forward, backward and
sideways falls and does NOT depend on heading (yaw), unlike a pitch-only value.

States (values match yantra_msgs/RobotControlState):
  UPRIGHT (CONTROLLABLE=0) -> FALLING (1) -> FALLEN (2) -> UPRIGHT
"""

from dataclasses import dataclass
import math

STATE_UPRIGHT = 0   # RobotControlState.CONTROLLABLE
STATE_FALLING = 1   # RobotControlState.FALLING
STATE_FALLEN = 2    # RobotControlState.FALLEN

STATE_NAMES = {STATE_UPRIGHT: 'UPRIGHT', STATE_FALLING: 'FALLING', STATE_FALLEN: 'FALLEN'}

MAX_DT = 0.1  # s; larger gaps (sim pause, clock jump) are not counted as dwell time


def tilt_from_quaternion(x, y, z, w):
    """Angle (rad) between the body z axis and the world z axis. Heading-independent."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9 or not math.isfinite(norm):
        return None
    x, y = x / norm, y / norm
    c = 1.0 - 2.0 * (x * x + y * y)
    return math.acos(max(-1.0, min(1.0, c)))


@dataclass
class FallParams:
    """Thresholds; angles in degrees, rates in rad/s, times in s."""

    tilt_warn_deg: float = 30.0
    tilt_fall_deg: float = 45.0
    tilt_fallen_deg: float = 70.0
    gyro_fall_rads: float = 4.0     # tipping rate about the horizontal axes
    confirm_time: float = 0.05      # tilt > fall this long -> FALLING
    fallen_time: float = 0.5        # tilt > fallen this long -> FALLEN
    catch_time: float = 0.3         # FALLING but back upright and calm this long -> UPRIGHT
    recover_time: float = 2.0       # FALLEN: upright this long -> UPRIGHT (if auto_recover)
    auto_recover: bool = True


class FallLogic:
    """Feed IMU samples with update(); returns the new state when it changes, else None."""

    def __init__(self, params=None):
        self.p = params or FallParams()
        self.state = STATE_UPRIGHT
        self.tilt_deg = 0.0
        self.gyro_xy = 0.0
        self.last_time = None
        self.last_event = ''
        self._timer = 0.0        # dwell time of the condition that is currently being confirmed
        self._timer_key = None   # which condition the timer belongs to

    def _dwell(self, key, active, dt):
        """Accumulate time while `active` holds continuously; any interruption resets it."""
        if not active:
            if self._timer_key == key:
                self._timer = 0.0
                self._timer_key = None
            return 0.0
        if self._timer_key != key:
            self._timer_key = key
            self._timer = 0.0
        self._timer += dt
        return self._timer

    def _go(self, state, event):
        self.state = state
        self._timer = 0.0
        self._timer_key = None
        self.last_event = event
        return state

    def reset(self):
        """Manual recovery (used when auto_recover is off). Only allowed when upright."""
        if self.state == STATE_FALLEN and self.tilt_deg < self.p.tilt_warn_deg:
            return self._go(STATE_UPRIGHT, 'manual reset: FALLEN -> UPRIGHT')
        return None

    def update(self, qx, qy, qz, qw, gx, gy, now):
        """Process one IMU sample. Returns the new state if it changed, otherwise None."""
        tilt = tilt_from_quaternion(qx, qy, qz, qw)
        if tilt is None:
            return None
        dt = 0.0 if self.last_time is None else now - self.last_time
        self.last_time = now
        dt = min(max(dt, 0.0), MAX_DT)

        p = self.p
        self.tilt_deg = math.degrees(tilt)
        self.gyro_xy = math.hypot(gx, gy)
        t, g = self.tilt_deg, self.gyro_xy

        if self.state == STATE_UPRIGHT:
            if g > p.gyro_fall_rads and t > p.tilt_warn_deg:
                return self._go(STATE_FALLING, 'UPRIGHT -> FALLING: tipping %.1f rad/s at %.0f deg' % (g, t))
            if self._dwell('fall', t > p.tilt_fall_deg, dt) >= p.confirm_time:
                return self._go(STATE_FALLING, 'UPRIGHT -> FALLING: tilt %.0f deg > %.0f' % (t, p.tilt_fall_deg))

        elif self.state == STATE_FALLING:
            if self._dwell('fallen', t > p.tilt_fallen_deg, dt) >= p.fallen_time:
                return self._go(STATE_FALLEN, 'FALLING -> FALLEN: tilt %.0f deg' % t)
            caught = t < p.tilt_warn_deg and g < 0.5 * p.gyro_fall_rads
            if self._dwell('catch', caught, dt) >= p.catch_time:
                return self._go(STATE_UPRIGHT, 'FALLING -> UPRIGHT: caught at %.0f deg' % t)

        elif self.state == STATE_FALLEN:
            # Lying still is NOT recovery: require the robot to actually be upright again
            upright = t < p.tilt_warn_deg
            if self._dwell('recover', upright, dt) >= p.recover_time and p.auto_recover:
                return self._go(STATE_UPRIGHT, 'FALLEN -> UPRIGHT: upright for %.1f s' % p.recover_time)

        return None
