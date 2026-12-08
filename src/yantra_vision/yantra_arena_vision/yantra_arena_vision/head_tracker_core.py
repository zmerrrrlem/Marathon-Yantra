"""ROS-free active head pan/tilt tracker for following arena markers."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

HEAD_CENTERED = 0
HEAD_TRACKING = 1
HEAD_SEARCHING = 2
HEAD_FALL_SAFE = 3

HEAD_STATE_NAMES = {
    HEAD_CENTERED: 'CENTERED',
    HEAD_TRACKING: 'TRACKING',
    HEAD_SEARCHING: 'SEARCHING',
    HEAD_FALL_SAFE: 'FALL_SAFE',
}

# Mirrored from navigator_core / RobotControlState
NAV_WALKING = 2
NAV_APPROACHING_TURN = 3
NAV_TURNING = 4
NAV_COOLDOWN = 5
ROBOT_UNSAFE_STATES = (1, 2, 3)  # FALLING, FALLEN, GETTING_UP


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass
class HeadTrackerParams:
    """Tunable geometry, limits, and smoothing parameters for HeadTrackerCore."""

    cam_height_m: float = 0.52
    trunk_pitch_rad: float = 0.06
    camera_pitch_offset_rad: float = 0.0
    lookahead_dist_m: float = 1.00
    min_track_dist_m: float = 0.15
    pan_min_rad: float = -0.55
    pan_max_rad: float = 0.55
    tilt_min_rad: float = -0.75
    tilt_max_rad: float = 0.25
    diagonal_tilt_margin_rad: float = 0.20
    safe_tilt_rad: float = -0.25
    max_pan_vel_rad_s: float = 0.8
    max_tilt_vel_rad_s: float = 0.6
    deadband_rad: float = 0.035
    lost_timeout_s: float = 0.80
    search_pan_amp_rad: float = 0.40
    search_freq_hz: float = 0.20


def effective_tilt_min(pan: float, p: HeadTrackerParams) -> float:
    """Restrict downward tilt as |pan| grows so the head stays clear of the shoulders."""
    max_pan = max(abs(p.pan_min_rad), abs(p.pan_max_rad), 1e-6)
    pan_frac = min(1.0, abs(pan) / max_pan)
    return min(p.tilt_max_rad, p.tilt_min_rad + p.diagonal_tilt_margin_rad * pan_frac)


def compute_look_angles(
    dx: float, dy: float, p: HeadTrackerParams
) -> Tuple[float, float]:
    """Compute (head_pan, head_tilt) in radians to center a floor marker at (dx, dy)."""
    r = max(math.hypot(dx, dy), p.min_track_dist_m)
    pan = _clamp(math.atan2(dy, max(dx, 0.05)), p.pan_min_rad, p.pan_max_rad)
    tilt = _clamp(
        p.camera_pitch_offset_rad + p.trunk_pitch_rad - math.atan2(p.cam_height_m, r),
        effective_tilt_min(pan, p),
        p.tilt_max_rad,
    )
    return pan, tilt


def lookahead_tilt(p: HeadTrackerParams) -> float:
    """Return the default head_tilt angle looking at p.lookahead_dist_m ahead."""
    return compute_look_angles(p.lookahead_dist_m, 0.0, p)[1]


class HeadTrackerCore:
    """Velocity-limited head pan/tilt state machine (TRACKING / SEARCHING / CENTERED / FALL_SAFE)."""

    def __init__(self, params: Optional[HeadTrackerParams] = None):
        self.p = params or HeadTrackerParams()
        self.state = HEAD_CENTERED
        self.cmd_pan = 0.0
        self.cmd_tilt = 0.058
        self.meas_pan: Optional[float] = None
        self.meas_tilt: Optional[float] = None
        self.initialized_from_joints = False

        self.last_dx = 0.0
        self.last_dy = 0.0
        self.last_marker_time: Optional[float] = None

        self.robot_state: Optional[int] = None
        self.nav_state: Optional[int] = None

        self.last_update: Optional[float] = None
        self.search_start_time = 0.0

    def on_joint_state(self, pan: float, tilt: float):
        """Update measured head joint angles; seeds command on first reading."""
        self.meas_pan = pan
        self.meas_tilt = tilt
        if not self.initialized_from_joints:
            self.cmd_pan = _clamp(pan, self.p.pan_min_rad, self.p.pan_max_rad)
            self.cmd_tilt = tilt
            self.initialized_from_joints = True

    def on_marker(self, dx: float, dy: float, now: float):
        """Record latest marker observation in robot base_link frame."""
        self.last_dx = dx
        self.last_dy = dy
        self.last_marker_time = now

    def on_robot_state(self, state: int):
        """Record RobotControlState for fall-safe tucking."""
        self.robot_state = state

    def on_nav_state(self, state: int):
        """Record ArenaNavigatorCore state."""
        self.nav_state = state

    def update(self, now: float) -> Tuple[float, float]:
        """Advance state machine and return velocity-limited (head_pan, head_tilt) in rad."""
        if self.last_update is None:
            dt = 0.0
        else:
            dt = _clamp(now - self.last_update, 0.0, 0.2)
        self.last_update = now

        p = self.p
        default_tilt = lookahead_tilt(p)

        marker_fresh = (
            self.last_marker_time is not None
            and (now - self.last_marker_time) <= p.lost_timeout_s
        )

        if self.robot_state in ROBOT_UNSAFE_STATES:
            self.state = HEAD_FALL_SAFE
            target_pan, target_tilt = 0.0, p.safe_tilt_rad
        elif self.nav_state == NAV_TURNING:
            self.state = HEAD_CENTERED
            target_pan, target_tilt = 0.0, default_tilt
        elif marker_fresh:
            self.state = HEAD_TRACKING
            target_pan, target_tilt = compute_look_angles(self.last_dx, self.last_dy, p)
        elif self.nav_state in (NAV_WALKING, NAV_APPROACHING_TURN, NAV_COOLDOWN):
            if self.state != HEAD_SEARCHING:
                self.search_start_time = now
            self.state = HEAD_SEARCHING
            phase = 2.0 * math.pi * p.search_freq_hz * (now - self.search_start_time)
            target_pan = _clamp(
                p.search_pan_amp_rad * math.sin(phase), p.pan_min_rad, p.pan_max_rad
            )
            target_tilt = default_tilt
        else:
            self.state = HEAD_CENTERED
            target_pan, target_tilt = 0.0, default_tilt

        target_pan = _clamp(target_pan, p.pan_min_rad, p.pan_max_rad)
        target_tilt = _clamp(
            target_tilt, effective_tilt_min(target_pan, p), p.tilt_max_rad
        )

        desired_pan = (
            self.cmd_pan
            if abs(target_pan - self.cmd_pan) < p.deadband_rad
            else target_pan
        )
        desired_tilt = (
            self.cmd_tilt
            if abs(target_tilt - self.cmd_tilt) < p.deadband_rad
            else target_tilt
        )

        if dt > 0.0:
            step_pan = p.max_pan_vel_rad_s * dt
            step_tilt = p.max_tilt_vel_rad_s * dt
            self.cmd_pan = _clamp(
                self.cmd_pan + _clamp(desired_pan - self.cmd_pan, -step_pan, step_pan),
                p.pan_min_rad,
                p.pan_max_rad,
            )
            tilt_low = effective_tilt_min(self.cmd_pan, p)
            self.cmd_tilt = _clamp(
                self.cmd_tilt + _clamp(desired_tilt - self.cmd_tilt, -step_tilt, step_tilt),
                min(self.cmd_tilt, tilt_low),
                max(self.cmd_tilt, p.tilt_max_rad),
            )

        return self.cmd_pan, self.cmd_tilt
