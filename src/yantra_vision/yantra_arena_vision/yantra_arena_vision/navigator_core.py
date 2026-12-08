"""ROS-free state machine for vision-driven marathon navigation."""

from dataclasses import dataclass
import math
from typing import Optional, Set

# Navigator states
NAV_IDLE = 0
NAV_INIT = 1
NAV_WALKING = 2
NAV_APPROACHING_TURN = 3
NAV_TURNING = 4
NAV_COOLDOWN = 5
NAV_PAUSED = 6
NAV_FINISHED = 7
NAV_ABORTED = 8

NAV_STATE_NAMES = {
    NAV_IDLE: 'IDLE',
    NAV_INIT: 'INIT',
    NAV_WALKING: 'WALKING',
    NAV_APPROACHING_TURN: 'APPROACHING_TURN',
    NAV_TURNING: 'TURNING',
    NAV_COOLDOWN: 'COOLDOWN',
    NAV_PAUSED: 'PAUSED',
    NAV_FINISHED: 'FINISHED',
    NAV_ABORTED: 'ABORTED',
}

# Heading controller states (yantra_heading/core.py)
HEADING_TURNING = 2
HEADING_SETTLING = 3
HEADING_DONE = 4
HEADING_ABORTED = 5

# RobotControlState values (yantra_msgs/msg/RobotControlState.msg)
ROBOT_CONTROLLABLE = 0
ROBOT_UNSAFE_STATES = (1, 2, 3)  # FALLING, FALLEN, GETTING_UP
ROBOT_HARDWARE_PROBLEM = 4


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class NavParams:
    """Tunable parameters for ArenaNavigatorCore."""

    walk_speed_mps: float = 0.10
    approach_speed_mps: float = 0.06
    turn_keepalive_vx: float = 0.05
    init_time_s: float = 2.5
    confirm_frames: int = 3
    trigger_distance_m: float = 0.40
    lost_trigger_near_m: float = 0.70
    detection_timeout_s: float = 0.40
    turn_angle_deg: float = 90.0
    turn_timeout_s: float = 35.0
    cooldown_dist_m: float = 0.80
    cooldown_time_s: float = 4.0
    lat_kp: float = 0.15
    lat_deadband_m: float = 0.08
    max_lat_speed: float = 0.02
    heading_steer_enabled: bool = True
    steer_deadband_deg: float = 3.0
    steer_max_offset_deg: float = 25.0
    steer_gain: float = 0.85
    steer_min_dist_m: float = 0.45
    steer_lookahead_m: float = 0.45
    steer_update_threshold_deg: float = 2.5
    steer_min_interval_s: float = 0.30
    steer_min_speed_scale: float = 0.45
    finish_trigger_distance_m: float = 0.35
    resume_settle_s: float = 1.0


@dataclass
class NavOutput:
    """Control outputs emitted on each navigator update step."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    stop: bool = False
    publish_cmd: bool = False
    turn_deg: Optional[float] = None
    set_heading_rad: Optional[float] = None
    request_walking_init: bool = False


class ArenaNavigatorCore:
    """State machine turning arena marker detections into /cmd_vel_raw and /heading/turn_deg."""

    def __init__(self, params: Optional[NavParams] = None):
        self.p = params or NavParams()
        self.state = NAV_IDLE
        self.last_event = 'initialized'

        self.init_started_at = 0.0
        self.robot_state: Optional[int] = None
        self.heading_state: Optional[int] = None
        self.heading_yaw: Optional[float] = None
        self.leg_heading_rad: Optional[float] = None
        self.last_published_heading: Optional[float] = None
        self.last_steer_time: Optional[float] = None

        # Marker debounce & tracking
        self.consumed_markers: Set[str] = set()
        self.streak_key = None
        self.streak_count = 0
        self.last_marker_kind: Optional[str] = None
        self.last_marker_name: Optional[str] = None
        self.last_marker_dx = 0.0
        self.last_marker_dy = 0.0
        self.last_marker_time: Optional[float] = None

        # Pending turn approach
        self.pending_turn_kind: Optional[str] = None
        self.pending_marker_name: Optional[str] = None
        self.pending_last_dx = 0.0
        self.pending_last_seen = 0.0

        # Active turn tracking
        self.turn_started_at = 0.0
        self.turn_seen_active = False
        self._pending_turn_deg: Optional[float] = None

        # Cooldown tracking
        self.cooldown_start_dist: Optional[float] = None
        self.cooldown_start_time = 0.0

        # Pause / fall safety
        self.fall_paused = False
        self.manual_paused = False
        self.resume_at: Optional[float] = None
        self._paused_from_state = NAV_WALKING

    def start(self, now: float) -> NavOutput:
        """Start or restart autonomous arena navigation."""
        self.consumed_markers.clear()
        self.streak_key = None
        self.streak_count = 0
        self.last_marker_kind = None
        self.last_marker_name = None
        self.last_marker_time = None
        self.pending_turn_kind = None
        self.pending_marker_name = None
        self._pending_turn_deg = None
        self.last_published_heading = None
        self.last_steer_time = None
        self.leg_heading_rad = None
        self.fall_paused = False
        self.manual_paused = False
        self.resume_at = None

        if self.p.init_time_s > 0.0:
            self.state = NAV_INIT
            self.init_started_at = now
            self.last_event = 'started -> INIT'
            return NavOutput(request_walking_init=True)

        self.state = NAV_WALKING
        self.last_event = 'started -> WALKING'
        return NavOutput()

    def pause(self, now: float):
        """Manually pause navigation."""
        if self.state in (NAV_INIT, NAV_WALKING, NAV_APPROACHING_TURN, NAV_TURNING, NAV_COOLDOWN):
            self._paused_from_state = (
                NAV_WALKING if self.state in (NAV_APPROACHING_TURN, NAV_TURNING) else self.state
            )
            self.manual_paused = True
            self.resume_at = None
            self.state = NAV_PAUSED
            self.last_event = 'manual pause'

    def resume(self, now: float):
        """Resume after a manual pause."""
        if self.state == NAV_PAUSED and not self.fall_paused:
            self.manual_paused = False
            self.resume_at = None
            target = (
                NAV_INIT if self._paused_from_state == NAV_INIT else NAV_WALKING
            )
            if target == NAV_INIT:
                self.init_started_at = now
            self.state = target
            self.last_event = 'resumed -> %s' % NAV_STATE_NAMES[self.state]

    def stop(self, now: float, reason: str = 'stopped'):
        """Stop navigation cleanly."""
        self.state = NAV_FINISHED
        self.last_event = reason

    def on_robot_state(self, state: int, now: float):
        """Handle /robot_state updates for fall pause/resume."""
        self.robot_state = state
        if state == ROBOT_HARDWARE_PROBLEM:
            if self.state not in (NAV_IDLE, NAV_FINISHED, NAV_ABORTED):
                self.state = NAV_ABORTED
                self.last_event = 'aborted: hardware problem'
            return

        if state in ROBOT_UNSAFE_STATES:
            if self.state in (NAV_INIT, NAV_WALKING, NAV_APPROACHING_TURN, NAV_TURNING, NAV_COOLDOWN):
                self._paused_from_state = (
                    NAV_WALKING if self.state in (NAV_APPROACHING_TURN, NAV_TURNING) else self.state
                )
                self.fall_paused = True
                self.resume_at = None
                self.state = NAV_PAUSED
                self.last_event = 'fall detected (robot_state=%d) -> PAUSED' % state
        elif state == ROBOT_CONTROLLABLE and self.fall_paused and self.state == NAV_PAUSED:
            self.fall_paused = False
            if not self.manual_paused and self.resume_at is None:
                self.resume_at = now + self.p.resume_settle_s
                self.last_event = 'robot controllable: settling %.1fs before resume' % self.p.resume_settle_s

    def on_heading_state(self, state: int, now: float):
        """Track yantra_heading state during an active turn."""
        self.heading_state = state

    def on_heading_yaw(self, yaw_rad: float):
        """Store latest filtered IMU yaw (radians) from /heading/yaw."""
        self.heading_yaw = yaw_rad
        if self.leg_heading_rad is None and self.state in (
            NAV_WALKING,
            NAV_APPROACHING_TURN,
            NAV_COOLDOWN,
        ):
            self.leg_heading_rad = yaw_rad

    def on_marker(self, kind: str, marker_name: str, dx: float, dy: float, now: float):
        """Process a visible ArenaMarker observation."""
        if marker_name in self.consumed_markers:
            return

        key = (kind, marker_name)
        if self.streak_key == key:
            self.streak_count += 1
        else:
            self.streak_key = key
            self.streak_count = 1

        self.last_marker_kind = kind
        self.last_marker_name = marker_name
        self.last_marker_dx = dx
        self.last_marker_dy = dy
        self.last_marker_time = now

        if self.state == NAV_WALKING:
            if kind in ('left', 'right') and self.streak_count >= self.p.confirm_frames:
                self.state = NAV_APPROACHING_TURN
                self.pending_turn_kind = kind
                self.pending_marker_name = marker_name
                self.pending_last_dx = dx
                self.pending_last_seen = now
                self.last_event = 'armed %s turn on %s (dx=%.2fm)' % (kind, marker_name, dx)
            elif (
                kind == 'finish'
                and self.streak_count >= self.p.confirm_frames
                and dx <= self.p.finish_trigger_distance_m
            ):
                self.consumed_markers.add(marker_name)
                self.state = NAV_FINISHED
                self.last_event = 'finish marker %s reached (dx=%.2fm)' % (marker_name, dx)
        elif self.state == NAV_APPROACHING_TURN:
            if marker_name == self.pending_marker_name:
                self.pending_last_dx = dx
                self.pending_last_seen = now

    def _compute_lat_vy(self, now: float) -> float:
        if self.last_marker_time is None:
            return 0.0
        if now - self.last_marker_time > self.p.detection_timeout_s:
            return 0.0
        if abs(self.last_marker_dy) <= self.p.lat_deadband_m:
            return 0.0
        return _clamp(self.p.lat_kp * self.last_marker_dy, self.p.max_lat_speed)

    def _compute_heading_target(
        self, now: float, allow_turn_markers: bool = True
    ) -> Optional[float]:
        p = self.p
        if not p.heading_steer_enabled or self.heading_yaw is None:
            return None
        marker_fresh = (
            self.last_marker_time is not None
            and (now - self.last_marker_time) <= p.detection_timeout_s
        )
        if not marker_fresh:
            if (
                self.leg_heading_rad is not None
                and self.last_published_heading is not None
                and self.state in (NAV_WALKING, NAV_COOLDOWN)
            ):
                if (
                    self.last_steer_time is not None
                    and (now - self.last_steer_time) < p.steer_min_interval_s
                ):
                    return None
                if (
                    abs(wrap_angle(self.leg_heading_rad - self.last_published_heading))
                    >= math.radians(p.steer_update_threshold_deg)
                ):
                    self.last_published_heading = self.leg_heading_rad
                    self.last_steer_time = now
                    return self.leg_heading_rad
            return None
        if not allow_turn_markers and self.last_marker_kind != 'forward':
            return None
        if self.last_marker_dx < p.steer_min_dist_m:
            return None

        lookahead = max(self.last_marker_dx, p.steer_lookahead_m, p.steer_min_dist_m)
        bearing = math.atan2(self.last_marker_dy, lookahead)

        if self.leg_heading_rad is None:
            self.leg_heading_rad = self.heading_yaw
        elif (
            self.last_marker_kind == 'forward'
            and abs(bearing) < math.radians(p.steer_deadband_deg)
            and abs(self.last_marker_dy) < p.lat_deadband_m
        ):
            self.leg_heading_rad = wrap_angle(
                self.leg_heading_rad
                + 0.05 * wrap_angle(self.heading_yaw - self.leg_heading_rad)
            )

        if abs(bearing) < math.radians(p.steer_deadband_deg):
            return None
        if self.last_steer_time is not None and (now - self.last_steer_time) < p.steer_min_interval_s:
            return None

        offset = _clamp(p.steer_gain * bearing, math.radians(p.steer_max_offset_deg))
        desired = wrap_angle(self.heading_yaw + offset)
        if (
            self.last_published_heading is not None
            and abs(wrap_angle(desired - self.last_published_heading))
            < math.radians(p.steer_update_threshold_deg)
        ):
            return None

        self.last_published_heading = desired
        self.last_steer_time = now
        return desired

    def _bearing_speed_scale(self, now: float) -> float:
        p = self.p
        if not p.heading_steer_enabled:
            return 1.0
        if self.last_marker_time is None or (now - self.last_marker_time) > p.detection_timeout_s:
            return 1.0
        if self.last_marker_dx < 0.20:
            return 1.0
        lookahead = max(self.last_marker_dx, p.steer_lookahead_m, p.steer_min_dist_m)
        bearing = abs(math.atan2(self.last_marker_dy, lookahead))
        if bearing <= math.radians(p.steer_deadband_deg):
            return 1.0
        return max(p.steer_min_speed_scale, math.cos(min(bearing, math.radians(60.0))))

    def _trigger_turn(self, now: float) -> NavOutput:
        assert self.pending_turn_kind in ('left', 'right')
        if self.pending_marker_name:
            self.consumed_markers.add(self.pending_marker_name)
        nominal = (
            abs(self.p.turn_angle_deg)
            if self.pending_turn_kind == 'left'
            else -abs(self.p.turn_angle_deg)
        )
        if self.leg_heading_rad is not None and self.heading_yaw is not None:
            next_leg = wrap_angle(self.leg_heading_rad + math.radians(nominal))
            corrected_deg = math.degrees(wrap_angle(next_leg - self.heading_yaw))
            delta = _clamp(corrected_deg - nominal, 25.0)
            angle = nominal + delta
            self.leg_heading_rad = next_leg
        else:
            angle = nominal
        self.state = NAV_TURNING
        self.turn_started_at = now
        self.turn_seen_active = False
        self.last_published_heading = None
        self.last_steer_time = None
        self.last_event = 'triggering %s turn (%.1f deg) on %s' % (
            self.pending_turn_kind,
            angle,
            self.pending_marker_name,
        )
        self.pending_turn_kind = None
        self.pending_marker_name = None
        return NavOutput(
            vx=self.p.turn_keepalive_vx,
            vy=0.0,
            wz=0.0,
            stop=False,
            publish_cmd=True,
            turn_deg=angle,
        )

    def update(self, now: float, distance_m: Optional[float] = None) -> NavOutput:
        """Advance the state machine and return velocity/turn outputs."""
        if self.state == NAV_IDLE:
            return NavOutput(publish_cmd=False)

        if self.state == NAV_INIT:
            if now - self.init_started_at >= self.p.init_time_s:
                self.state = NAV_WALKING
                self.last_event = 'INIT complete -> WALKING'
                return NavOutput(
                    vx=self.p.walk_speed_mps,
                    vy=0.0,
                    wz=0.0,
                    stop=False,
                    publish_cmd=True,
                )
            return NavOutput(publish_cmd=False)

        if self.state == NAV_PAUSED:
            if not self.fall_paused and not self.manual_paused and self.resume_at is not None:
                if now >= self.resume_at:
                    self.resume_at = None
                    self.last_published_heading = None
                    self.last_steer_time = None
                    self.state = (
                        NAV_INIT if self._paused_from_state == NAV_INIT else NAV_WALKING
                    )
                    if self.state == NAV_INIT:
                        self.init_started_at = now
                        return NavOutput(request_walking_init=True)
                    self.last_event = 'settled -> resumed WALKING'
                    return NavOutput(
                        vx=self.p.walk_speed_mps,
                        vy=0.0,
                        wz=0.0,
                        stop=False,
                        publish_cmd=True,
                    )
            return NavOutput(stop=True, publish_cmd=True)

        if self.state in (NAV_FINISHED, NAV_ABORTED):
            return NavOutput(stop=True, publish_cmd=True)

        if self.state == NAV_WALKING:
            if self.p.heading_steer_enabled:
                vy = 0.0
                set_heading = self._compute_heading_target(now, allow_turn_markers=True)
            else:
                vy = self._compute_lat_vy(now)
                set_heading = None
            return NavOutput(
                vx=self.p.walk_speed_mps * self._bearing_speed_scale(now),
                vy=vy,
                wz=0.0,
                stop=False,
                publish_cmd=True,
                set_heading_rad=set_heading,
            )

        if self.state == NAV_APPROACHING_TURN:
            if self.pending_last_dx <= self.p.trigger_distance_m:
                return self._trigger_turn(now)
            lost_elapsed = now - self.pending_last_seen
            if lost_elapsed > self.p.detection_timeout_s:
                if self.pending_last_dx <= self.p.lost_trigger_near_m:
                    return self._trigger_turn(now)
                if lost_elapsed > max(1.5, 3.0 * self.p.detection_timeout_s):
                    self.last_event = 'lost far turn marker %s -> WALKING' % self.pending_marker_name
                    self.pending_turn_kind = None
                    self.pending_marker_name = None
                    self.state = NAV_WALKING
                    return NavOutput(
                        vx=self.p.walk_speed_mps,
                        vy=0.0,
                        wz=0.0,
                        stop=False,
                        publish_cmd=True,
                    )
            if self.p.heading_steer_enabled:
                vy = 0.0
                set_heading = self._compute_heading_target(now, allow_turn_markers=True)
            else:
                vy = self._compute_lat_vy(now)
                set_heading = None
            return NavOutput(
                vx=self.p.approach_speed_mps * self._bearing_speed_scale(now),
                vy=vy,
                wz=0.0,
                stop=False,
                publish_cmd=True,
                set_heading_rad=set_heading,
            )

        if self.state == NAV_TURNING:
            if self.heading_state in (HEADING_TURNING, HEADING_SETTLING):
                self.turn_seen_active = True
            elif self.heading_state == HEADING_DONE and self.turn_seen_active:
                self.state = NAV_COOLDOWN
                self.cooldown_start_dist = distance_m
                self.cooldown_start_time = now
                self.streak_key = None
                self.streak_count = 0
                self.last_published_heading = None
                self.last_steer_time = None
                self.last_event = 'turn complete -> COOLDOWN'
                return NavOutput(
                    vx=self.p.walk_speed_mps,
                    vy=0.0,
                    wz=0.0,
                    stop=False,
                    publish_cmd=True,
                )
            elif self.heading_state == HEADING_ABORTED:
                self.state = NAV_ABORTED
                self.last_event = 'aborted: heading turn aborted'
                return NavOutput(stop=True, publish_cmd=True)

            if now - self.turn_started_at > self.p.turn_timeout_s:
                self.state = NAV_ABORTED
                self.last_event = 'aborted: turn timeout after %.1fs' % self.p.turn_timeout_s
                return NavOutput(stop=True, publish_cmd=True)

            return NavOutput(
                vx=self.p.turn_keepalive_vx,
                vy=0.0,
                wz=0.0,
                stop=False,
                publish_cmd=True,
            )

        if self.state == NAV_COOLDOWN:
            dist_done = (
                distance_m is not None
                and self.cooldown_start_dist is not None
                and (distance_m - self.cooldown_start_dist) >= self.p.cooldown_dist_m
            )
            time_done = (now - self.cooldown_start_time) >= self.p.cooldown_time_s
            if dist_done or (distance_m is None and time_done):
                self.state = NAV_WALKING
                self.streak_key = None
                self.streak_count = 0
                self.last_event = 'cooldown complete -> WALKING'

            if self.p.heading_steer_enabled:
                vy = 0.0
                set_heading = self._compute_heading_target(now, allow_turn_markers=False)
            else:
                vy = (
                    self._compute_lat_vy(now)
                    if self.last_marker_kind == 'forward'
                    else 0.0
                )
                set_heading = None
            return NavOutput(
                vx=self.p.walk_speed_mps * self._bearing_speed_scale(now),
                vy=vy,
                wz=0.0,
                stop=False,
                publish_cmd=True,
                set_heading_rad=set_heading,
            )

        return NavOutput(publish_cmd=False)
