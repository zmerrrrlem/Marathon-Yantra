#!/usr/bin/env python3
"""YAML mission sequencer for the Yantra marathon.

A mission is a list of steps in YAML:

    mission:
      - {init: {}}
      - {walk: {distance: 50.0, speed: 0.06}}
      - {turn: {angle_deg: 90.0}}
      - {walk: {distance: 50.0, speed: 0.06}}
      - {stop: {}}

Actions and the interfaces they use:

  init   publish RobotControlState.WALKING_INIT on /robot_state, then wait
         init_time_s for the walk engine to move to its initial pose
  walk   publish Twist on /cmd_vel_raw at cmd_rate_hz; complete when the walked
         distance since the step started reaches `distance` metres
  turn   publish the angle on /heading/turn_deg (yantra_heading); complete on
         /heading/state == DONE (4), abort on ABORTED (5)
  stop   publish Twist with angular.x != 0 on /cmd_vel_raw (quintic_walk stop)

Safety:
  * FALLING / FALLEN / GETTING_UP on /robot_state pause the mission and publish
    a zero velocity command.
  * The mission resumes when /robot_state returns to CONTROLLABLE.
  * A turn that does not finish within turn_timeout_s aborts the mission.

Control topic:
  /mission/start  (std_msgs/String): start | restart | pause | resume | stop

State topics:
  /mission/state  (std_msgs/Int32):  0 idle, 1 running, 2 paused, 3 completed,
                                     4 aborted
  /mission/active (std_msgs/Bool)
  /mission/step   (std_msgs/String): current step description
"""

import math
import os

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, Float64, Int32, String

from yantra_msgs.msg import RobotControlState
from yantra_mission.thermal_guard import ThermalGuard, ThermalParams

# Heading controller states (yantra_heading/core.py)
HEADING_PASSTHROUGH = 0
HEADING_HOLD = 1
HEADING_TURNING = 2
HEADING_SETTLING = 3
HEADING_DONE = 4
HEADING_ABORTED = 5

# Mission states
MISSION_IDLE = 0
MISSION_RUNNING = 1
MISSION_PAUSED = 2
MISSION_COMPLETED = 3
MISSION_ABORTED = 4

ANCHOR_M = 0.10  # m between counted odometry points (filters trunk sway)

# Fall states that pause the mission
UNSAFE_ROBOT_STATES = (
    RobotControlState.FALLING,
    RobotControlState.FALLEN,
    RobotControlState.GETTING_UP,
)


class MissionNode(Node):
    """Runs a YAML list of init / walk / turn / stop steps."""

    def __init__(self):
        super().__init__('mission_node')

        # --- Parameters ---
        self.declare_parameter('mission_file', '')
        self.declare_parameter('auto_start', False)
        self.declare_parameter('use_heading', True)
        self.declare_parameter('cmd_topic', '/cmd_vel_raw')
        self.declare_parameter('cmd_rate_hz', 10.0)
        self.declare_parameter('init_time_s', 3.0)
        self.declare_parameter('turn_timeout_s', 60.0)
        self.declare_parameter('fall_pause_enabled', True)
        self.declare_parameter('resume_settle_s', 1.0)
        self.declare_parameter('mode', 'marathon')

        self.mission_file = self.get_parameter('mission_file').value
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.use_heading = bool(self.get_parameter('use_heading').value)
        self.cmd_topic = self.get_parameter('cmd_topic').value
        cmd_rate = max(1.0, float(self.get_parameter('cmd_rate_hz').value))
        self.init_time_s = float(self.get_parameter('init_time_s').value)
        self.turn_timeout_s = float(self.get_parameter('turn_timeout_s').value)
        self.mode = self.get_parameter('mode').value
        self.fall_pause_enabled = bool(self.get_parameter('fall_pause_enabled').value)
        self.resume_settle_s = float(self.get_parameter('resume_settle_s').value)

        if not self.mission_file:
            self.mission_file = self._default_mission_file()

        self.thermal_guard = ThermalGuard(ThermalParams())
        self.resume_after_fall = (self.mode == 'marathon')
        self.default_finish_brake_distance = 0.0
        self.fall_paused = False
        self.thermal_paused = False

        self.steps = self._load_mission(self.mission_file)

        # --- State ---
        self.mission_state = MISSION_IDLE
        self.step_index = -1
        self.step = None
        self.step_kind = None
        self.step_started = 0.0
        self.paused = False
        self.paused_at = 0.0
        self.resume_at = None

        # Distance bookkeeping (walk steps)
        self.odom_distance = 0.0
        self._last_odom_xy = None    # anchor: last point that was counted
        self.walk_carry = 0.0        # progress of the current walk step made before a pause
        self.step_odom_start = 0.0
        self.topic_distance = None
        self.topic_distance_time = None
        self.step_topic_start = None

        # Heading bookkeeping (turn steps)
        self.heading_state = None
        self.turn_requested_at = None
        self.turn_seen_active = False

        self.robot_state = None
        self._last_state_publish = 0.0

        # --- Publishers / subscribers ---
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.state_pub = self.create_publisher(Int32, '/mission/state', 10)
        self.active_pub = self.create_publisher(Bool, '/mission/active', 10)
        self.step_pub = self.create_publisher(String, '/mission/step', 10)
        self._turn_pub = self.create_publisher(Float64, '/heading/turn_deg', 10)
        self._robot_state_pub = self.create_publisher(
            RobotControlState, '/robot_state', 10)

        self.create_subscription(
            RobotControlState, '/robot_state', self._robot_state_cb, 10)
        self.create_subscription(
            Odometry, '/walk_engine_odometry', self._odom_cb, 10)
        self.create_subscription(
            Float64, '/walk_distance_m', self._distance_cb, 10)
        self.create_subscription(
            Int32, '/heading/state', self._heading_cb, 10)
        self.create_subscription(
            String, '/mission/start', self._command_cb, 10)
        self.create_subscription(
            Float32, '/hardware/max_servo_temp_c', self._thermal_cb, 10)
        self.create_subscription(
            Int32, '/hardware/error_count', self._hw_error_cb, 10)

        # --- Timers ---
        self.create_timer(1.0 / cmd_rate, self._cmd_timer)
        self.create_timer(0.05, self._tick)

        self.get_logger().info(
            'mission_node: %d steps from %s (auto_start=%s, use_heading=%s)'
            % (len(self.steps), self.mission_file, self.auto_start, self.use_heading))
        self._publish_state()

        if self.auto_start:
            self.start_mission()

    # ---------------------------------------------------------------- loading
    def _default_mission_file(self):
        try:
            from ament_index_python.packages import get_package_share_directory
            return os.path.join(
                get_package_share_directory('yantra_mission'), 'config', 'mission.yaml')
        except Exception:
            return ''

    def _load_mission(self, path):
        import yaml
        steps = []
        try:
            with open(path, 'r') as f:
                data = yaml.safe_load(f) or {}
            params = (data.get('mission_node') or {}).get('ros__parameters') or {}
            raw_steps = data.get('mission')
            if raw_steps is None:
                # Mode files wrap the mission in the node's ROS parameter block.
                raw_steps = params.get('mission', [])
                if isinstance(raw_steps, str):
                    raw_steps = yaml.safe_load(raw_steps) or []

            # Mode-level safety/control options (safe fallbacks when absent)
            raf = params.get('resume_after_fall', data.get('resume_after_fall'))
            if raf is not None:
                self.resume_after_fall = bool(raf)
            fbd = params.get('finish_brake_distance', data.get('finish_brake_distance'))
            if fbd is not None:
                self.default_finish_brake_distance = max(0.0, float(fbd))
            th = params.get('thermal', data.get('thermal'))
            if isinstance(th, dict):
                self.thermal_guard = ThermalGuard(ThermalParams(
                    enabled=bool(th.get('enabled', False)),
                    warn_c=float(th.get('warn_c', 60.0)),
                    slow_c=float(th.get('slow_c', 65.0)),
                    pause_c=float(th.get('pause_c', 70.0)),
                    resume_c=float(th.get('resume_c', 58.0)),
                    slow_factor=float(th.get('slow_factor', 0.6)),
                ))
            if not isinstance(raw_steps, list):
                self.get_logger().warn('mission file has no mission list: %s' % path)
                raw_steps = []
            for raw in raw_steps:
                if not isinstance(raw, dict) or len(raw) != 1:
                    self.get_logger().warn('skipping malformed mission step: %r' % (raw,))
                    continue
                kind, args = next(iter(raw.items()))
                if kind not in ('init', 'walk', 'turn', 'stop', 'walk_backward'):
                    self.get_logger().warn('skipping unknown mission action: %s' % kind)
                    continue
                steps.append((kind, args or {}))
        except FileNotFoundError:
            self.get_logger().error('mission file not found: %s' % path)
        except Exception as exc:
            self.get_logger().error('failed to load mission file %s: %s' % (path, exc))
        return steps

    # -------------------------------------------------------------- interfaces
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _robot_state_cb(self, msg):
        self.robot_state = msg.state
        if msg.state == RobotControlState.HARDWARE_PROBLEM:
            if self.mission_state == MISSION_RUNNING:
                self._abort_mission('hardware problem detected on /robot_state')
            return
        if not self.fall_pause_enabled:
            return
        if self.mission_state != MISSION_RUNNING:
            return
        resume_allowed = getattr(self, 'resume_after_fall', self.mode == 'marathon')
        if msg.state in UNSAFE_ROBOT_STATES:
            if resume_allowed:
                self.fall_paused = True
                if not self.paused:
                    self.get_logger().warn(
                        'robot state %d: pausing mission' % msg.state)
                    self._pause()
            else:
                # Sprint (or resume_after_fall=false): stop and stay stopped, do not resume
                self.get_logger().warn(
                    'robot state %d: stop on fall (resume_after_fall=False)' % msg.state)
                self._abort_mission('fall detected - sprint mode: stop and stay stopped')
        elif msg.state == RobotControlState.CONTROLLABLE and getattr(self, 'fall_paused', False):
            self.fall_paused = False
            if resume_allowed and not getattr(self, 'thermal_paused', False) and self.paused:
                self.resume_at = self._now() + self.resume_settle_s
                self.get_logger().info(
                    'robot controllable: resuming in %.1f s' % self.resume_settle_s)

    def _thermal_cb(self, msg):
        guard = getattr(self, 'thermal_guard', None)
        if guard is None:
            return
        changed, new_state, scale, should_pause = guard.update(msg.data)
        if changed:
            self.get_logger().warn(
                'thermal state -> %s (max_temp=%.1f C, speed_scale=%.2f)'
                % (new_state, msg.data, scale))
        if self.mission_state != MISSION_RUNNING:
            return
        if should_pause:
            self.thermal_paused = True
            self.resume_at = None
            if not self.paused:
                self.get_logger().warn(
                    'thermal pause at %.1f C: pausing mission' % msg.data)
                self._pause()
        elif getattr(self, 'thermal_paused', False):
            self.thermal_paused = False
            if not getattr(self, 'fall_paused', False) and self.paused:
                self.resume_at = self._now() + self.resume_settle_s
                self.get_logger().info(
                    'thermal cooled to %.1f C: resuming in %.1f s'
                    % (msg.data, self.resume_settle_s))

    def _hw_error_cb(self, msg):
        if msg.data > 0 and self.mission_state == MISSION_RUNNING:
            self._abort_mission('hardware error count=%d' % msg.data)

    def _odom_cb(self, msg):
        # Walk odometry follows the trunk, which sways sideways every step. Summing every
        # sample counts that zigzag (~25 % too much at marathon speed), so only count a
        # segment once the robot is ANCHOR_M away from the last counted point.
        pos = msg.pose.pose.position
        if self._last_odom_xy is None:
            self._last_odom_xy = (pos.x, pos.y)
            return
        segment = math.hypot(pos.x - self._last_odom_xy[0], pos.y - self._last_odom_xy[1])
        if segment >= 1.0:
            # odometry reset / teleport: re-anchor without counting
            self._last_odom_xy = (pos.x, pos.y)
        elif segment >= ANCHOR_M:
            self.odom_distance += segment
            self._last_odom_xy = (pos.x, pos.y)

    def _distance_cb(self, msg):
        self.topic_distance = msg.data
        self.topic_distance_time = self._now()

    def _heading_cb(self, msg):
        self.heading_state = msg.data
        if self.step_kind != 'turn' or self.mission_state != MISSION_RUNNING:
            return
        if msg.data in (HEADING_TURNING, HEADING_SETTLING):
            self.turn_seen_active = True
        elif msg.data == HEADING_DONE and self.turn_seen_active:
            self.get_logger().info('turn complete')
            self._complete_step()
        elif msg.data == HEADING_ABORTED:
            self._abort_mission('heading turn aborted')

    def _command_cb(self, msg):
        command = msg.data.strip().lower()
        if command in ('start', 'restart', 'run'):
            self.start_mission()
        elif command == 'pause':
            if self.mission_state == MISSION_RUNNING and not self.paused:
                self._pause()
        elif command in ('resume', 'continue'):
            if self.mission_state == MISSION_RUNNING and self.paused:
                self.paused = False
                self.fall_paused = False
                self.thermal_paused = False
                self._restart_current_step()
        elif command == 'stop':
            self._abort_mission('user requested stop')
        else:
            self.get_logger().warn('unknown mission command: %s' % msg.data)

    # ------------------------------------------------------------- transitions
    def _pause(self):
        if self.step_kind in ('walk', 'walk_backward') and self.step is not None:
            self.walk_carry = self._walk_progress()
        self.paused = True
        self.paused_at = self._now()
        self._publish_state()

    def start_mission(self):
        self.paused = False
        self.fall_paused = False
        self.thermal_paused = False
        self.resume_at = None
        self.step_index = -1
        self.step = None
        self.step_kind = None
        self._set_state(MISSION_RUNNING)
        self.get_logger().info('mission started')
        self._advance_step()

    def _advance_step(self):
        self.step_index += 1
        if self.step_index >= len(self.steps):
            # Finished: leave the robot stopped. A zero Twist with angular.x == 0 would make
            # quintic_walk start stepping again (and yantra_heading keeps re-sending it).
            self._publish_cmd(0.0, 0.0, 0.0, stop=True)
            self._set_state(MISSION_COMPLETED)
            self.get_logger().info('mission completed')
            return
        self.step_kind, self.step = self.steps[self.step_index]
        self.step_started = self._now()
        self.walk_carry = 0.0
        self.get_logger().info(
            'step %d/%d: %s %s'
            % (self.step_index + 1, len(self.steps), self.step_kind, self.step))
        self._enter_step()

    def _restart_current_step(self):
        if self.step is None:
            self._advance_step()
            return
        self.step_started = self._now()
        self._enter_step()

    def _enter_step(self):
        kind = self.step_kind
        self._publish_step_name()

        if kind == 'init':
            self._publish_robot_state(RobotControlState.WALKING_INIT)

        elif kind in ('walk', 'walk_backward'):
            # Anchor the distance baseline for every walk step. This also runs on
            # resume, where walk_carry holds the progress made before the pause.
            self.step_odom_start = self.odom_distance
            self.step_topic_start = self._fresh_topic_distance()

        elif kind == 'turn':
            if not self.use_heading:
                self._abort_mission('turn step requires yantra_heading (use_heading:=true)')
                return
            # Make sure the heading controller has a command to forward and no
            # latched stop flag, then request the turn.
            self._publish_cmd(0.0, 0.0, 0.0)
            self.turn_requested_at = None
            self.turn_seen_active = False

        elif kind == 'stop':
            self._publish_cmd(0.0, 0.0, 0.0, stop=True)

    def _complete_step(self):
        # After a stop step, do not send a neutral Twist: it would cancel the stop.
        if self.step_kind != 'stop':
            self._publish_cmd(0.0, 0.0, 0.0)
        self._advance_step()

    def _abort_mission(self, reason):
        if self.mission_state == MISSION_ABORTED:
            return
        self._publish_cmd(0.0, 0.0, 0.0, stop=True)
        self.get_logger().error('mission aborted: %s' % reason)
        self._set_state(MISSION_ABORTED)

    # -------------------------------------------------------------------- tick
    def _tick(self):
        now = self._now()

        if self.mission_state == MISSION_RUNNING and self.paused:
            if self.resume_at is not None and now >= self.resume_at:
                self.paused = False
                self.resume_at = None
                self.get_logger().info('resuming mission')
                self._restart_current_step()

        if self.mission_state != MISSION_RUNNING or self.paused:
            if now - self._last_state_publish > 1.0:
                self._publish_state()
            return

        kind = self.step_kind
        if kind == 'init':
            if now - self.step_started >= self.init_time_s:
                self._complete_step()

        elif kind in ('walk', 'walk_backward'):
            distance_goal = float(self.step.get('distance', 0.0))
            if distance_goal <= 0.0:
                self._complete_step()
                return
            progress = self._walk_progress()
            if progress >= distance_goal:
                self.get_logger().info(
                    '%s step complete: %.2f m (goal %.2f m)'
                    % ('walk backward' if kind == 'walk_backward' else 'walk',
                       progress, distance_goal))
                self._complete_step()

        elif kind == 'turn':
            if self.turn_requested_at is None and now - self.step_started >= 0.2:
                angle = float(self.step.get('angle_deg', 90.0))
                self._publish_turn(angle)
                self.turn_requested_at = now
                self.get_logger().info('turn requested: %.1f deg' % angle)
            elif (self.turn_requested_at is not None
                  and now - self.turn_requested_at > self.turn_timeout_s):
                self._abort_mission('turn timeout after %.1f s' % self.turn_timeout_s)

        elif kind == 'stop':
            self._complete_step()

        if now - self._last_state_publish > 1.0:
            self._publish_state()

    # ------------------------------------------------------------------ helpers
    def _walk_progress(self):
        """Distance of the current walk step: carried progress + progress since (re)start.

        Uses ONE source: /walk_distance_m (distance_tracker) while it is fresh, otherwise
        the node's own odometry counter. Taking the max of two over-estimates ended steps early.
        """
        fresh = self._fresh_topic_distance()
        if fresh is not None:
            if self.step_topic_start is None:
                self.step_topic_start = fresh
            current = fresh - self.step_topic_start
        else:
            current = self.odom_distance - self.step_odom_start
        return self.walk_carry + max(current, 0.0)

    def _walk_progress_backward(self):
        """Backward walks progress by distance magnitude, same as forward walks."""
        return self._walk_progress()

    def _fresh_topic_distance(self):
        if self.topic_distance is None or self.topic_distance_time is None:
            return None
        if self._now() - self.topic_distance_time > 1.0:
            return None
        return self.topic_distance

    def _cmd_timer(self):
        if self.mission_state != MISSION_RUNNING:
            return
        if self.paused:
            self._publish_cmd(0.0, 0.0, 0.0, stop=True)
            return
        if self.step_kind in ('walk', 'walk_backward'):
            direction = -1.0 if self.step_kind == 'walk_backward' else 1.0
            speed = float(self.step.get('speed', 0.03))
            guard = getattr(self, 'thermal_guard', None)
            if guard is not None:
                speed *= guard.speed_scale
            distance_goal = float(self.step.get('distance', 0.0))
            if distance_goal > 0.0:
                progress = self._walk_progress()
                default_brake = getattr(self, 'default_finish_brake_distance', 0.0)
                brake_dist = float(self.step.get('finish_brake_distance', default_brake))
                if brake_dist > 0.0 and (distance_goal - progress) <= brake_dist:
                    # proportional brake: speed goes from 1.0 to 0.0 over brake_dist metres
                    brake_factor = max(0.0, min(1.0, (distance_goal - progress) / brake_dist))
                    speed *= brake_factor
            self._publish_cmd(direction * speed, 0.0, 0.0)

    def _publish_cmd(self, vx, vy, wz, stop=False):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        msg.angular.x = 1.0 if stop else 0.0
        self.cmd_pub.publish(msg)

    def _publish_turn(self, angle_deg):
        msg = Float64()
        msg.data = float(angle_deg)
        self._turn_pub.publish(msg)

    def _publish_robot_state(self, state):
        msg = RobotControlState()
        msg.state = state
        self._robot_state_pub.publish(msg)

    def _publish_step_name(self):
        msg = String()
        if self.step is None:
            msg.data = ''
        else:
            msg.data = '%d/%d %s %s' % (
                self.step_index + 1, len(self.steps), self.step_kind, self.step)
        self.step_pub.publish(msg)

    def _set_state(self, state):
        self.mission_state = state
        self._publish_state()

    def _publish_state(self):
        msg = Int32()
        msg.data = self.mission_state
        self.state_pub.publish(msg)

        active = Bool()
        active.data = self.mission_state == MISSION_RUNNING
        self.active_pub.publish(active)

        self._last_state_publish = self._now()


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._publish_cmd(0.0, 0.0, 0.0, stop=True)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
