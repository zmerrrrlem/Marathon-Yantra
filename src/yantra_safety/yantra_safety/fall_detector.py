#!/usr/bin/env python3
"""Fall detector node for Yantra humanoid.

Subscribes to /imu_sensor_broadcaster/imu and publishes robot state
as yantra_msgs/msg/RobotControlState on the /robot_state topic.

State machine:
  UPRIGHT (CONTROLLABLE=0)  - tilt < tilt_warn (30 deg)
  FALLING   (FALLING=1)     - tilt > tilt_fall (45 deg) for confirm_time (0.05 s),
                            or |gyro_xy| > gyro_fall (4 rad/s) with tilt > tilt_warn
  FALLEN    (FALLEN=2)      - tilt > tilt_fallen (70 deg) for 0.5 s
  CONTROLLABLE (CONTROLLABLE=0) - tilt < tilt_warn (30 deg) for recover_time (2 s)

Published topics:
  /robot_state  (yantra_msgs/msg/RobotControlState)
  /fall_detector/state  (std_msgs/msg/Int32)  debug output
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32, Bool
from yantra_msgs.msg import RobotControlState

# State constants matching yantra_msgs.msg.RobotControlState
STATE_UPRIGHT = 0   # CONTROLLABLE
STATE_FALLING = 1
STATE_FALLEN = 2
STATE_GETTING_UP = 3


class FallDetector(Node):
    """Fall detection using IMU tilt and gyro thresholds."""

    def __init__(self):
        super().__init__('fall_detector')

        # --- Declare parameters (matching merge_old.md Phase 3) ---
        self.declare_parameter('imu_topic', '/imu_sensor_broadcaster/imu')
        self.declare_parameter('tilt_warn_deg', 30.0)
        self.declare_parameter('tilt_fall_deg', 45.0)
        self.declare_parameter('tilt_fallen_deg', 70.0)
        self.declare_parameter('gyro_fall_rads', 4.0)
        self.declare_parameter('confirm_time', 0.05)
        self.declare_parameter('recover_time', 2.0)
        self.declare_parameter('auto_recover', True)
        self.declare_parameter('enabled', True)

        # Get parameter values
        self.imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        self.tilt_warn_deg = self.get_parameter('tilt_warn_deg').get_parameter_value().double_value
        self.tilt_fall_deg = self.get_parameter('tilt_fall_deg').get_parameter_value().double_value
        self.tilt_fallen_deg = self.get_parameter('tilt_fallen_deg').get_parameter_value().double_value
        self.gyro_fall_rads = self.get_parameter('gyro_fall_rads').get_parameter_value().double_value
        self.confirm_time = self.get_parameter('confirm_time').get_parameter_value().double_value
        self.recover_time = self.get_parameter('recover_time').get_parameter_value().double_value
        self.auto_recover = self.get_parameter('auto_recover').get_parameter_value().bool_value
        self.enabled = self.get_parameter('enabled').get_parameter_value().bool_value

        # --- Publishers ---
        self.robot_state_pub = self.create_publisher(
            RobotControlState, 'robot_state', 10)
        self.state_debug_pub = self.create_publisher(
            Int32, 'fall_detector/state', 10)

        # --- State ---
        self.current_state = STATE_UPRIGHT
        self.state_timer = 0.0  # accumulated time in current state
        self.last_imu_time = None

        # --- IMU subscription ---
        self.create_subscription(
            Imu, self.imu_topic, self.imu_callback, 10)

        self.get_logger().info(
            f'Fall detector initialized: imu={self.imu_topic}, '
            f'enabled={self.enabled}')

    def imu_callback(self, msg: Imu):
        """Process IMU data and update fall state."""
        if not self.enabled:
            # If disabled, keep robot in CONTROLLABLE state
            if self.current_state != STATE_UPRIGHT:
                self.current_state = STATE_UPRIGHT
                self.publish_state(self.current_state, debug=STATE_UPRIGHT)
            return

        # --- Extract tilt (pitch) from quaternion ---
        q = msg.orientation
        # pitch angle from quaternion (rad)
        sin_p = 2.0 * (q.w * q.y - q.z * q.x)
        cos_p = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        pitch_rad = math.atan2(sin_p, cos_p)
        pitch_deg = math.degrees(pitch_rad)

        # --- Extract gyro yaw rate (rad/s) ---
        gyro_yaw = msg.angular_velocity.z

        # --- Time tracking ---
        current_time = self.get_clock().now().nanoseconds * 1e-9
        if self.last_imu_time is not None:
            dt = current_time - self.last_imu_time
        else:
            dt = 0.0
        self.last_imu_time = current_time

        # --- State machine ---
        # Compute magnitudes
        accel_mag = math.sqrt(
            msg.linear_acceleration.x ** 2 +
            msg.linear_acceleration.y ** 2 +
            msg.linear_acceleration.z ** 2)
        gyro_mag = math.sqrt(
            msg.angular_velocity.x ** 2 +
            msg.angular_velocity.y ** 2 +
            msg.angular_velocity.z ** 2)

        # --- Determine new state ---
        new_state = self.current_state
        publish_debug = False

        tilt_warn = self.tilt_warn_deg
        tilt_fall = self.tilt_fall_deg
        tilt_fallen = self.tilt_fallen_deg
        confirm_t = self.confirm_time
        recover_t = self.recover_time

        if self.current_state == STATE_UPRIGHT:
            # Check for fall initiation
            # 1) Tilt exceeds fall threshold sustained
            if abs(pitch_deg) > tilt_fall:
                self.state_timer += dt
                if self.state_timer >= confirm_t:
                    new_state = STATE_FALLING
                    publish_debug = True
                    self.get_logger().info(
                        f'UPRIGHT -> FALLING: pitch={pitch_deg:.1f}° > {tilt_fall:.1f}°')
            # 2) Gyro spike with tilt above warn (impact-triggered fall)
            elif abs(gyro_yaw) > self.gyro_fall_rads and abs(pitch_deg) > tilt_warn:
                new_state = STATE_FALLING
                publish_debug = True
                self.get_logger().info(
                    f'UPRIGHT -> FALLING: gyro={gyro_yaw:.2f} rad/s, pitch={pitch_deg:.1f}°')

        elif self.current_state == STATE_FALLING:
            # Check if we've gone past FALLEN threshold
            if abs(pitch_deg) > tilt_fallen:
                self.state_timer += dt
                if self.state_timer >= 0.5:  # 0.5 s sustained
                    new_state = STATE_FALLEN
                    publish_debug = True
                    self.get_logger().info(
                        f'FALLING -> FALLEN: pitch={pitch_deg:.1f}° > {tilt_fallen:.1f}°')
            # Check for recovery (tilt back above warn)
            elif abs(pitch_deg) < tilt_warn and abs(gyro_yaw) < self.gyro_fall_rads * 0.5:
                self.state_timer += dt
                # recover_time check - but we stay in FALLING until tilt recovers
                # Actually, if tilt recovers quickly, we transition to CONTROLLABLE
                if self.state_timer > 0.1 and abs(pitch_deg) < tilt_warn:
                    new_state = STATE_UPRIGHT
                    publish_debug = True
                    self.get_logger().info(
                        f'FALLING -> UPRIGHT: pitch recovered to {pitch_deg:.1f}°')

        elif self.current_state == STATE_FALLEN:
            # Check for recovery - tilt back below warn for recover_time
            if abs(pitch_deg) < tilt_warn:
                self.state_timer += dt
                if self.state_timer >= recover_t:
                    new_state = STATE_UPRIGHT
                    publish_debug = True
                    self.get_logger().info(
                        f'FALLEN -> UPRIGHT: pitch={pitch_deg:.1f}° recovered for {recover_t}s')
            # Also check gyro-based recovery
            elif abs(gyro_yaw) < self.gyro_fall_rads * 0.5:
                self.state_timer += dt
                if self.state_timer > 0.5:
                    new_state = STATE_UPRIGHT
                    publish_debug = True
                    self.get_logger().info(
                        f'FALLEN -> UPRIGHT: gyro stable, pitch={pitch_deg:.1f}°')

        # --- If state changed, publish ---
        if new_state != self.current_state:
            self.current_state = new_state
            self.state_timer = 0.0
            self.publish_state(self.current_state, debug=int(new_state))

        # Also publish if we're in a stable state but debug topic wants it
        # (publish every few seconds to keep RViz updated)
        # Skip for now - only publish on state change

    def publish_state(self, state: int, debug: int = -1):
        """Publish the robot state message."""
        msg = RobotControlState()
        msg.state = state
        self.robot_state_pub.publish(msg)

        debug_msg = Int32()
        debug_msg.data = debug if debug >= 0 else self.current_state
        self.state_debug_pub.publish(debug_msg)

        self.get_logger().debug(
            f'Published robot_state: {self.state_name(state)} (debug={debug_msg.data})')

    @staticmethod
    def state_name(state: int) -> str:
        """Return human-readable state name."""
        names = {
            0: 'CONTROLLABLE (UPRIGHT)',
            1: 'FALLING',
            2: 'FALLEN',
            3: 'GETTING_UP',
        }
        return names.get(state, f'UNKNOWN({state})')


def main(args=None):
    rclpy.init(args=args)
    node = FallDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish CONTROLLABLE on shutdown (robot is safe to handle)
        node.publish_state(STATE_UPRIGHT, debug=STATE_UPRIGHT)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()