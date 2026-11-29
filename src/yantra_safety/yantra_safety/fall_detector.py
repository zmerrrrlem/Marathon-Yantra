#!/usr/bin/env python3
"""Fall detector node for Yantra humanoid.

Subscribes to the IMU and publishes yantra_msgs/RobotControlState on /robot_state
when the fall state changes. The logic lives in fall_logic.py (ROS-free, tested).

  UPRIGHT -> FALLING  tilt > tilt_fall_deg for confirm_time, or tipping rate about
                      the horizontal axes > gyro_fall_rads while tilt > tilt_warn_deg
  FALLING -> FALLEN   tilt > tilt_fallen_deg for fallen_time
  FALLING -> UPRIGHT  back below tilt_warn_deg and calm for catch_time (robot caught itself)
  FALLEN  -> UPRIGHT  tilt < tilt_warn_deg for recover_time (only if auto_recover),
                      otherwise publish std_msgs/Empty on /fall_detector/reset once upright

Tilt is heading-independent and covers sideways falls.

Published topics:
  /robot_state          (yantra_msgs/msg/RobotControlState) on state change
  /fall_detector/state  (std_msgs/msg/Int32)   0 UPRIGHT, 1 FALLING, 2 FALLEN, 10 Hz
  /fall_detector/tilt   (std_msgs/msg/Float64) tilt in degrees, for tuning
"""

from dataclasses import fields

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty, Float64, Int32
from yantra_msgs.msg import RobotControlState

from yantra_safety.fall_logic import (  # noqa: F401  (re-exported for tests / users)
    FallLogic, FallParams, STATE_FALLEN, STATE_FALLING, STATE_NAMES, STATE_UPRIGHT,
)


class FallDetector(Node):
    """Fall detection using heading-independent IMU tilt and tipping rate."""

    def __init__(self):
        super().__init__('fall_detector')

        self.declare_parameter('imu_topic', '/imu_sensor_broadcaster/imu')
        self.declare_parameter('enabled', True)
        defaults = FallParams()
        for f in fields(FallParams):
            self.declare_parameter(f.name, getattr(defaults, f.name))

        params = FallParams()
        for f in fields(FallParams):
            value = self.get_parameter(f.name).value
            setattr(params, f.name, type(getattr(defaults, f.name))(value))
        self.logic = FallLogic(params)
        self.enabled = bool(self.get_parameter('enabled').value)
        imu_topic = self.get_parameter('imu_topic').value

        self.robot_state_pub = self.create_publisher(RobotControlState, 'robot_state', 10)
        self.state_debug_pub = self.create_publisher(Int32, 'fall_detector/state', 10)
        self.tilt_pub = self.create_publisher(Float64, 'fall_detector/tilt', 10)

        self.create_subscription(Imu, imu_topic, self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(Empty, 'fall_detector/reset', self.reset_callback, 10)
        self.create_timer(0.1, self.debug_timer)

        self.get_logger().info(
            'Fall detector: imu=%s enabled=%s fall=%.0f deg fallen=%.0f deg auto_recover=%s'
            % (imu_topic, self.enabled, params.tilt_fall_deg, params.tilt_fallen_deg, params.auto_recover))

    @property
    def current_state(self):
        """Current fall state (STATE_UPRIGHT / STATE_FALLING / STATE_FALLEN)."""
        return self.logic.state

    def imu_callback(self, msg: Imu):
        """Process IMU data and publish robot_state on a state change."""
        if not self.enabled:
            return
        q = msg.orientation
        now = self.get_clock().now().nanoseconds * 1e-9
        new_state = self.logic.update(q.x, q.y, q.z, q.w,
                                      msg.angular_velocity.x, msg.angular_velocity.y, now)
        if new_state is not None:
            self.get_logger().warn(self.logic.last_event)
            self.publish_state(new_state)

    def reset_callback(self, _msg):
        """Manual recovery after a fall when auto_recover is disabled."""
        new_state = self.logic.reset()
        if new_state is None:
            self.get_logger().warn('reset ignored: not FALLEN or robot not upright yet')
            return
        self.get_logger().info(self.logic.last_event)
        self.publish_state(new_state)

    def debug_timer(self):
        """Publish state and tilt for monitoring."""
        self.state_debug_pub.publish(Int32(data=int(self.logic.state)))
        self.tilt_pub.publish(Float64(data=float(self.logic.tilt_deg)))

    def publish_state(self, state: int):
        """Publish the robot state message."""
        msg = RobotControlState()
        msg.state = int(state)
        self.robot_state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FallDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Do not publish CONTROLLABLE on shutdown: the robot may still be lying on the ground.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
