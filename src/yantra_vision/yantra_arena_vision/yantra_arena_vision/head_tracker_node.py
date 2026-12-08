#!/usr/bin/env python3
"""ROS 2 node controlling head_pan and head_tilt to follow arena markers."""

from dataclasses import fields
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32, String

from yantra_msgs.msg import ArenaMarker, RobotControlState
from yantra_arena_vision.head_tracker_core import (
    HEAD_STATE_NAMES,
    HeadTrackerCore,
    HeadTrackerParams,
)


class HeadTrackerNode(Node):
    """Drives /head_position_controller/commands from /vision/arena_marker."""

    def __init__(self):
        super().__init__('head_tracker')

        self.declare_parameter('cmd_topic', '/head_position_controller/commands')
        self.declare_parameter('marker_topic', '/vision/arena_marker')
        self.declare_parameter('rate_hz', 25.0)

        params = HeadTrackerParams()
        for f in fields(HeadTrackerParams):
            self.declare_parameter(f.name, getattr(params, f.name))
            val = self.get_parameter(f.name).value
            setattr(params, f.name, type(getattr(params, f.name))(val))

        self.cmd_topic = self.get_parameter('cmd_topic').value
        self.marker_topic = self.get_parameter('marker_topic').value
        rate_hz = max(1.0, float(self.get_parameter('rate_hz').value))

        self.core = HeadTrackerCore(params)
        self._started_wall = time.monotonic()
        self._last_logged_state = None

        self.cmd_pub = self.create_publisher(Float64MultiArray, self.cmd_topic, 10)
        self.state_pub = self.create_publisher(String, '/head_tracker/state', 10)

        self.create_subscription(ArenaMarker, self.marker_topic, self._marker_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 10)
        self.create_subscription(RobotControlState, '/robot_state', self._robot_state_cb, 10)
        self.create_subscription(Int32, '/arena_nav/state', self._nav_state_cb, 10)

        self.create_timer(1.0 / rate_hz, self._timer_cb)
        self.get_logger().info(
            'head_tracker ready (marker_topic=%s -> cmd_topic=%s)'
            % (self.marker_topic, self.cmd_topic)
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _marker_cb(self, msg: ArenaMarker):
        self.core.on_marker(float(msg.dx), float(msg.dy), self._now())

    def _joint_state_cb(self, msg: JointState):
        try:
            pan_idx = msg.name.index('head_pan')
            tilt_idx = msg.name.index('head_tilt')
        except ValueError:
            return
        if pan_idx < len(msg.position) and tilt_idx < len(msg.position):
            self.core.on_joint_state(
                float(msg.position[pan_idx]),
                float(msg.position[tilt_idx]),
            )

    def _robot_state_cb(self, msg: RobotControlState):
        self.core.on_robot_state(int(msg.state))

    def _nav_state_cb(self, msg: Int32):
        self.core.on_nav_state(int(msg.data))

    def _timer_cb(self):
        if (
            not self.core.initialized_from_joints
            and (time.monotonic() - self._started_wall) < 2.0
        ):
            return

        pan, tilt = self.core.update(self._now())
        self.cmd_pub.publish(Float64MultiArray(data=[float(pan), float(tilt)]))

        state_name = HEAD_STATE_NAMES.get(self.core.state, str(self.core.state))
        self.state_pub.publish(String(data=state_name))
        if self.core.state != self._last_logged_state:
            self._last_logged_state = self.core.state
            self.get_logger().info(
                'head_tracker -> %s (pan=%.2f, tilt=%.2f rad)' % (state_name, pan, tilt)
            )


def main(args=None):
    rclpy.init(args=args)
    node = HeadTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
