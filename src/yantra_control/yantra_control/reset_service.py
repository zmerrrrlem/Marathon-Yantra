#!/usr/bin/env python3
"""Service that returns the robot to its walking start pose.

Calling /reset_pose (std_srvs/Trigger) publishes
yantra_msgs/RobotControlState.WALKING_INIT on /robot_state. quintic_walk then
drives the legs to the initial pose and returns to CONTROLLABLE, without
restarting the controller. Useful between runs.

The message is published several times over a short window so a controller that
starts slightly later still receives it.
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from yantra_msgs.msg import RobotControlState


class ResetService(Node):
    """Provides /reset_pose and publishes WALKING_INIT on request."""

    def __init__(self):
        super().__init__('reset_pose_service')

        self.declare_parameter('repeat_count', 10)
        self.declare_parameter('repeat_period_s', 0.1)

        self.repeat_count = int(self.get_parameter('repeat_count').value)
        self.repeat_period = float(self.get_parameter('repeat_period_s').value)

        self.robot_state_pub = self.create_publisher(
            RobotControlState, '/robot_state', 10)
        self.create_service(Trigger, '/reset_pose', self._reset_cb)

        self._pending = 0
        self.create_timer(max(0.01, self.repeat_period), self._repeat_cb)

        self.get_logger().info('reset_pose service ready at /reset_pose')

    def _reset_cb(self, request, response):
        self._pending = max(1, self.repeat_count)
        self._publish_init()
        self._pending -= 1
        self.get_logger().info('reset_pose: published WALKING_INIT')
        response.success = True
        response.message = 'WALKING_INIT published; robot returning to start pose'
        return response

    def _repeat_cb(self):
        if self._pending <= 0:
            return
        self._publish_init()
        self._pending -= 1

    def _publish_init(self):
        msg = RobotControlState()
        msg.state = RobotControlState.WALKING_INIT
        self.robot_state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ResetService()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
