#!/usr/bin/env python3
"""Autonomous get-up recovery supervisor for Yantra humanoid."""

from dataclasses import fields

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Int32
from yantra_msgs.msg import RobotControlState

from yantra_safety.recovery_logic import RecoveryLogic, RecoveryParams


class RecoveryManager(Node):
    """Triggers RobotControlState.GETTING_UP after a fall when auto_getup is enabled."""

    def __init__(self):
        super().__init__('recovery_manager')

        defaults = RecoveryParams()
        for f in fields(RecoveryParams):
            self.declare_parameter(f.name, getattr(defaults, f.name))

        params = RecoveryParams()
        for f in fields(RecoveryParams):
            val = self.get_parameter(f.name).value
            setattr(params, f.name, type(getattr(defaults, f.name))(val))

        self.logic = RecoveryLogic(params)
        self.robot_state = None
        self.tilt_deg = 0.0

        self.robot_state_pub = self.create_publisher(RobotControlState, 'robot_state', 10)
        self.attempts_pub = self.create_publisher(Int32, 'recovery_manager/attempts', 10)

        self.create_subscription(RobotControlState, 'robot_state', self._robot_state_cb, 10)
        self.create_subscription(Float64, 'fall_detector/tilt', self._tilt_cb, 10)
        self.create_timer(0.1, self._tick)

        self.get_logger().info(
            'Recovery manager: auto_getup=%s settle=%.1fs timeout=%.1fs max_attempts=%d'
            % (params.auto_getup, params.settle_delay_s, params.attempt_timeout_s, params.max_attempts))

    def _robot_state_cb(self, msg: RobotControlState):
        self.robot_state = int(msg.state)

    def _tilt_cb(self, msg: Float64):
        self.tilt_deg = float(msg.data)

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        next_state = self.logic.update(self.robot_state, self.tilt_deg, now)
        if next_state is not None:
            self.get_logger().warn(self.logic.last_event)
            self.robot_state = next_state
            out = RobotControlState()
            out.state = int(next_state)
            self.robot_state_pub.publish(out)
        self.attempts_pub.publish(Int32(data=int(self.logic.attempts)))


def main(args=None):
    rclpy.init(args=args)
    node = RecoveryManager()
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
