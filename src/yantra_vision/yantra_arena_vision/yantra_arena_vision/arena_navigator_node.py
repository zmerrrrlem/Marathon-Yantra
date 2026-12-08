#!/usr/bin/env python3
"""ROS 2 node driving Yantra through the marathon arena from /vision/arena_marker."""

from dataclasses import fields
from typing import Optional

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Int32, String

from yantra_msgs.msg import ArenaMarker, RobotControlState
from yantra_arena_vision.navigator_core import (
    ArenaNavigatorCore,
    NAV_STATE_NAMES,
    NavOutput,
    NavParams,
)


class ArenaNavigatorNode(Node):
    """Connects /vision/arena_marker detections to /cmd_vel_raw and /heading/turn_deg."""

    def __init__(self):
        super().__init__('arena_navigator')

        self.declare_parameter('auto_start', False)
        self.declare_parameter('cmd_topic', '/cmd_vel_raw')
        self.declare_parameter('marker_topic', '/vision/arena_marker')
        self.declare_parameter('cmd_rate_hz', 10.0)

        params = NavParams()
        for f in fields(NavParams):
            self.declare_parameter(f.name, getattr(params, f.name))
            val = self.get_parameter(f.name).value
            setattr(params, f.name, type(getattr(params, f.name))(val))

        self.auto_start = bool(self.get_parameter('auto_start').value)
        self._pending_auto_start = self.auto_start
        self._walk_ready = False
        self.cmd_topic = self.get_parameter('cmd_topic').value
        self.marker_topic = self.get_parameter('marker_topic').value
        cmd_rate_hz = max(1.0, float(self.get_parameter('cmd_rate_hz').value))

        self.core = ArenaNavigatorCore(params)
        self.distance_m: Optional[float] = None
        self.last_published_state: Optional[int] = None
        self.last_published_event: str = ''

        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.turn_pub = self.create_publisher(Float64, '/heading/turn_deg', 10)
        self.set_heading_pub = self.create_publisher(Float64, '/heading/set_target', 10)
        self.robot_state_pub = self.create_publisher(RobotControlState, '/robot_state', 10)
        self.state_pub = self.create_publisher(Int32, '/arena_nav/state', 10)
        self.status_pub = self.create_publisher(String, '/arena_nav/status', 10)

        self.create_subscription(ArenaMarker, self.marker_topic, self._marker_cb, 10)
        self.create_subscription(Int32, '/heading/state', self._heading_cb, 10)
        self.create_subscription(Float64, '/heading/yaw', self._heading_yaw_cb, 10)
        self.create_subscription(RobotControlState, '/robot_state', self._robot_state_cb, 10)
        self.create_subscription(Int32, '/walk_status', self._walk_status_cb, 10)
        self.create_subscription(Float64, '/walk_distance_m', self._distance_cb, 10)
        self.create_subscription(String, '/arena_nav/command', self._command_cb, 10)

        self.create_timer(1.0 / cmd_rate_hz, self._timer_cb)

        self.get_logger().info(
            'arena_navigator ready (auto_start=%s, marker_topic=%s, cmd_topic=%s)'
            % (self.auto_start, self.marker_topic, self.cmd_topic)
        )
        self._publish_status()

        if self.auto_start:
            self.get_logger().info('arena_navigator: waiting for /walk_status before auto_start')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _marker_cb(self, msg: ArenaMarker):
        self.core.on_marker(
            msg.kind,
            msg.marker_name,
            float(msg.dx),
            float(msg.dy),
            self._now(),
        )

    def _heading_cb(self, msg: Int32):
        self.core.on_heading_state(int(msg.data), self._now())

    def _heading_yaw_cb(self, msg: Float64):
        self.core.on_heading_yaw(float(msg.data))

    def _robot_state_cb(self, msg: RobotControlState):
        self.core.on_robot_state(int(msg.state), self._now())

    def _walk_status_cb(self, _msg: Int32):
        self._walk_ready = True

    def _distance_cb(self, msg: Float64):
        self.distance_m = float(msg.data)

    def _command_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        now = self._now()
        if cmd in ('start', 'restart', 'run'):
            self._pending_auto_start = False
            out = self.core.start(now)
            self._apply_output(out)
        elif cmd == 'pause':
            self.core.pause(now)
        elif cmd in ('resume', 'continue'):
            self.core.resume(now)
        elif cmd == 'stop':
            self._pending_auto_start = False
            self.core.stop(now, reason='user requested stop')
            self._publish_cmd(0.0, 0.0, 0.0, stop=True)
        else:
            self.get_logger().warn('arena_navigator: unknown command "%s"' % msg.data)
        self._publish_status()

    def _timer_cb(self):
        if self._pending_auto_start and self._walk_ready:
            self._pending_auto_start = False
            out = self.core.start(self._now())
            self._apply_output(out)
            self._publish_status()
            return
        out = self.core.update(self._now(), self.distance_m)
        self._apply_output(out)
        self._publish_status()

    def _apply_output(self, out: NavOutput):
        if out.request_walking_init:
            msg = RobotControlState()
            msg.state = RobotControlState.WALKING_INIT
            self.robot_state_pub.publish(msg)
        if out.turn_deg is not None:
            self.turn_pub.publish(Float64(data=float(out.turn_deg)))
        if out.set_heading_rad is not None:
            self.set_heading_pub.publish(Float64(data=float(out.set_heading_rad)))
        if out.publish_cmd:
            self._publish_cmd(out.vx, out.vy, out.wz, stop=out.stop)

    def _publish_cmd(self, vx: float, vy: float, wz: float, stop: bool = False):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        msg.angular.x = 1.0 if stop else 0.0
        self.cmd_pub.publish(msg)

    def _publish_status(self):
        state = self.core.state
        event = self.core.last_event
        if state != self.last_published_state or event != self.last_published_event:
            self.get_logger().info(
                'arena_navigator [%s]: %s'
                % (NAV_STATE_NAMES.get(state, str(state)), event)
            )
            self.last_published_state = state
            self.last_published_event = event
        self.state_pub.publish(Int32(data=int(state)))
        self.status_pub.publish(
            String(data='%s: %s' % (NAV_STATE_NAMES.get(state, str(state)), event))
        )


def main(args=None):
    rclpy.init(args=args)
    node = ArenaNavigatorNode()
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
