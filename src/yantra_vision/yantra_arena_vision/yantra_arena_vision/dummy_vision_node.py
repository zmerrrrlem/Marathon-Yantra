#!/usr/bin/env python3
"""Dummy arena vision node backed by Gazebo ground-truth robot pose."""

import math
import os
import threading
import time
from typing import Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node

from yantra_msgs.msg import ArenaMarker
from yantra_arena_vision.arena_map import (
    VirtualCameraParams,
    find_visible_marker,
    parse_marathon_sdf,
    yaw_from_quaternion,
)


class DummyVisionNode(Node):
    """Simulates a head camera marker detector from Gazebo poses and an arena SDF."""

    def __init__(self):
        super().__init__('dummy_arena_vision')

        self.declare_parameter('world_sdf', '')
        self.declare_parameter('gz_pose_topic', '/world/fira_marathon/dynamic_pose/info')
        self.declare_parameter('robot_model_name', 'yantra')
        self.declare_parameter('output_topic', '/vision/arena_marker')
        self.declare_parameter('rate_hz', 15.0)
        self.declare_parameter('min_range_m', 0.20)
        self.declare_parameter('max_range_m', 1.80)
        self.declare_parameter('hfov_deg', 58.0)
        self.declare_parameter('max_heading_diff_deg', 65.0)

        world_sdf = self.get_parameter('world_sdf').value
        if not world_sdf:
            world_sdf = os.path.join(
                get_package_share_directory('yantra_description'),
                'worlds',
                'fira_marathon.sdf',
            )
        self.world_sdf = world_sdf
        self.gz_pose_topic = self.get_parameter('gz_pose_topic').value
        self.robot_model_name = self.get_parameter('robot_model_name').value
        self.output_topic = self.get_parameter('output_topic').value
        rate_hz = max(1.0, float(self.get_parameter('rate_hz').value))

        self.cam = VirtualCameraParams(
            min_range_m=float(self.get_parameter('min_range_m').value),
            max_range_m=float(self.get_parameter('max_range_m').value),
            hfov_rad=math.radians(float(self.get_parameter('hfov_deg').value)),
            max_heading_diff_rad=math.radians(
                float(self.get_parameter('max_heading_diff_deg').value)
            ),
        )

        self.markers = parse_marathon_sdf(self.world_sdf)
        self.get_logger().info(
            'dummy_arena_vision: loaded %d markers from %s (gz_pose_topic=%s, model=%s)'
            % (len(self.markers), self.world_sdf, self.gz_pose_topic, self.robot_model_name)
        )

        self._lock = threading.Lock()
        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self._first_pose_logged = False
        self._seen_names = set()
        self._missing_pose_warned = False
        self._started_wall = time.monotonic()

        self.marker_pub = self.create_publisher(ArenaMarker, self.output_topic, 10)
        self._gz_node = GzNode()
        self._gz_node.subscribe(Pose_V, self.gz_pose_topic, self._gz_pose_cb)
        self.create_timer(1.0 / rate_hz, self._timer_cb)

    def _gz_pose_cb(self, msg: Pose_V):
        matched = None
        with self._lock:
            for p in msg.pose:
                if p.name and len(self._seen_names) < 20:
                    self._seen_names.add(p.name)
                if p.name == self.robot_model_name:
                    matched = p
                    break

            if matched is None:
                return

            ori = matched.orientation
            pos = matched.position
            yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
            self.robot_pose = (float(pos.x), float(pos.y), yaw)
            log_first = not self._first_pose_logged
            if log_first:
                self._first_pose_logged = True

        if log_first:
            self.get_logger().info(
                'dummy_arena_vision: received pose for "%s" at (%.2f, %.2f, %.1f deg)'
                % (matched.name, pos.x, pos.y, math.degrees(yaw))
            )

    def _timer_cb(self):
        with self._lock:
            pose = self.robot_pose
            seen = sorted(self._seen_names)

        if pose is None:
            if (
                not self._missing_pose_warned
                and (time.monotonic() - self._started_wall) > 2.0
            ):
                self._missing_pose_warned = True
                self.get_logger().warn(
                    'dummy_arena_vision: no pose yet for "%s" on %s (seen names: %s)'
                    % (self.robot_model_name, self.gz_pose_topic, seen)
                )
            return

        rx, ry, ryaw = pose
        obs = find_visible_marker(self.markers, rx, ry, ryaw, self.cam)
        if obs is None:
            return

        msg = ArenaMarker()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.kind = obs.kind
        msg.marker_name = obs.name
        msg.dx = float(obs.dx)
        msg.dy = float(obs.dy)
        msg.bearing_rad = float(obs.bearing_rad)
        msg.confidence = float(obs.confidence)
        self.marker_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DummyVisionNode()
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
