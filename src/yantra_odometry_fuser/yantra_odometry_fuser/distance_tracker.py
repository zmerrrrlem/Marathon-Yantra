#!/usr/bin/env python3
"""Cumulative distance tracker for the Yantra marathon.

Subscribes to the fused odometry (/odometry/filtered) and falls back to the raw
walk-engine odometry (/walk_engine_odometry) whenever the fuser is silent, so the
distance keeps counting even if the EKF is not running.

Published topics:
  /walk_distance_m          (std_msgs/Float64) cumulative planar metres walked
  /walk_distance_completed  (std_msgs/Bool)    True once target_distance is reached

Services:
  /walk_distance_reset      (std_srvs/Trigger) zero the counter

Parameters:
  target_distance        target distance for the marathon, metres (400.0)
  odom_topic             preferred odometry source (/odometry/filtered)
  fallback_odom_topic    fallback odometry source (/walk_engine_odometry)
  fallback_after         seconds without preferred odometry before falling back (0.5)
  publish_rate           rate of /walk_distance_m and /walk_distance_completed (10.0)
  reset_service          create /walk_distance_reset (true)
  anchor_distance        metres between counted points; filters trunk sway (0.10)
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Bool
from std_srvs.srv import Trigger


class DistanceTracker(Node):
    """Tracks cumulative distance walked from fused (or raw) odometry."""

    def __init__(self):
        super().__init__('distance_tracker')

        # --- Parameters ---
        self.declare_parameter('target_distance', 400.0)
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('fallback_odom_topic', '/walk_engine_odometry')
        self.declare_parameter('fallback_after', 0.5)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('reset_service', True)
        # Walk odometry follows the trunk, which sways sideways every step. Summing every
        # sample counts that zigzag (~25 % too much at 0.06 m/s), so a segment is only
        # added once the robot is this far from the last counted point.
        self.declare_parameter('anchor_distance', 0.10)

        self.target_distance = self.get_parameter('target_distance').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.fallback_odom_topic = self.get_parameter('fallback_odom_topic').value
        self.fallback_after = self.get_parameter('fallback_after').value
        publish_rate = self.get_parameter('publish_rate').value
        self.reset_service_enabled = self.get_parameter('reset_service').value
        self.anchor_distance = max(0.0, float(self.get_parameter('anchor_distance').value))

        # --- State ---
        self.total_distance = 0.0
        self.completed = False
        self._last_pos = None
        # Per-source last position and source tracking, so alternation between preferred
        # and fallback does not re-anchor on every message.
        self._last_source = None
        self._preferred_pos = None
        self._raw_pos = None
        self._preferred_last_time = None

        # --- Publishers ---
        self.distance_pub = self.create_publisher(Float64, '/walk_distance_m', 10)
        self.completed_pub = self.create_publisher(Bool, '/walk_distance_completed', 10)

        # --- Subscribers ---
        self.create_subscription(
            Odometry, self.odom_topic, self._preferred_cb, 10)
        if self.fallback_odom_topic and self.fallback_odom_topic != self.odom_topic:
            self.create_subscription(
                Odometry, self.fallback_odom_topic, self._fallback_cb, 10)

        # --- Service ---
        if self.reset_service_enabled:
            self.create_service(Trigger, '/walk_distance_reset', self._reset_cb)

        # --- Timer ---
        rate = max(1.0, float(publish_rate))
        self.create_timer(1.0 / rate, self._publish)

        self.get_logger().info(
            'distance_tracker: %s (fallback %s), target %.1f m'
            % (self.odom_topic, self.fallback_odom_topic, self.target_distance))

    # ------------------------------------------------------------------ inputs
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _preferred_cb(self, msg):
        self._preferred_last_time = self._now()
        self._update(msg, 'filtered')

    def _fallback_cb(self, msg):
        now = self._now()
        if (self._preferred_last_time is not None
                and now - self._preferred_last_time < self.fallback_after):
            return
        self._update(msg, 'raw')

    def _update(self, msg, source):
        pos = msg.pose.pose.position
        current = (pos.x, pos.y)

        # Explicitly detect non-finite input and re-anchor without counting
        if math.isnan(current[0]) or math.isnan(current[1]) or math.isinf(current[0]) or math.isinf(current[1]):
            # Non-finite position: re-anchor but do not count a segment
            if self._last_source != source or self._last_pos is None:
                self._last_pos = current
                self._last_source = source
            return

        # Determine if this is a source switch
        is_switch = (self._last_source != source) if self._last_source is not None else True

        if source == 'filtered':
            # Use preferred position for this source if available, otherwise current
            if self._preferred_pos is not None:
                last_pos = self._preferred_pos
            else:
                last_pos = self._last_pos if self._last_pos is not None else current
            self._preferred_pos = current
        else:
            # raw source
            if self._raw_pos is not None:
                last_pos = self._raw_pos
            else:
                last_pos = self._last_pos if self._last_pos is not None else current
            self._raw_pos = current

        if is_switch or self._last_pos is None:
            # First sample, or switched source: re-anchor without adding a jump
            if self._last_pos is not None and is_switch:
                self.get_logger().info('distance source switched to %s' % source)
            self._last_pos = current
            self._last_source = source
            return

        segment = math.hypot(current[0] - self._last_pos[0], current[1] - self._last_pos[1])
        if segment >= 1.0:
            # Teleport (odometry reset, simulation glitch): re-anchor, do not count
            self._last_pos = current
        elif segment >= self.anchor_distance:
            self.total_distance += segment
            self._last_pos = current

        if not self.completed and self.total_distance >= self.target_distance:
            self.completed = True
            self.get_logger().info(
                'distance target reached: %.2f m' % self.total_distance)

    def _reset_cb(self, request, response):
        self.total_distance = 0.0
        self.completed = False
        self._last_pos = None
        self._last_source = None
        self.get_logger().info('distance counter reset')
        response.success = True
        response.message = 'distance counter reset'
        return response

    # ----------------------------------------------------------------- outputs
    def _publish(self):
        dist = Float64()
        dist.data = self.total_distance
        self.distance_pub.publish(dist)

        done = Bool()
        done.data = self.completed
        self.completed_pub.publish(done)


def main(args=None):
    rclpy.init(args=args)
    node = DistanceTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
