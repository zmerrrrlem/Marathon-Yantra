"""Unit tests for the YAML mission sequencer.

Tests the pure logic (_walk_progress, _fresh_topic_distance, mission YAML parsing)
without needing a running ROS master.
"""

import os
import sys
import time

import rclpy
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yantra_mission.mission_node import (  # noqa: E402
    ANCHOR_M, HEADING_ABORTED, HEADING_DONE, MissionNode,
)

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
MISSION_FILE = os.path.join(
    REPO_ROOT, 'src', 'yantra_mission', 'config', 'mission.yaml')


def _init_ros():
    if not rclpy.ok():
        rclpy.init()


def test_ros_available():
    _init_ros()
    assert rclpy.ok()


def test_mission_yaml_has_valid_steps():
    with open(MISSION_FILE, 'r') as f:
        data = yaml.safe_load(f) or {}
    steps = data.get('mission', [])
    assert len(steps) >= 1, 'mission should contain at least one step'
    allowed = {'init', 'walk', 'turn', 'stop', 'walk_backward'}
    kinds = []
    for raw in steps:
        assert isinstance(raw, dict) and len(raw) == 1, 'each step must have exactly one action'
        kind, args = next(iter(raw.items()))
        assert kind in allowed, 'unknown mission action: %s' % kind
        assert isinstance(args, dict)
        kinds.append(kind)
    assert kinds == ['init', 'walk', 'turn', 'walk', 'stop'], kinds


def test_walk_progress_uses_topic_distance_when_fresh():
    _init_ros()
    node = MissionNode.__new__(MissionNode)
    node.topic_distance = 10.0
    node.topic_distance_time = time.time()
    node.step_topic_start = None
    node.odom_distance = 100.0
    node.step_odom_start = 0.0
    node.walk_carry = 0.0
    node._now = time.time

    fresh = node._fresh_topic_distance()
    assert fresh == 10.0

    progress = node._walk_progress()
    # On first use, step_topic_start is anchored to the fresh topic value, so progress is 0.
    assert node.step_topic_start == 10.0
    assert progress == 0.0


def test_walk_progress_accumulates_after_anchor():
    _init_ros()
    node = MissionNode.__new__(MissionNode)
    node.topic_distance = 10.0
    node.topic_distance_time = time.time()
    node.step_topic_start = 10.0  # already anchored at step start
    node.odom_distance = 100.0
    node.step_odom_start = 0.0
    node.walk_carry = 0.0
    node._now = time.time

    progress = node._walk_progress()
    assert progress == 0.0  # topic hasn't moved since anchor

    # Simulate the robot having walked 3 m since the step started.
    node.topic_distance = 13.0
    progress = node._walk_progress()
    assert progress == 3.0


def test_fresh_topic_distance_stale_after_one_second():
    _init_ros()
    node = MissionNode.__new__(MissionNode)
    node.topic_distance = 10.0
    node.topic_distance_time = time.time() - 2.0  # stale
    node._now = time.time

    assert node._fresh_topic_distance() is None


def test_anchor_filters_trunk_sway():
    assert ANCHOR_M == 0.10


def test_turn_state_constants():
    assert HEADING_DONE == 4
    assert HEADING_ABORTED == 5


def test_mission_node_constructs_without_crash():
    _init_ros()
    # Default mission_file resolves via ament_index; fall back to empty if the package
    # is not installed. Either way construction must not raise.
    node = MissionNode()
    assert node is not None
    assert hasattr(node, 'mission_state')
    assert node.mission_state == 0  # MISSION_IDLE
    node.destroy_node()
