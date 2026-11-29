"""Unit tests for the fall detector node."""

import math

import pytest
import rclpy
from sensor_msgs.msg import Imu
from yantra_msgs.msg import RobotControlState

from yantra_safety.fall_detector import (
    FallDetector,
    STATE_FALLEN,
    STATE_FALLING,
    STATE_UPRIGHT,
)


@pytest.fixture
def node():
    rclpy.init()
    node = FallDetector()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _tilted_imu(pitch_deg):
    msg = Imu()
    pitch_rad = math.radians(pitch_deg)
    msg.orientation.x = 0.0
    msg.orientation.y = 0.0
    msg.orientation.z = math.sin(pitch_rad / 2.0)
    msg.orientation.w = math.cos(pitch_rad / 2.0)
    return msg


def test_node_initialization(node):
    assert node.current_state == STATE_UPRIGHT
    assert node.robot_state_pub is not None
    assert node.state_debug_pub is not None


def test_upright_state_publishing(node):
    assert node.current_state == STATE_UPRIGHT
    node.publish_state(STATE_UPRIGHT)
    assert node.current_state == STATE_UPRIGHT


def test_falling_state_transition(node):
    node.confirm_time = 0.0
    node.imu_callback(_tilted_imu(60.0))
    assert node.current_state == STATE_FALLING


def test_fallen_state_persistence(node):
    node.confirm_time = 0.0
    node.imu_callback(_tilted_imu(80.0))
    assert node.current_state == STATE_FALLING
    # Pretend the FALLING state has already been sustained long enough.
    node.state_timer = 0.6
    node.imu_callback(_tilted_imu(80.0))
    assert node.current_state == STATE_FALLEN


def test_robot_control_state_msg_format():
    assert RobotControlState.CONTROLLABLE == 0
    assert RobotControlState.FALLING == 1
    assert RobotControlState.FALLEN == 2
    assert RobotControlState.GETTING_UP == 3
    assert RobotControlState.WALKING_INIT == 16


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
