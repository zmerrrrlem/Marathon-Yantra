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
    ANCHOR_M, HEADING_ABORTED, HEADING_DONE, MISSION_RUNNING, MissionNode,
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


class _Log:
    def warn(self, *args):
        pass

    def error(self, *args):
        pass

    def info(self, *args):
        pass


def _bare_walk_node(kind='walk', step=None):
    node = MissionNode.__new__(MissionNode)
    node.odom_distance = 0.0
    node.topic_distance = None
    node.topic_distance_time = None
    node.walk_carry = 0.0
    node.step_odom_start = 0.0
    node.step_topic_start = None
    node.step_kind = kind
    node.step = step if step is not None else {'distance': 50.0, 'speed': 0.06}
    node.mission_state = MISSION_RUNNING
    node.paused = False
    node.step_started = 0.0
    node._last_state_publish = 1e18
    node._now = lambda: 100.0
    node.get_logger = lambda: _Log()
    node._publish_step_name = lambda: None
    node._publish_state = lambda: None
    node._publish_turn = lambda angle: None
    node._abort_mission = lambda reason: None
    return node


def test_walk_step_completes_in_tick():
    node = _bare_walk_node()
    node.step = {'distance': 5.0, 'speed': 0.06}
    node.step_odom_start = 0.0
    node.odom_distance = 5.1
    completed = []
    node._complete_step = lambda: completed.append(True)

    node._tick()

    assert completed == [True]


def test_second_walk_step_reanchors_distance():
    node = _bare_walk_node()
    node.step = {'distance': 5.0, 'speed': 0.06}
    node._enter_step()
    node.odom_distance = 5.0
    assert node._walk_progress() == 5.0

    # What _advance_step does between steps.
    node.walk_carry = 0.0
    node._enter_step()

    assert node.step_odom_start == 5.0
    assert node._walk_progress() == 0.0


def test_resume_keeps_progress_without_double_counting():
    node = _bare_walk_node()
    node.step = {'distance': 50.0, 'speed': 0.06}
    node.step_odom_start = 0.0
    node.odom_distance = 10.0
    node.walk_carry = node._walk_progress()  # _pause() stores this
    node._enter_step()                       # _restart_current_step()

    assert node.step_odom_start == 10.0
    node.odom_distance = 12.0
    assert node._walk_progress() == 12.0


def test_walk_backward_progress_and_negative_command():
    node = _bare_walk_node('walk_backward', {'distance': 3.0, 'speed': 0.08})
    node.step_odom_start = 0.0
    node.odom_distance = 1.5
    assert node._walk_progress_backward() == 1.5

    published = []
    node._publish_cmd = lambda vx, vy, wz, stop=False: published.append(
        (vx, vy, wz, stop))
    node._cmd_timer()

    assert published == [(-0.08, 0.0, 0.0, False)]


def test_walk_backward_completes_in_tick():
    node = _bare_walk_node('walk_backward', {'distance': 3.0, 'speed': 0.08})
    node.step_odom_start = 0.0
    node.odom_distance = 3.0
    completed = []
    node._complete_step = lambda: completed.append(True)

    node._tick()

    assert completed == [True]


# --- ThermalGuard + safety + mode YAML tests ---
from std_msgs.msg import Float32, Int32  # noqa: E402
from yantra_msgs.msg import RobotControlState  # noqa: E402
from yantra_mission.thermal_guard import (  # noqa: E402
    THERMAL_NORMAL, THERMAL_PAUSED, THERMAL_SLOW, THERMAL_WARN, ThermalGuard, ThermalParams,
)

MARATHON_FILE = os.path.join(
    REPO_ROOT, 'src', 'yantra_mission', 'config', 'modes', 'mission_marathon.yaml')
SPRINT_FILE = os.path.join(
    REPO_ROOT, 'src', 'yantra_mission', 'config', 'modes', 'mission_sprint.yaml')


def test_thermal_guard_disabled_passthrough():
    g = ThermalGuard(ThermalParams(enabled=False, warn_c=60.0, slow_c=65.0, pause_c=70.0))
    changed, state, scale, should_pause = g.update(85.0)
    assert not changed
    assert state == THERMAL_NORMAL
    assert scale == 1.0
    assert not should_pause


def test_thermal_guard_hysteresis():
    g = ThermalGuard(ThermalParams(enabled=True, warn_c=60.0, slow_c=65.0, pause_c=70.0, resume_c=58.0, slow_factor=0.6))
    assert g.update(50.0) == (False, THERMAL_NORMAL, 1.0, False)
    assert g.update(61.0) == (True, THERMAL_WARN, 1.0, False)
    assert g.update(66.0) == (True, THERMAL_SLOW, 0.6, False)
    # Slow hysteresis stays SLOW above resume_c even if below slow_c
    assert g.update(61.0) == (False, THERMAL_SLOW, 0.6, False)
    assert g.update(71.0) == (True, THERMAL_PAUSED, 0.0, True)
    # Must stay PAUSED until temp <= resume_c (58.0)
    assert g.update(64.0) == (False, THERMAL_PAUSED, 0.0, True)
    assert g.update(59.0) == (False, THERMAL_PAUSED, 0.0, True)
    assert g.update(58.0) == (True, THERMAL_NORMAL, 1.0, False)


def test_mode_yamls_populate_thermal_brake_and_resume():
    _init_ros()
    node = _bare_walk_node()
    node.mode = 'marathon'
    node.thermal_guard = ThermalGuard(ThermalParams())
    node.resume_after_fall = True
    node.default_finish_brake_distance = 0.0

    steps_m = MissionNode._load_mission(node, MARATHON_FILE)
    assert len(steps_m) >= 3
    assert node.thermal_guard.p.enabled is True
    assert node.thermal_guard.p.slow_factor == 0.6
    assert node.resume_after_fall is True

    steps_s = MissionNode._load_mission(node, SPRINT_FILE)
    assert len(steps_s) >= 2
    assert node.thermal_guard.p.enabled is False
    assert node.resume_after_fall is False
    assert abs(node.default_finish_brake_distance - 0.3) < 1e-6


def test_cmd_timer_scales_speed_and_applies_default_finish_brake():
    node = _bare_walk_node('walk', {'distance': 3.0, 'speed': 0.20})
    node.thermal_guard = ThermalGuard(ThermalParams(enabled=True, slow_c=65.0, slow_factor=0.6))
    node.thermal_guard.update(66.0)
    node.default_finish_brake_distance = 0.5
    node.step_odom_start = 0.0
    node.odom_distance = 2.75  # 0.25 m remaining -> brake factor = 0.5
    published = []
    node._publish_cmd = lambda vx, vy, wz, stop=False: published.append((vx, vy, wz, stop))

    node._cmd_timer()

    assert len(published) == 1
    assert abs(published[0][0] - (0.20 * 0.6 * 0.5)) < 1e-6


def test_mission_aborts_on_hardware_problem_and_error_count():
    aborts = []
    node = _bare_walk_node()
    node.mode = 'marathon'
    node.fall_pause_enabled = True
    node.fall_paused = False
    node.thermal_paused = False
    node.resume_after_fall = True
    node._abort_mission = lambda r: aborts.append(r)

    node._robot_state_cb(RobotControlState(state=RobotControlState.HARDWARE_PROBLEM))
    node._hw_error_cb(Int32(data=2))

    assert len(aborts) == 2
    assert 'hardware' in aborts[0].lower()
    assert 'hardware' in aborts[1].lower()


def test_thermal_pause_and_cooldown_resume():
    node = _bare_walk_node()
    node.mode = 'marathon'
    node.fall_paused = False
    node.thermal_paused = False
    node.resume_after_fall = True
    node.resume_settle_s = 1.0
    node.resume_at = None
    node.thermal_guard = ThermalGuard(ThermalParams(enabled=True, warn_c=60.0, slow_c=65.0, pause_c=70.0, resume_c=58.0))

    node._thermal_cb(Float32(data=71.0))
    assert node.paused is True
    assert node.thermal_paused is True

    node._thermal_cb(Float32(data=57.0))
    assert node.thermal_paused is False
    assert node.resume_at == 101.0
