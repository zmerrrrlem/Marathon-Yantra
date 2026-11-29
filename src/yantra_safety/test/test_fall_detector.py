"""Unit tests for the fall detection logic (no ROS install needed)."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yantra_safety.fall_logic import (  # noqa: E402
    FallLogic, FallParams, STATE_FALLEN, STATE_FALLING, STATE_UPRIGHT, tilt_from_quaternion,
)

DT = 0.01  # 100 Hz IMU


def quat_rpy(roll_deg, pitch_deg, yaw_deg):
    """Quaternion (x, y, z, w) from roll/pitch/yaw in degrees."""
    r, p, y = (math.radians(a) / 2.0 for a in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def feed(logic, roll, pitch, yaw, seconds, t0=0.0, gyro=(0.0, 0.0)):
    t = t0
    for _ in range(int(round(seconds / DT))):
        t += DT
        logic.update(*quat_rpy(roll, pitch, yaw), gyro[0], gyro[1], t)
    return t


def test_tilt_is_heading_independent():
    for yaw in (0, 60, 100, 180, -135):
        assert math.degrees(tilt_from_quaternion(*quat_rpy(0, 0, yaw))) < 1e-6
        assert abs(math.degrees(tilt_from_quaternion(*quat_rpy(0, 50, yaw))) - 50) < 1e-6


def test_upright_any_heading_never_falls():
    logic = FallLogic()
    for yaw in (0, 90, 100, 179, -179):
        feed(logic, 3, -4, yaw, 2.0)
        assert logic.state == STATE_UPRIGHT


def test_forward_and_sideways_falls_detected():
    for roll, pitch in ((0, 60), (0, -60), (60, 0), (-60, 0), (40, 40)):
        logic = FallLogic()
        feed(logic, roll, pitch, 120, 0.2)
        assert logic.state == STATE_FALLING, (roll, pitch)


def test_short_spikes_do_not_accumulate():
    logic = FallLogic()
    t = 0.0
    for _ in range(50):                      # 50 separate 0.03 s spikes = 1.5 s total
        t = feed(logic, 0, 50, 0, 0.03, t0=t)
        t = feed(logic, 0, 0, 0, 0.2, t0=t)
    assert logic.state == STATE_UPRIGHT


def test_fallen_lying_still_does_not_recover():
    logic = FallLogic()
    t = feed(logic, 0, 85, 0, 1.0)
    assert logic.state == STATE_FALLEN
    feed(logic, 0, 88, 0, 10.0, t0=t)        # lying still, zero rotation
    assert logic.state == STATE_FALLEN


def test_recovers_only_after_upright_for_recover_time():
    logic = FallLogic(FallParams(recover_time=2.0))
    t = feed(logic, 0, 85, 0, 1.0)
    t = feed(logic, 0, 5, 0, 1.5, t0=t)
    assert logic.state == STATE_FALLEN
    feed(logic, 0, 5, 0, 0.7, t0=t)
    assert logic.state == STATE_UPRIGHT


def test_no_auto_recover_needs_manual_reset():
    logic = FallLogic(FallParams(auto_recover=False))
    t = feed(logic, 0, 85, 0, 1.0)
    t = feed(logic, 0, 0, 0, 5.0, t0=t)
    assert logic.state == STATE_FALLEN
    assert logic.reset() == STATE_UPRIGHT


def test_manual_reset_refused_while_lying():
    logic = FallLogic(FallParams(auto_recover=False))
    feed(logic, 0, 85, 0, 1.0)
    assert logic.reset() is None
    assert logic.state == STATE_FALLEN


def test_tipping_rate_triggers_early():
    logic = FallLogic()
    feed(logic, 35, 0, 0, 0.02, gyro=(5.0, 0.0))
    assert logic.state == STATE_FALLING


def test_caught_stumble_returns_upright():
    logic = FallLogic()
    t = feed(logic, 0, 50, 0, 0.1)
    assert logic.state == STATE_FALLING
    feed(logic, 0, 10, 0, 0.5, t0=t)
    assert logic.state == STATE_UPRIGHT


def test_clock_jump_not_counted_as_dwell():
    logic = FallLogic()
    logic.update(*quat_rpy(0, 50, 0), 0, 0, 0.0)
    logic.update(*quat_rpy(0, 50, 0), 0, 0, 0.001)   # tiny real dwell
    logic.update(*quat_rpy(0, 0, 0), 0, 0, 100.0)    # big gap, then upright
    assert logic.state == STATE_UPRIGHT


def test_invalid_quaternion_ignored():
    logic = FallLogic()
    assert logic.update(0, 0, 0, 0, 0, 0, 0.1) is None
    assert logic.state == STATE_UPRIGHT
