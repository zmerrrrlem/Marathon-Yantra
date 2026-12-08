"""Unit tests for HeadTrackerCore active pan/tilt marker tracking."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yantra_arena_vision.head_tracker_core import (  # noqa: E402
    HEAD_CENTERED,
    HEAD_FALL_SAFE,
    HEAD_SEARCHING,
    HEAD_TRACKING,
    HeadTrackerCore,
    HeadTrackerParams,
    NAV_TURNING,
    NAV_WALKING,
    compute_look_angles,
    effective_tilt_min,
)


def test_compute_look_angles_geometry():
    p = HeadTrackerParams()
    pan_far, tilt_far = compute_look_angles(1.4, 0.0, p)
    pan_mid, tilt_mid = compute_look_angles(1.0, 0.0, p)
    pan_near, tilt_near = compute_look_angles(0.4, 0.0, p)

    assert math.isclose(pan_far, 0.0, abs_tol=1e-6)
    assert math.isclose(pan_mid, 0.0, abs_tol=1e-6)
    assert math.isclose(pan_near, 0.0, abs_tol=1e-6)
    assert tilt_far < 0.0 and tilt_mid < 0.0 and tilt_near < 0.0
    assert tilt_far > tilt_mid > tilt_near
    assert p.tilt_min_rad <= tilt_near < tilt_far <= p.tilt_max_rad

    pan_left, _ = compute_look_angles(0.8, 0.4, p)
    pan_right, _ = compute_look_angles(0.8, -0.4, p)
    assert pan_left > 0.0
    assert pan_right < 0.0
    assert math.isclose(pan_left, -pan_right, abs_tol=1e-6)


def test_velocity_limiting_and_joint_clamping():
    p = HeadTrackerParams(
        max_pan_vel_rad_s=0.8,
        max_tilt_vel_rad_s=0.6,
        pan_min_rad=-0.55,
        pan_max_rad=0.55,
        tilt_min_rad=-0.75,
        tilt_max_rad=0.25,
        diagonal_tilt_margin_rad=0.20,
    )
    tracker = HeadTrackerCore(p)
    tracker.on_joint_state(0.0, 0.058)
    tracker.on_nav_state(NAV_WALKING)
    tracker.on_marker(0.5, 2.0, now=0.0)

    pan0, tilt0 = tracker.update(0.0)
    assert math.isclose(pan0, 0.0, abs_tol=1e-6)
    assert math.isclose(tilt0, 0.058, abs_tol=1e-6)

    # First 0.1 s step must respect velocity limits and ramp smoothly downward from 0.058
    pan1, tilt1 = tracker.update(0.1)
    assert math.isclose(pan1 - pan0, 0.1 * p.max_pan_vel_rad_s, abs_tol=1e-6)
    assert math.isclose(tilt1 - tilt0, -0.1 * p.max_tilt_vel_rad_s, abs_tol=1e-6)

    # Run long enough to settle: pan must clamp to pan_max_rad
    t = 0.1
    for _ in range(40):
        t += 0.1
        tracker.on_marker(0.5, 2.0, now=t)
        pan_final, tilt_final = tracker.update(t)
    assert math.isclose(pan_final, p.pan_max_rad, abs_tol=1e-3)
    assert p.tilt_min_rad <= tilt_final <= p.tilt_max_rad


def test_tracking_search_centered_and_fall_safe():
    p = HeadTrackerParams(
        lost_timeout_s=0.5,
        max_pan_vel_rad_s=5.0,
        max_tilt_vel_rad_s=5.0,
        search_pan_amp_rad=0.60,
        search_freq_hz=0.25,
        safe_tilt_rad=-0.25,
    )
    tracker = HeadTrackerCore(p)
    tracker.on_joint_state(0.0, -0.4)
    tracker.on_nav_state(NAV_WALKING)
    tracker.on_marker(1.0, 0.3, now=0.0)

    tracker.update(0.0)
    pan_track, _ = tracker.update(0.2)
    assert tracker.state == HEAD_TRACKING
    assert pan_track > 0.1

    # Marker lost -> enters SEARCHING and sweeps head_pan
    tracker.update(0.8)
    assert tracker.state == HEAD_SEARCHING
    pan_sweep_1, _ = tracker.update(1.4)
    assert abs(pan_sweep_1) > 0.1

    # Marker re-acquired -> back to TRACKING
    tracker.on_marker(0.8, -0.25, now=1.5)
    pan_reacq, _ = tracker.update(1.6)
    assert tracker.state == HEAD_TRACKING
    assert pan_reacq < 0.0

    # Turning -> CENTERED (pan -> 0)
    tracker.on_nav_state(NAV_TURNING)
    tracker.update(1.7)
    pan_turn, _ = tracker.update(2.0)
    assert tracker.state == HEAD_CENTERED
    assert math.isclose(pan_turn, 0.0, abs_tol=0.03)

    # Fall -> FALL_SAFE (pan -> 0, tilt -> safe_tilt_rad)
    tracker.on_robot_state(2)  # FALLEN
    pan_fall, tilt_fall = tracker.update(2.3)
    assert tracker.state == HEAD_FALL_SAFE
    assert math.isclose(pan_fall, 0.0, abs_tol=0.03)
    assert math.isclose(tilt_fall, p.safe_tilt_rad, abs_tol=0.03)


def test_diagonal_pan_restricts_downward_tilt():
    p = HeadTrackerParams()
    pan_straight, tilt_straight = compute_look_angles(0.30, 0.0, p)
    pan_diag, tilt_diag = compute_look_angles(0.30, 0.40, p)

    assert math.isclose(pan_straight, 0.0, abs_tol=1e-6)
    assert math.isclose(pan_diag, p.pan_max_rad, abs_tol=1e-6)
    assert math.isclose(tilt_straight, p.tilt_min_rad, abs_tol=1e-6)
    assert tilt_diag > tilt_straight
    assert math.isclose(tilt_diag, effective_tilt_min(pan_diag, p), abs_tol=1e-6)
