"""Unit tests for ArenaNavigatorCore state machine."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yantra_arena_vision.navigator_core import (  # noqa: E402
    ArenaNavigatorCore,
    HEADING_ABORTED,
    HEADING_DONE,
    HEADING_SETTLING,
    HEADING_TURNING,
    NAV_ABORTED,
    NAV_APPROACHING_TURN,
    NAV_COOLDOWN,
    NAV_FINISHED,
    NAV_INIT,
    NAV_PAUSED,
    NAV_TURNING,
    NAV_WALKING,
    NavParams,
    ROBOT_CONTROLLABLE,
)


def test_start_init_walk_and_lateral_centering():
    p = NavParams(init_time_s=1.0, walk_speed_mps=0.10, lat_kp=0.2, lat_deadband_m=0.05, max_lat_speed=0.02)
    nav = ArenaNavigatorCore(p)

    out = nav.start(0.0)
    assert nav.state == NAV_INIT
    assert out.request_walking_init is True

    # Still in INIT before init_time_s
    out = nav.update(0.5, 0.0)
    assert nav.state == NAV_INIT
    assert out.publish_cmd is False

    # Transitions to WALKING
    out = nav.update(1.0, 0.0)
    assert nav.state == NAV_WALKING
    assert out.publish_cmd is True
    assert math.isclose(out.vx, 0.10)
    assert out.wz == 0.0

    # Lateral centering on forward marker
    nav.on_marker('forward', 'm000_forward', dx=0.8, dy=0.2, now=1.1)
    out = nav.update(1.2, 0.1)
    assert math.isclose(out.vy, 0.02)
    assert out.wz == 0.0


def test_debounce_approach_turn_cooldown_and_consumed():
    p = NavParams(
        init_time_s=0.0,
        confirm_frames=3,
        trigger_distance_m=0.40,
        lost_trigger_near_m=0.70,
        cooldown_dist_m=0.80,
        turn_angle_deg=90.0,
    )
    nav = ArenaNavigatorCore(p)
    nav.start(0.0)
    assert nav.state == NAV_WALKING

    # 1st and 2nd frames of left marker must NOT arm approach
    nav.on_marker('left', 'm007_left', dx=1.2, dy=0.0, now=0.1)
    assert nav.state == NAV_WALKING
    nav.on_marker('left', 'm007_left', dx=1.1, dy=0.0, now=0.2)
    assert nav.state == NAV_WALKING

    # 3rd frame arms APPROACHING_TURN
    nav.on_marker('left', 'm007_left', dx=1.0, dy=0.0, now=0.3)
    assert nav.state == NAV_APPROACHING_TURN
    out = nav.update(0.3, 1.0)
    assert math.isclose(out.vx, p.approach_speed_mps)
    assert out.turn_deg is None

    # Crossing trigger_distance_m fires +90 deg turn
    nav.on_marker('left', 'm007_left', dx=0.38, dy=0.0, now=1.0)
    out = nav.update(1.0, 1.6)
    assert nav.state == NAV_TURNING
    assert out.turn_deg == 90.0
    assert out.publish_cmd is True
    assert out.stop is False
    assert math.isclose(out.vx, p.turn_keepalive_vx)
    assert out.wz == 0.0

    # Keepalive persists while turning
    nav.on_heading_state(HEADING_TURNING, 1.5)
    out = nav.update(1.5, 1.6)
    assert nav.state == NAV_TURNING
    assert math.isclose(out.vx, p.turn_keepalive_vx)
    assert out.stop is False

    # Heading settles & finishes -> COOLDOWN
    nav.on_heading_state(HEADING_SETTLING, 3.0)
    nav.on_heading_state(HEADING_DONE, 3.5)
    out = nav.update(3.5, 1.6)
    assert nav.state == NAV_COOLDOWN

    # Consumed m007_left must be ignored, and other turn markers ignored during cooldown
    nav.on_marker('left', 'm007_left', dx=0.3, dy=0.0, now=3.6)
    assert nav.state == NAV_COOLDOWN
    for i in range(4):
        nav.on_marker('right', 'm011_right', dx=0.35, dy=0.0, now=3.7 + i * 0.1)
    assert nav.state == NAV_COOLDOWN

    # Once cooldown_dist_m is walked, state returns to WALKING
    out = nav.update(5.0, 2.5)
    assert nav.state == NAV_WALKING

    # Now right marker triggers -90.0
    for i in range(3):
        nav.on_marker('right', 'm011_right', dx=0.35, dy=0.0, now=5.1 + i * 0.1)
    assert nav.state == NAV_APPROACHING_TURN
    out = nav.update(5.4, 2.6)
    assert nav.state == NAV_TURNING
    assert out.turn_deg == -90.0


def test_lost_near_triggers_turn():
    p = NavParams(
        init_time_s=0.0,
        confirm_frames=2,
        trigger_distance_m=0.40,
        lost_trigger_near_m=0.70,
        detection_timeout_s=0.30,
    )
    nav = ArenaNavigatorCore(p)
    nav.start(0.0)
    nav.on_marker('right', 'm011_right', dx=0.65, dy=0.0, now=0.1)
    nav.on_marker('right', 'm011_right', dx=0.55, dy=0.0, now=0.2)
    assert nav.state == NAV_APPROACHING_TURN

    # Marker drops out of FOV near robot -> triggers turn after detection_timeout_s
    out = nav.update(0.6, 0.5)
    assert nav.state == NAV_TURNING
    assert out.turn_deg == -90.0


def test_fall_pause_resume_and_finish_stop():
    p = NavParams(init_time_s=0.0, confirm_frames=2, finish_trigger_distance_m=0.35, resume_settle_s=1.0)
    nav = ArenaNavigatorCore(p)
    nav.start(0.0)
    assert nav.state == NAV_WALKING

    # Fall detected (FALLEN = 2)
    nav.on_robot_state(2, 1.0)
    assert nav.state == NAV_PAUSED
    out = nav.update(1.1, 0.5)
    assert out.stop is True

    # Recover to CONTROLLABLE (0), must wait resume_settle_s
    nav.on_robot_state(ROBOT_CONTROLLABLE, 2.0)
    out = nav.update(2.5, 0.5)
    assert nav.state == NAV_PAUSED
    assert out.stop is True

    out = nav.update(3.1, 0.5)
    assert nav.state == NAV_WALKING
    assert out.stop is False

    # Finish line stops robot cleanly
    nav.on_marker('finish', 'finish_line', dx=0.30, dy=0.0, now=4.0)
    nav.on_marker('finish', 'finish_line', dx=0.28, dy=0.0, now=4.1)
    assert nav.state == NAV_FINISHED
    out = nav.update(4.1, 1.0)
    assert out.stop is True
    assert out.publish_cmd is True


def test_heading_abort_aborts_navigator():
    p = NavParams(init_time_s=0.0, confirm_frames=1, trigger_distance_m=0.5)
    nav = ArenaNavigatorCore(p)
    nav.start(0.0)
    nav.on_marker('left', 'm007_left', dx=0.4, dy=0.0, now=0.1)
    nav.update(0.1, 0.0)
    assert nav.state == NAV_TURNING

    nav.on_heading_state(HEADING_ABORTED, 0.5)
    out = nav.update(0.5, 0.0)
    assert nav.state == NAV_ABORTED
    assert out.stop is True
