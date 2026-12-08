"""Unit tests for SDF arena parsing and virtual camera projection."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yantra_arena_vision.arena_map import (  # noqa: E402
    VirtualCameraParams,
    find_visible_marker,
    parse_marathon_sdf,
)

REPO_ROOT = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', '..', '..', '..')
)
MARATHON_SDF = os.path.join(
    REPO_ROOT, 'src', 'yantra_misc', 'yantra_description', 'worlds', 'fira_marathon.sdf'
)


def test_parse_marathon_sdf():
    markers = parse_marathon_sdf(MARATHON_SDF)
    assert len(markers) > 20

    by_name = {m.name: m for m in markers}
    assert 'm000_forward' in by_name
    assert by_name['m000_forward'].kind == 'forward'
    assert math.isclose(by_name['m000_forward'].x, 0.6, abs_tol=1e-3)
    assert math.isclose(by_name['m000_forward'].y, 0.0, abs_tol=1e-3)

    assert 'm007_left' in by_name
    assert by_name['m007_left'].kind == 'left'
    assert math.isclose(by_name['m007_left'].x, 10.0, abs_tol=1e-3)
    assert math.isclose(by_name['m007_left'].y, 0.0, abs_tol=1e-3)

    assert 'm011_right' in by_name
    assert by_name['m011_right'].kind == 'right'
    assert math.isclose(by_name['m011_right'].x, 10.0, abs_tol=1e-3)
    assert math.isclose(by_name['m011_right'].y, 5.0, abs_tol=1e-3)

    assert 'finish_line' in by_name
    assert by_name['finish_line'].kind == 'finish'
    assert math.isclose(by_name['finish_line'].x, 0.0, abs_tol=1e-3)
    assert math.isclose(by_name['finish_line'].y, 3.0, abs_tol=1e-3)


def test_find_visible_marker_along_track():
    markers = parse_marathon_sdf(MARATHON_SDF)
    cam = VirtualCameraParams()

    obs0 = find_visible_marker(markers, 0.0, 0.0, 0.0, cam)
    assert obs0 is not None
    assert obs0.name == 'm000_forward'
    assert obs0.kind == 'forward'
    assert math.isclose(obs0.dx, 0.6, abs_tol=1e-3)
    assert math.isclose(obs0.dy, 0.0, abs_tol=1e-3)

    obs1 = find_visible_marker(markers, 9.0, 0.0, 0.0, cam)
    assert obs1 is not None
    assert obs1.name == 'm007_left'
    assert obs1.kind == 'left'
    assert math.isclose(obs1.dx, 1.0, abs_tol=1e-3)
    assert math.isclose(obs1.dy, 0.0, abs_tol=1e-3)

    obs2 = find_visible_marker(markers, 10.0, 4.0, math.pi / 2.0, cam)
    assert obs2 is not None
    assert obs2.name == 'm011_right'
    assert obs2.kind == 'right'
    assert math.isclose(obs2.dx, 1.0, abs_tol=1e-3)
    assert math.isclose(obs2.dy, 0.0, abs_tol=1e-3)


def test_find_visible_marker_filters_behind_fov_and_heading():
    markers = parse_marathon_sdf(MARATHON_SDF)
    cam = VirtualCameraParams()

    # Past m000_forward (0.6, 0.0), before m001_forward (1.4286, 0.0) -> m000 behind, m001 ahead
    obs = find_visible_marker(markers, 0.9, 0.0, 0.0, cam)
    assert obs is not None
    assert obs.name == 'm001_forward'

    # Facing -X from (9.0, 0.0): markers behind or facing opposite direction are ignored
    assert find_visible_marker(markers, 9.0, 0.0, math.pi, cam) is None

    # Lateral offset outside 58 deg HFOV (dy=0.9 at dx=0.5 -> bearing ~61 deg > 29 deg)
    assert find_visible_marker(markers, 9.5, -0.9, 0.0, cam) is None

    # Perpendicular heading at corner (already turned +90 deg at (10, 0)): m007_left has yaw=0 -> ignored
    obs_after_turn = find_visible_marker(markers, 10.0, 0.0, math.pi / 2.0, cam)
    assert obs_after_turn is not None
    assert obs_after_turn.name == 'm008_forward'


def test_head_aware_frustum():
    markers = parse_marathon_sdf(MARATHON_SDF)
    cam = VirtualCameraParams(max_range_m=2.0)

    # Looking up at the sky (head_tilt=+0.50): floor marker 1.5 m ahead is out of VFOV
    assert find_visible_marker(markers, 8.5, 0.0, 0.0, cam, head_pan=0.0, head_tilt=0.50) is None

    # Nodding head down to -0.35 rad puts m007_left (dx=1.5 m) cleanly inside VFOV
    obs = find_visible_marker(markers, 8.5, 0.0, 0.0, cam, head_pan=0.0, head_tilt=-0.35)
    assert obs is not None
    assert obs.name == 'm007_left'
    assert math.isclose(obs.dx, 1.5, abs_tol=1e-3)
    assert math.isclose(obs.dy, 0.0, abs_tol=1e-3)

    # Lateral offset outside straight HFOV (-0.7 m at dx=0.8 m -> ~-41 deg), visible when panning right
    assert find_visible_marker(markers, 9.2, 0.7, 0.0, cam, head_pan=0.0, head_tilt=-0.45) is None
    obs_panned = find_visible_marker(
        markers, 9.2, 0.7, 0.0, cam, head_pan=-0.72, head_tilt=-0.45
    )
    assert obs_panned is not None
    assert obs_panned.name == 'm007_left'
    # Reported dx, dy remain in robot base_link frame regardless of head_pan
    assert math.isclose(obs_panned.dx, 0.8, abs_tol=1e-3)
    assert math.isclose(obs_panned.dy, -0.7, abs_tol=1e-3)
