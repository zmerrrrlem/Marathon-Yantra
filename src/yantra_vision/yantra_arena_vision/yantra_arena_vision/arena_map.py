"""ROS-free arena SDF map parser and virtual camera projection for FIRA Marathon."""

from dataclasses import dataclass
import math
from typing import List, Optional
import xml.etree.ElementTree as ET


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return yaw (rad) from a quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


@dataclass
class ArenaMarkerPose:
    """Static marker pose parsed from an SDF world."""

    name: str
    kind: str  # "forward", "left", "right", "finish"
    x: float
    y: float
    yaw: float


@dataclass
class MarkerObservation:
    """Marker detection projected into the robot base_link frame."""

    name: str
    kind: str
    dx: float
    dy: float
    bearing_rad: float
    confidence: float = 1.0


@dataclass
class VirtualCameraParams:
    """Parameters defining the simulated head-camera detection frustum."""

    min_range_m: float = 0.20
    max_range_m: float = 1.80
    hfov_rad: float = 1.0123
    max_heading_diff_rad: float = math.radians(65.0)


def _parse_pose(text: Optional[str]):
    if not text:
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    parts = [float(v) for v in text.strip().split()]
    while len(parts) < 6:
        parts.append(0.0)
    return tuple(parts[:6])


def _classify_marker(uri: str, name: str) -> Optional[str]:
    uri_l = (uri or '').lower()
    name_l = (name or '').lower()

    if 'fira_marker_forward' in uri_l or 'fira_apriltag_36h11_0' in uri_l:
        return 'forward'
    if 'fira_marker_left' in uri_l or 'fira_apriltag_36h11_1' in uri_l:
        return 'left'
    if 'fira_marker_right' in uri_l or 'fira_apriltag_36h11_2' in uri_l:
        return 'right'

    if name_l.endswith('_forward'):
        return 'forward'
    if name_l.endswith('_left'):
        return 'left'
    if name_l.endswith('_right'):
        return 'right'
    return None


def parse_marathon_sdf(sdf_path: str) -> List[ArenaMarkerPose]:
    """Parse FIRA marathon direction markers and finish line from an SDF world file."""
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    world = root.find('world')
    if world is None:
        world = root

    markers: List[ArenaMarkerPose] = []

    for inc in world.findall('include'):
        uri_el = inc.find('uri')
        name_el = inc.find('name')
        pose_el = inc.find('pose')
        uri = uri_el.text.strip() if uri_el is not None and uri_el.text else ''
        name = name_el.text.strip() if name_el is not None and name_el.text else ''
        kind = _classify_marker(uri, name)
        if kind is None:
            continue
        x, y, _z, _r, _p, yaw = _parse_pose(pose_el.text if pose_el is not None else None)
        markers.append(ArenaMarkerPose(name=name or kind, kind=kind, x=x, y=y, yaw=yaw))

    for model in world.findall('model'):
        if model.get('name') != 'marathon_lines':
            continue
        model_x, model_y, _z, _r, _p, model_yaw = _parse_pose(
            model.findtext('pose')
        )
        for vis in model.findall('.//visual'):
            if vis.get('name') != 'finish_line':
                continue
            vx, vy, _vz, _vr, _vp, vyaw = _parse_pose(vis.findtext('pose'))
            fx = model_x + math.cos(model_yaw) * vx - math.sin(model_yaw) * vy
            fy = model_y + math.sin(model_yaw) * vx + math.cos(model_yaw) * vy
            fyaw = wrap_angle(model_yaw + vyaw)
            markers.append(
                ArenaMarkerPose(name='finish_line', kind='finish', x=fx, y=fy, yaw=fyaw)
            )

    return markers


def find_visible_marker(
    markers: List[ArenaMarkerPose],
    rx: float,
    ry: float,
    ryaw: float,
    cam: VirtualCameraParams,
) -> Optional[MarkerObservation]:
    """Return the nearest arena marker visible inside the virtual camera frustum."""
    cos_y = math.cos(ryaw)
    sin_y = math.sin(ryaw)
    half_fov = cam.hfov_rad * 0.5

    best: Optional[MarkerObservation] = None
    for m in markers:
        ex = m.x - rx
        ey = m.y - ry
        dx = cos_y * ex + sin_y * ey
        dy = -sin_y * ex + cos_y * ey

        if dx < cam.min_range_m or dx > cam.max_range_m:
            continue

        bearing = math.atan2(dy, dx)
        if abs(bearing) > half_fov:
            continue

        if cam.max_heading_diff_rad > 0.0:
            if abs(wrap_angle(m.yaw - ryaw)) > cam.max_heading_diff_rad:
                continue

        if best is None or dx < best.dx:
            best = MarkerObservation(
                name=m.name,
                kind=m.kind,
                dx=dx,
                dy=dy,
                bearing_rad=bearing,
                confidence=1.0,
            )

    return best
