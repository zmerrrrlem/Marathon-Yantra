#!/usr/bin/env python3
"""Generate FIRA HuroCup Sprint and Marathon arenas for Gazebo Sim (Harmonic).

Outputs (next to this script):
  fira_sprint.sdf, fira_marathon.sdf     -> worlds
  models/fira_marker_{forward,left,right} -> 10x10 cm arrow markers (flat on floor)
  models/fira_apriltag_36h11_<id>         -> AprilTag 36h11 markers
  preview/*.png                           -> top-down layout previews

The robot always starts at the world origin facing +X, so the spawn pose in
yantra_gazebo.launch.py and the [s] reset in gazebo.control.py keep working.

Usage:
  python3 generate_fira_worlds.py                     # kid size, pro league
  python3 generate_fira_worlds.py --size adult        # adult sprint field
  python3 generate_fira_worlds.py --league junior     # AprilTags only on marathon
Rebuild (colcon build --packages-select yantra_description) after regenerating.

Needs: numpy, Pillow, opencv-python (cv2.aruco) for the AprilTag images.
"""
import argparse
import math
import os

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, 'models')
PREVIEW = os.path.join(HERE, 'preview')

# --------------------------------------------------------------------------
# Rule values (HuroCup Laws of the Game: Sprint SP-1, Marathon MR-1)
# --------------------------------------------------------------------------
SPRINT = {
    #        track L, lane W, start zone, end zone, max marker edge
    'kid':   dict(L=3.0, W=1.10, SZ=0.50, EZ=0.50, M=0.20, lanes=5),
    'adult': dict(L=4.0, W=2.50, SZ=0.50, EZ=0.50, M=0.50, lanes=3),
    'u19':   dict(L=3.0, W=1.10, SZ=0.50, EZ=0.50, M=0.30, lanes=5),
}
FIELD_MIN_W = 6.0   # touch line > 600 cm
FIELD_MIN_L = 4.0   # goal line  > 400 cm

MARKER_SIZE = 0.10          # arrow plate edge, "approximately 10 cm x 10 cm"
TAG_SIZE = 0.10             # AprilTag black-square edge (what detectors call tag_size)
TAG_MARGIN_CELLS = 1        # white quiet zone around the tag, in tag cells (tag = 8 cells)
MAX_GAP = 2.0               # MR-1.7: each gap < 2.00 m

# The rules say three distinct 36h11 tags are used but do not publish which
# ID means what. Assumption: one tag per direction. Change to match the event.
TAG_IDS = {'forward': 0, 'left': 1, 'right': 2}
SPRINT_TEAM_TAG_ID = 10     # tag on our own end-zone marker (SP-1.6)

# Marathon practice course: polyline, robot starts at (0,0) heading +X.
# Every corner is <= 90 deg (MR-1.4) and non-adjacent segments stay >= 1 m
# apart (MR-1.6). Total length 45 m. Edit freely; checks run on generate.
MARATHON_WAYPOINTS = [
    (0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (14.0, 5.0), (14.0, 10.0),
    (4.0, 10.0), (4.0, 6.0), (0.0, 6.0), (0.0, 3.0),
]


# --------------------------------------------------------------------------
# Textures
# --------------------------------------------------------------------------
def arrow_png(path, kind, px=512):
    """White arrow on a black square, matching the rulebook samples."""
    img = Image.new('L', (px, px), 0)
    d = ImageDraw.Draw(img)
    s = px / 100.0  # draw on a 100x100 grid
    if kind == 'forward':
        poly = [(50, 7), (77, 31), (61, 31), (61, 92), (39, 92), (39, 31), (23, 31)]
    else:  # left; right is mirrored
        poly = [(15, 49), (38, 26), (38, 38), (92, 38), (92, 92), (69, 92),
                (69, 61), (38, 61), (38, 72)]
        if kind == 'right':
            poly = [(100 - x, y) for x, y in poly]
    d.polygon([(x * s, y * s) for x, y in poly], fill=242)
    img.save(path)


def apriltag_png(path, tag_id, margin_cells=TAG_MARGIN_CELLS, cell_px=64):
    import cv2
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    tag_px = 8 * cell_px                      # 6x6 data + 1-cell black border
    tag = cv2.aruco.generateImageMarker(dic, tag_id, tag_px, borderBits=1)
    full = np.full((tag_px + 2 * margin_cells * cell_px,) * 2, 255, np.uint8)
    o = margin_cells * cell_px
    full[o:o + tag_px, o:o + tag_px] = tag
    Image.fromarray(full).save(path)


# --------------------------------------------------------------------------
# Marker models
# --------------------------------------------------------------------------
# Unit quad in the XY plane, normal +Z, image TOP toward +X (the direction of
# travel), image RIGHT toward -Y. Explicit UVs make the orientation exact
# instead of depending on how Gazebo maps a box or plane.
QUAD_OBJ = """# unit quad, normal +Z, texture top -> +X
v -0.5 -0.5 0
v  0.5 -0.5 0
v  0.5  0.5 0
v -0.5  0.5 0
vt 1 0
vt 1 1
vt 0 1
vt 0 0
vn 0 0 1
f 1/1/1 2/2/1 3/3/1 4/4/1
"""


def write_marker_model(name, texture_png_writer, edge, desc):
    mdir = os.path.join(MODELS, name)
    os.makedirs(os.path.join(mdir, 'materials', 'textures'), exist_ok=True)
    os.makedirs(os.path.join(mdir, 'meshes'), exist_ok=True)
    tex = os.path.join(mdir, 'materials', 'textures', name + '.png')
    texture_png_writer(tex)
    with open(os.path.join(mdir, 'meshes', 'quad.obj'), 'w') as f:
        f.write(QUAD_OBJ)
    with open(os.path.join(mdir, 'model.config'), 'w') as f:
        f.write(f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <description>{desc}</description>
</model>
""")
    # Visual only (no collision): a 1 mm plate on the floor must not snag feet.
    with open(os.path.join(mdir, 'model.sdf'), 'w') as f:
        f.write(f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="face">
        <pose>0 0 0.001 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry>
          <mesh>
            <uri>model://{name}/meshes/quad.obj</uri>
            <scale>{edge:.4f} {edge:.4f} 1</scale>
          </mesh>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
          <pbr>
            <metal>
              <albedo_map>model://{name}/materials/textures/{name}.png</albedo_map>
              <roughness>0.9</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""")


def tag_plate_edge(tag_size=TAG_SIZE):
    return tag_size * (8 + 2 * TAG_MARGIN_CELLS) / 8.0


def build_models():
    for kind in ('forward', 'left', 'right'):
        write_marker_model(
            f'fira_marker_{kind}', lambda p, k=kind: arrow_png(p, k), MARKER_SIZE,
            f'FIRA Marathon {kind} arrow marker, {int(MARKER_SIZE*100)} cm, flat on floor.')
    for tid in sorted(set(TAG_IDS.values())):
        write_marker_model(
            f'fira_apriltag_36h11_{tid}', lambda p, t=tid: apriltag_png(p, t),
            tag_plate_edge(),
            f'AprilTag 36h11 id {tid}, black square {TAG_SIZE*100:.0f} cm, '
            f'white quiet zone {TAG_MARGIN_CELLS} cell.')


# --------------------------------------------------------------------------
# SDF helpers
# --------------------------------------------------------------------------
def world_header(name, floor_center, floor_size, floor_rgb):
    cx, cy = floor_center
    sx, sy = floor_size
    r, g, b = floor_rgb
    return f"""<?xml version="1.0"?>
<!-- Generated by generate_fira_worlds.py. Edit the script, not this file. -->
<sdf version="1.10">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
    <plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
    <plugin name="gz::sim::systems::SceneBroadcaster" filename="gz-sim-scene-broadcaster-system"/>
    <plugin name="gz::sim::systems::Contact" filename="gz-sim-contact-system"/>
    <!-- Sensors renders the head camera; Imu feeds imu_sensor_broadcaster. -->
    <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin name="gz::sim::systems::Imu" filename="gz-sim-imu-system"/>

    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.75 0.8 0.85 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <!-- Floor: collision is an infinite-feeling plane, visual is the carpet. -->
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="surround">
          <pose>0 0 -0.001 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material>
        </visual>
        <visual name="carpet">
          <pose>{cx:.3f} {cy:.3f} 0 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>{sx:.3f} {sy:.3f}</size></plane></geometry>
          <material>
            <ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular>
          </material>
        </visual>
      </link>
    </model>
"""


def line_visual(name, x, y, length, width, yaw=0.0, rgb=(0.95, 0.95, 0.95)):
    r, g, b = rgb
    return f"""        <visual name="{name}">
          <pose>{x:.4f} {y:.4f} 0.0005 0 0 {yaw:.5f}</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>{length:.4f} {width:.4f} 0.001</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>
"""


def lines_model(name, visuals):
    return f"""
    <model name="{name}">
      <static>true</static>
      <link name="link">
{''.join(visuals)}      </link>
    </model>
"""


def include(uri, name, x, y, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    return f"""    <include>
      <uri>model://{uri}</uri>
      <name>{name}</name>
      <pose>{x:.4f} {y:.4f} {z:.4f} {roll:.5f} {pitch:.5f} {yaw:.5f}</pose>
    </include>
"""


# --------------------------------------------------------------------------
# Sprint
# --------------------------------------------------------------------------
def build_sprint(size, lane_lines=True):
    p = SPRINT[size]
    L, W, SZ, EZ, M, n = p['L'], p['W'], p['SZ'], p['EZ'], p['M'], p['lanes']
    start_x = 0.15                 # robot spawns at x=0, fully behind start line
    finish_x = start_x + L
    field_x0, field_x1 = start_x - SZ, finish_x + EZ
    field_len = max(field_x1 - field_x0, FIELD_MIN_L)
    field_x1 = field_x0 + field_len
    lanes_w = n * W
    field_w = max(lanes_w + 0.5, FIELD_MIN_W)

    out = [world_header('fira_sprint', ((field_x0 + field_x1) / 2, 0.0),
                        (field_len, field_w), (0.10, 0.42, 0.12))]

    vis = [line_visual('start_line', start_x, 0, 0.05, lanes_w),
           line_visual('finish_line', finish_x, 0, 0.05, lanes_w)]
    if lane_lines:
        # Dotted lane boundaries (SP-1.4: referee guide, not to be relied on).
        dash, pitch = 0.10, 0.25
        for i in range(n + 1):
            y = -lanes_w / 2 + i * W
            k, x = 0, start_x + dash / 2
            while x < finish_x:
                vis.append(line_visual(f'lane{i}_d{k}', x, y, dash, 0.02,
                                       rgb=(0.85, 0.88, 0.85)))
                k += 1
                x += pitch
    out.append(lines_model('sprint_lines', vis))

    # Our end-zone marker (SP-1.6): fits inside an M x M x M cube, stands on the
    # floor in our lane facing the start. AprilTag face toward -X.
    face = M                                 # tag plate edge = marker size limit
    board_t = 0.01
    mx = finish_x + EZ * 0.6
    out.append(f"""
    <model name="team_marker">
      <static>true</static>
      <pose>{mx:.4f} 0 0 0 0 0</pose>
      <link name="link">
        <collision name="board">
          <pose>{board_t/2:.4f} 0 {M/2:.4f} 0 0 0</pose>
          <geometry><box><size>{board_t} {M:.3f} {M:.3f}</size></box></geometry>
        </collision>
        <visual name="board">
          <pose>{board_t/2:.4f} 0 {M/2:.4f} 0 0 0</pose>
          <geometry><box><size>{board_t} {M:.3f} {M:.3f}</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
      </link>
    </model>
""")
    # Tag face: unit quad pitched -90 deg -> normal -X, image top +Z.
    tag_edge = face * 8 / (8 + 2 * TAG_MARGIN_CELLS)
    out.append(include(f'fira_apriltag_36h11_{SPRINT_TEAM_TAG_ID}', 'team_marker_tag',
                       mx - 0.0015, 0, M / 2, 0, -math.pi / 2, 0)
               .replace('</include>', f'  <!-- tag_size {tag_edge:.3f} m -->\n    </include>'))
    out.append('  </world>\n</sdf>\n')

    info = dict(size=size, L=L, W=W, start_x=start_x, finish_x=finish_x,
                field=(field_x0, field_x1, field_w), lanes_w=lanes_w, n=n,
                marker_x=mx, marker_edge=M, tag_size=tag_edge)
    return ''.join(out), info


# --------------------------------------------------------------------------
# Marathon
# --------------------------------------------------------------------------
def _seg_dist(a, b, c, d):
    def pt(p, q, r):
        qp = np.subtract(r, q)
        t = 0.0 if not qp.any() else np.clip(np.dot(np.subtract(p, q), qp) / np.dot(qp, qp), 0, 1)
        return np.linalg.norm(np.subtract(p, np.add(q, t * qp)))
    return min(pt(a, c, d), pt(b, c, d), pt(c, a, b), pt(d, a, b))


def check_track(wp):
    segs = list(zip(wp[:-1], wp[1:]))
    for i in range(1, len(segs)):
        h0 = math.atan2(segs[i-1][1][1]-segs[i-1][0][1], segs[i-1][1][0]-segs[i-1][0][0])
        h1 = math.atan2(segs[i][1][1]-segs[i][0][1], segs[i][1][0]-segs[i][0][0])
        turn = abs(math.degrees((h1 - h0 + math.pi) % (2*math.pi) - math.pi))
        assert turn <= 90.0 + 1e-6, f'corner {i} turns {turn:.0f} deg (> 90, MR-1.4)'
    for i in range(len(segs)):
        for j in range(i + 2, len(segs)):
            d = _seg_dist(*segs[i], *segs[j])
            assert d >= 1.0 - 1e-6, f'segments {i} and {j} are {d:.2f} m apart (< 1 m, MR-1.6)'


def build_marathon(league, spacing=1.5):
    assert spacing < MAX_GAP, 'marker spacing must be < 2 m (MR-1.7)'
    wp = MARATHON_WAYPOINTS
    check_track(wp)
    segs = list(zip(wp[:-1], wp[1:]))
    heads = [math.atan2(b[1]-a[1], b[0]-a[0]) for a, b in segs]

    markers = []   # (kind, x, y, yaw, use_tag)
    for i, ((a, b), h) in enumerate(zip(segs, heads)):
        # Pro: arrows on even segments, AprilTags on odd ones. Junior/U19: tags only.
        use_tag = league != 'pro' or (i % 2 == 1)
        seg_len = math.dist(a, b)
        n_fwd = max(int(math.ceil(seg_len / spacing)) - 1, 0)
        step = seg_len / (n_fwd + 1)
        for k in range(1, n_fwd + 1):
            s = k * step
            markers.append(('forward', a[0] + s*math.cos(h), a[1] + s*math.sin(h), h, use_tag))
        if i + 1 < len(segs):  # turn marker at the corner, oriented along the incoming heading
            turn = (heads[i+1] - h + math.pi) % (2*math.pi) - math.pi
            kind = 'left' if turn > 0 else 'right'
            markers.append((kind, b[0], b[1], h, use_tag))
    # first marker right in front of the robot
    markers.insert(0, ('forward', 0.6, 0.0, heads[0], league != 'pro'))

    xs, ys = zip(*wp)
    pad = 3.0
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    sx, sy = max(xs) - min(xs) + 2*pad, max(ys) - min(ys) + 2*pad
    out = [world_header('fira_marathon', (cx, cy), (sx, sy), (0.16, 0.42, 0.30))]

    # Start / finish lines (for referees; not navigation markings).
    (fx0, fy0), (fx1, fy1) = wp[-2], wp[-1]
    fh = math.atan2(fy1 - fy0, fx1 - fx0)
    vis = [line_visual('start_line', 0.15, 0, 0.05, 1.0),
           line_visual('finish_line', fx1, fy1, 0.05, 1.0, yaw=fh)]
    out.append(lines_model('marathon_lines', vis))

    for idx, (kind, x, y, yaw, use_tag) in enumerate(markers):
        uri = f'fira_apriltag_36h11_{TAG_IDS[kind]}' if use_tag else f'fira_marker_{kind}'
        out.append(include(uri, f'm{idx:03d}_{kind}', x, y, 0, 0, 0, yaw))
    out.append('  </world>\n</sdf>\n')

    length = sum(math.dist(a, b) for a, b in segs)
    gaps = [math.dist(markers[i][1:3], markers[i+1][1:3]) for i in range(len(markers) - 1)]
    info = dict(league=league, waypoints=wp, markers=markers, length=length,
                max_gap=max(gaps), floor=(cx, cy, sx, sy))
    return ''.join(out), info


# --------------------------------------------------------------------------
# Previews (top-down, same geometry and texture orientation as the SDF)
# --------------------------------------------------------------------------
def _paste_marker(canvas, tex_path, x, y, yaw, edge, to_px, ppm):
    tex = Image.open(tex_path).convert('L')
    n = max(int(edge * ppm), 6)
    tex = tex.resize((n, n), Image.NEAREST)
    # texture top -> +X (local). Preview image has +X right, +Y up: rotate the
    # texture so its top points along yaw.
    img = tex.rotate(math.degrees(yaw) - 90, expand=True, fillcolor=None)
    mask = Image.new('L', tex.size, 255).rotate(math.degrees(yaw) - 90, expand=True)
    px, py = to_px(x, y)
    canvas.paste(img.convert('RGB'), (int(px - img.width/2), int(py - img.height/2)), mask)


def preview_sprint(info, path, ppm=150):
    x0, x1, fw = info['field']
    W, H = int((x1 - x0 + 0.4) * ppm), int((fw + 0.4) * ppm)
    to_px = lambda x, y: ((x - x0 + 0.2) * ppm, H - (y + fw/2 + 0.2) * ppm)
    img = Image.new('RGB', (W, H), (115, 115, 115))
    d = ImageDraw.Draw(img)
    d.rectangle([to_px(x0, fw/2), to_px(x1, -fw/2)], fill=(26, 107, 31))
    lw = info['lanes_w']
    for x in (info['start_x'], info['finish_x']):
        d.rectangle([to_px(x - 0.025, lw/2), to_px(x + 0.025, -lw/2)], fill=(240, 240, 240))
    for i in range(info['n'] + 1):
        y = -lw/2 + i * info['W']
        x = info['start_x']
        while x < info['finish_x']:
            d.rectangle([to_px(x, y + 0.01), to_px(x + 0.1, y - 0.01)], fill=(215, 225, 215))
            x += 0.25
    mx, M = info['marker_x'], info['marker_edge']
    d.rectangle([to_px(mx, M/2), to_px(mx + 0.01*3, -M/2)], fill=(255, 255, 255), outline=(0, 0, 0))
    rx, ry = to_px(0, 0)
    d.ellipse([rx-10, ry-10, rx+10, ry+10], fill=(220, 40, 40))
    d.line([rx, ry, rx + 30, ry], fill=(220, 40, 40), width=4)
    img.save(path)


def preview_marathon(info, path, ppm=40):
    cx, cy, sx, sy = info['floor']
    W, H = int(sx * ppm), int(sy * ppm)
    to_px = lambda x, y: ((x - cx + sx/2) * ppm, H - (y - cy + sy/2) * ppm)
    img = Image.new('RGB', (W, H), (41, 107, 77))
    d = ImageDraw.Draw(img)
    pts = [to_px(*p) for p in info['waypoints']]
    d.line(pts, fill=(70, 140, 105), width=3)   # intended path (not in the world)
    for kind, x, y, yaw, use_tag in info['markers']:
        name = f'fira_apriltag_36h11_{TAG_IDS[kind]}' if use_tag else f'fira_marker_{kind}'
        tex = os.path.join(MODELS, name, 'materials', 'textures', name + '.png')
        # draw 4x larger than real so the arrows are readable in the preview
        edge = (tag_plate_edge() if use_tag else MARKER_SIZE) * 4
        _paste_marker(img, tex, x, y, yaw, edge, to_px, ppm)
    rx, ry = to_px(0, 0)
    d.ellipse([rx-7, ry-7, rx+7, ry+7], fill=(220, 40, 40))
    img.save(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--size', choices=SPRINT.keys(), default='kid', help='Sprint field size class')
    ap.add_argument('--league', choices=['pro', 'junior'], default='pro',
                    help='Marathon markers: pro = arrows + AprilTags, junior/U19 = AprilTags only')
    ap.add_argument('--spacing', type=float, default=1.5, help='Marathon marker spacing in m (< 2)')
    ap.add_argument('--no-lane-lines', action='store_true', help='Sprint without dotted lane lines')
    a = ap.parse_args()

    TAG_IDS_USED = set(TAG_IDS.values()) | {SPRINT_TEAM_TAG_ID}
    os.makedirs(PREVIEW, exist_ok=True)
    build_models()
    write_marker_model(f'fira_apriltag_36h11_{SPRINT_TEAM_TAG_ID}',
                       lambda p: apriltag_png(p, SPRINT_TEAM_TAG_ID), tag_plate_edge(
                           SPRINT[a.size]['M'] * 8 / (8 + 2 * TAG_MARGIN_CELLS)),
                       f'AprilTag 36h11 id {SPRINT_TEAM_TAG_ID} for the sprint end-zone marker.')

    sdf, si = build_sprint(a.size, lane_lines=not a.no_lane_lines)
    open(os.path.join(HERE, 'fira_sprint.sdf'), 'w').write(sdf)
    preview_sprint(si, os.path.join(PREVIEW, 'fira_sprint.png'))

    sdf, mi = build_marathon(a.league, a.spacing)
    open(os.path.join(HERE, 'fira_marathon.sdf'), 'w').write(sdf)
    preview_marathon(mi, os.path.join(PREVIEW, 'fira_marathon.png'))

    print(f"sprint  : {si['size']}, L={si['L']} m, {si['n']} lanes x {si['W']} m, "
          f"end-zone tag id {SPRINT_TEAM_TAG_ID} size {si['tag_size']:.3f} m, tags used {sorted(TAG_IDS_USED)}")
    print(f"marathon: {mi['league']}, track {mi['length']:.1f} m, {len(mi['markers'])} markers, "
          f"largest gap {mi['max_gap']:.2f} m")


if __name__ == '__main__':
    main()
