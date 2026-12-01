# FIRA HuroCup arenas (Sprint, Marathon)

```bash
colcon build --packages-select yantra_description quintic_walk
ros2 launch quintic_walk yantra_gazebo.launch.py mode:=sprint   world:=fira_sprint
ros2 launch quintic_walk yantra_gazebo.launch.py mode:=marathon world:=fira_marathon
```

The robot spawns at the origin facing +X in both worlds. `world:=empty` (default) keeps the old behaviour.
The head camera is bridged to `/camera/image_raw` and `/camera/camera_info` (`use_camera_bridge:=false` to disable).

## Sprint (`fira_sprint.sdf`), SP-1
- Kid size by default: track L = 3.0 m, 5 lanes x 1.10 m, start/end zones 0.5 m, field 4 x 6 m.
- Start line at x = 0.15 m (robot fully behind it), finish line at x = 3.15 m.
- Lane lines are dotted and faint (SP-1.4: do not rely on them). `--no-lane-lines` removes them.
- Team end-zone marker (SP-1.6): 20 x 20 cm board in our lane, AprilTag 36h11 id 10 (tag_size 0.16 m) facing the start.

## Marathon (`fira_marathon.sdf`), MR-1
- 45 m practice course, no ground lines (MR-1.2). Corners at most 90 deg, segments at least 1 m apart (checked when generating).
- Markers lie flat on the floor, top of the marker pointing along the direction of travel, every 1.5 m (gaps < 2 m, MR-1.7).
  A turn marker sits on each corner.
- Pro league: arrow markers (10 x 10 cm, white on black) on even segments and AprilTags on odd ones.
  Junior/U19 (`--league junior`): AprilTags only.
- AprilTag 36h11, black square 10 cm (`tag_size` = 0.10 m) with a 1.25 cm white border.
  **Assumed meaning:** id 0 = forward, id 1 = left, id 2 = right. The rules only say three distinct tags are used,
  so change `TAG_IDS` once the organisers publish theirs.

## Changing the arenas
Edit `generate_fira_worlds.py` (field size class, `MARATHON_WAYPOINTS`, spacing, tag IDs), then:
```bash
python3 generate_fira_worlds.py [--size kid|adult|u19] [--league pro|junior] [--spacing 1.5]
```
It rewrites the SDFs, the marker models in `models/` and the top-down previews in `preview/`.
Needs numpy, Pillow and opencv (cv2.aruco).
