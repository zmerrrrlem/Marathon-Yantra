# Yantra Walking Stabilization Report (`Yantra_5Dec.md`)

**Date:** 2026-12-05  
**Workspace:** `/home/zmerrr/Documents/Yantravira` (ROS 2 Jazzy + Gazebo Sim + `quintic_walk` + `yantra_heading`)

---

## 1. Executive Summary

Before stabilization, Yantra could not sustain nominal sprint walking in simulation (falling face-first in **0.82–1.66 s** at `0.15 m/s` on `fira_sprint`), fell forward at `0.40 m/s` in marathon mode, suffered **23°–60°** joint tracking lag, lost yaw control (`-55.7°` drift backward, wrong turn direction), and failed leg-reach clamping at moderate speeds.

Across 4 iterative engineering phases—each verified with standardized Gazebo marathon (`empty`) and sprint (`fira_sprint`) trials—every root cause was fixed and mirrored safely to the real-robot configs:

- **Per-Joint Actuator Fidelity (`yantra.robot`)**: Updated all 22 revolute URDF joint limits in [yantravira.urdf.xacro](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/urdf/yantravira/yantravira.urdf.xacro) to match [yantra.robot](file:///home/zmerrr/Documents/Yantravira/src/yantra_manager/config/yantra.robot) at ROBOTIS recommended **12.0 V** specs: **14× MX-64 (`6.0 N·m`, `6.6 rad/s`)** on all 12 leg joints (`IDs 7–18`) plus `r_el`/`l_el` (`IDs 5–6`), and **8× MX-28 (`2.5 N·m`, `5.76 rad/s`)** on shoulders (`IDs 1–4`), head (`IDs 19–20`), and claws (`IDs 21–22`).
- **FIRA Sprint (`mode:=sprint world:=fira_sprint`)**: Passed cleanly with **0 falls** under both the stricter `MX-28` leg limits (`3.1 N·m`: `dx = +3.319 m, dy = +0.014 m, dyaw = -0.6°`) and the `yantra.robot` `MX-64 / MX-28 @ 12.0 V` spec (`6.0 / 2.5 N·m`: crossed finish line upright to `x = 3.436 m, y = +0.164 m, z = 0.293 m`, `0` `invalid state`, `0` `stability_stop` triggers).
- **Marathon (`mode:=marathon world:=empty`)**: **0 falls** across forward (`0.08`, `0.15`, `0.25 m/s`), backward (`-0.08 m/s`), abrupt velocity reversals (`+0.15 → -0.10 → +0.15 m/s`), and closed-loop relative turns (`+90°` → `+95.0°` in `5.8 s`, `-90°` → `-91.6°` in `5.9 s` under MX-64/MX-28).
- **Verification**: `41 passed` in `pytest`, `check_urdf` passes cleanly (`22/22` joints verified against `yantra.robot`), `invalid state` startup loop eliminated (`0` errors on startup/walking).

---

## 2. Phase-by-Phase Trial Progression

Every phase below was tested live in headless Gazebo (`gz sim -s`) with `walk_probe.py` and `turn_test.py`.

| Phase | Mode / Trial | Outcome | Distance (`dx / dy`) | Yaw Drift (`dyaw`) | Peak Roll / Pitch (IMU) | Peak Joint Error (`max_jerr`) | Notes / Log Diagnostics |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Baseline** | Marathon `0.03` | Upright | `+0.21 m` | `-4.4°` | `4.5° / 6.5°` | `13.4°` (`l_knee`) | `19+` `WalkEngine exception invalid state` lines at startup |
| **Baseline** | Marathon `0.08` | Upright | `+0.35 m` | `-12.8°` | `6.9° / 9.5°` | `25.0°` (`l_knee`) | `cmd_vel` dropped `0.08 → 0.01` at `PASSTHROUGH → HOLD` |
| **Baseline** | Marathon `0.15` | Upright | `+0.56 m` | `-18.4°` | `7.1° / 11.2°` | `29.4°` (`l_knee`) | Severe knee lag; `cmd_vel` cliff at `t ≈ 1.5 s` |
| **Baseline** | Marathon `0.25` | Upright (unstable) | `+0.73 m` | `-35.7°` | `8.2° / 13.2°` | `38.7°` (`r_knee`) | `11` `beyond leg reach, clamped` warnings |
| **Baseline** | Marathon `0.40` | **Fell (`2.92 s`)** | `-0.07 m` | — | `164.2° / 89.1°` | `60.5°` (`l_hip_pitch`) | `cmd_vel` cliff `0.40 → 0.013` pitched robot face-first |
| **Baseline** | Marathon `-0.10` / Turn | Upright | `-0.09 m` / — | `-55.7°` / wrong way (`-36°`) | `7.6° / 11.8°` | `25.2°` (`l_knee`) | Scuffing & lag reversed effective turn direction |
| **Baseline** | Sprint `0.15` | **Fell (`1.66 s`)** | `+0.41 m` | — | `178.4° / 89.2°` | `23.0°` (`r_knee`) | Faceplant forward (`wy = 6.25 rad/s`) |
| **Phase 1** | Marathon `0.08 / 0.15 / 0.25` | Upright (`0` falls) | `+0.25 / +0.22 / +0.14 m` | `-6.9° / +2.6° / +18.7°` | `8.3° / 15.9°` | `24.4° / 23.7° / 27.6°` | `invalid_state = 0`, `max_cmd_step = 0.001` (cliff fixed) |
| **Phase 1** | Marathon `-0.08` / Turn | Upright (`0` falls) | `+0.09 / +0.09 m` | `-28.2°` / `+7.4°` CCW | `5.8° / 9.9°` | `21.7° / 26.7°` | Correct CCW turn direction restored |
| **Phase 1** | Sprint `0.15` | **Fell (`0.93 s`)** | `+0.37 m` | — | `127.6° / 88.7°` | `26.0°` (`r_hip_pitch`) | `invalid_state = 0`, `clamped = 0`; lag + sprint lean still fatal |
| **Phase 2 (`12 N·m`)** | Marathon `0.08 / 0.15` | Upright | `+0.42 / +0.50 m` | `-8.6° / -6.1°` | `11.1° / 12.6°` | `4.8°` steady (`8.2°` at `0.15`) | Joint tracking lag cut ~4x (`200 Hz` + `gain=0.25`) |
| **Phase 2 (`12 N·m`)** | Marathon `0.25` | **Fell (`7.56 s`)** | `+0.60 m` | `-87.1°` | `179.5° / 81.8°` | `15.8°` (`r_knee`) | `3` leg-reach clamp events caused spin & fall |
| **Phase 2 (`12 N·m`)** | Sprint `0.15` | **Fell (`0.82 s`)** | `+0.38 m` | — | `179.9° / 87.4°` | `25.9°` (`r_hip_pitch`) | Proved gait params (`trunk_pitch=0.14`, `ds=0.05`) caused fall |
| **Phase 2 (`MX-28 3.1 N·m`)** | Marathon `0.08 / 0.15` | Upright (`0` falls) | `+0.33 / +0.50 m` | `+12.5° / -1.4°` | `13.2° / 13.0°` | `6.4°` steady (`7.7°` at `0.15`) | Survived on MX-28 14.8V stall limit (`3.1 N·m`) |
| **Phase 3 (`MX-28 3.1 N·m`)** | Marathon `0.08 / 0.15 / 0.25` | **Upright (`0` falls)** | `+0.29 / +0.44 / +0.68 m` | `+2.9° / -2.2° / -3.9°` | `9.5° / 9.0°` | `10.7° / 10.9° / 18.0°` | Narrow stance (`0.12 m`) + `trunk_x_offset=0.020` centered CoM |
| **Phase 3 (`MX-28 3.1 N·m`)** | Marathon `-0.08` / Turn | **Upright (`0` falls)** | `+0.11 / +0.03 m` | `-1.6°` / `+131.1°` CCW | `4.2° / 6.8°` | `12.6° / 7.4°` | Turn smooth (`roll ≤ 1.5°`, `pitch ≤ 3.8°`) |
| **Phase 3 (`MX-28 3.1 N·m`)** | Sprint `0.15 / 0.20` | **Upright (`0` falls)** | `+0.89 / +1.07 m` | `+1.3° / -1.1°` | `8.0° / 8.2°` | `11.0° / 15.7°` | `invalid_state = 0`, `reach_clamped = 0` |
| **Phase 4 (`MX-28 3.1 N·m`)** | Marathon `0.08 / 0.15 / 0.25 / -0.08` | **Upright (`0` falls)** | `+0.26 / +0.38 / +0.52 / -0.05 m` | `-1.1° / -2.9° / +5.5° / -8.9°` | `11.7° / 9.9°` | `11.3° / 13.5° / 21.4° / 18.2°` | `trunk_pid` + `arm_swing` + `stability_stop` active |
| **Phase 4 (`MX-28 3.1 N·m`)** | Marathon `±90°` turns | **Passed (`0` falls)** | — | **`+90.8°` / `-90.9°`** | — | — | Both `/heading/turn_deg` turns settled in `7.4–7.7 s` (`DONE`) |
| **Phase 4 (`MX-28 3.1 N·m`)** | Disturbance (`0.15→-0.10→0.15`) | **Upright (`0` falls)** | — | `+3.8° / +3.3° / +2.5°` | `9.0° / 8.2°` | `10.8°–13.9°` | `stability_stop_count = 0` after threshold tuning |
| **Phase 4/5 (`MX-28 3.1 N·m`)** | **Sprint 3.0 m (`fira_sprint`, `0.20`)** | **Completed (`0` falls)** | **`+3.319 m` (`dy=+0.014 m`)** | **`-0.6°`** (`4.9°` peak) | `7.0° / 17.9°` | `20.7°` (brief peak) | Clean stop past finish line (`x=3.378 m`, upright) |
| **Phase 5 (`MX-64 6.0 / MX-28 2.5`)** | Marathon `0.08 / 0.15` | **Upright (`0` falls)** | `+0.208 / +0.247 m` (`dy=+0.020 / +0.082 m`) | `-5.8° / +1.2°` | `11.6° / 7.1°` (`0.08`), `7.9° / 10.2°` (`0.15`) | `9.2° / 16.3°` (`l_knee`) | Per-joint `yantra.robot` limits @ 12 V; `invalid_state = 0` |
| **Phase 5 (`MX-64 6.0 / MX-28 2.5`)** | Marathon `0.25 / -0.08` | **Upright (`0` falls)** | `+0.298 / +0.092 m` (`dy=-0.210 / +0.150 m`) | `-42.8° / +31.5°` (heading catch-up) | `8.2° / 8.8°` (`0.25`), `1.9° / 4.2°` (`-0.08`) | `27.0° / 7.6°` | `0.25` step clamped `0.10→0.08`; prior heading offset unwound during `-0.08` |
| **Phase 5 (`MX-64 6.0 / MX-28 2.5`)** | Marathon `±90°` turns | **Passed (`0` falls)** | — | **`+95.0°` / `-91.6°`** | — | — | Faster settling (`5.8 s` / `5.9 s` vs `7.4–7.7 s`) |
| **Phase 5 (`MX-64 6.0 / MX-28 2.5`)** | **Sprint 3.0 m (`fira_sprint`, `0.20`)** | **Completed (`0` falls)** | **`x=3.436 m` (`y=+0.164 m`)** | `max_dyaw=23.2°` (28 s seg); `-2.4°` (finish seg) | `7.7° / 10.7°` | `25.7°` (`l_knee` peak) | Crossed `3.15 m` line upright (`28 s` + `6 s` finish push); `0` falls, `0` `stability_stop` |
| **Phase 6 (Zero-jolt + Reach fix)** | **Sprint 3.0 m (`fira_sprint`, `0.20`, 34 s)** | **Completed (`0` falls)** | **`+3.065 m` (`dy=-0.026 m`, stop `x=3.350 m`)** | **`-0.6°`** (`19.9°` peak) | `8.0° / 9.2°` (`wy=1.69`) | **`14.9°`** (`l_knee`) | **`0` reach clamps, `0` missed cycles, `0` activation jolt** (`z=0.2706→0.2707 m`) |
| **Phase 6 (Zero-jolt + Reach fix)** | Marathon `0.08 / 0.15 / -0.08` | **Upright (`0` falls)** | `+0.261 / +0.394 / -0.283 m` | `-2.1° / +22.9° / +9.6°` | `9.4°/7.3°`, `9.2°/9.6°`, `0.8°/3.4°` | **`7.7° / 9.3° / 6.1°`** | **`0` reach clamps, `0` missed cycles**; crisp backward walk (`roll≤0.8°`) |
| **Phase 6 (Zero-jolt + Reach fix)** | Marathon `±90°` turns | **Passed (`0` falls)** | — | **`+91.4°` / `-87.6°`** | — | — | Settled in `5.7 s` / `8.9 s` |

---

## 3. Detailed Changelog by Phase

### Phase 1 — Critical Software Bug Fixes

1. **`HeadingCore` speed-ramp cliff** — [core.py](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/yantra_heading/yantra_heading/core.py), [heading_marathon.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/yantra_heading/config/modes/heading_marathon.yaml), [heading_sprint.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/yantra_heading/config/modes/heading_sprint.yaml), [test_core.py](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/yantra_heading/test/test_core.py)
   - **Root cause:** `HeadingCore.update()` reset `SpeedRamp` whenever `walk_status != WALKING` (including `START_MOVEMENT`/`START_STEP`) and bypassed ramping in `PASSTHROUGH`. When `hold_start_delay` (`1.0 s` marathon, `0.3 s` sprint) elapsed and transitioned `PASSTHROUGH → HOLD`, `cmd_vel.linear.x` instantaneously dropped from full speed (`0.15–0.40 m/s`) back to `0.005 m/s`, pitching the robot forward.
   - **Fix:** Reset `SpeedRamp` only when fallen/paused/stopped with zero command; ramp translational `(x, y)` in `PASSTHROUGH` and `DONE/ABORTED` hold-off while passing operator `yaw_rate` directly; sync `ramp` parameters from `HeadingParams` on every `update()`; guard `SpeedRamp.update()` against overshoot and `IDLE` `< 1e-3` startup deadlock. Added explicit `ramp_accel_*` / `ramp_decel_x` parameters to both heading YAMLs and added `test_no_velocity_cliff_on_passthrough_to_hold` to `test_core.py`.
2. **`WalkEngine` startup invariant & `saveCurrentRobotState()`** — [walk_engine.cpp](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/src/walk_engine.cpp)
   - **Root cause:** `buildTrajectories(START_MOVEMENT)` called `stepFromOrders({0,0,0}, 0)` → `stepFromSupport()`, flipping `is_left_support_foot_` while `phase_ < 0.5`. Every tick of the first half-step failed the invariant check (`WalkEngine exception invalid state`), freezing `last_phase_` at `0.0`. Also, `saveCurrentRobotState()` had `factor = last_phase_` instead of `(last_phase_ - 0.5) / 0.5` for `last_phase_ >= 0.5`, and `trunk_spline_.x()` started `start_movement` at `0.0` instead of `config_.trunk_x_offset`.
   - **Fix:** Preserved `is_left_support_foot_` in `START_MOVEMENT`, initialized `support_to_last_` / `support_to_next_` / trunk & foot poses directly, fixed `factor = (last_phase_ - 0.5) / 0.5`, and anchored `start_movement` `trunk_spline_.x()` at `config_.trunk_x_offset`.
3. **`WalkStabilizer` roll sign & output clamping** — [walk_stabilizer.cpp](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/src/walk_stabilizer.cpp)
   - **Root cause:** `rot_conv::FusedFromQuat` yields positive `fusedRoll` when tilting right (`-Y`), so `error = goal - current < 0` gave a negative `fused_roll_correction` that shifted the trunk `-Y` (further right = positive destabilizing feedback), with `±inf` clamp bounds.
   - **Fix:** Negated lateral shift (`dy = -fused_roll_correction`) and clamped trunk stabilization offsets to `±0.025 m` (pitch) / `±0.020 m` (roll).
4. **IK reset seeds** — [walk_ik.cpp](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/src/walk_ik.cpp), [yantra.srdf](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_moveit_config/config/yantra.srdf)
   - **Fix:** Corrected inverted pitch signs in `WalkIK::reset()` (`pos_vec = {-0.6, 1.1, 0.5, 0.6, -1.1, -0.5}`) and matching SRDF `initial` leg group states.

### Phase 2 — Actuator Fidelity, MX-28 Limits & Foot Contact Physics

1. **Control loop rate & `gz_ros2_control` gain** — [controller.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/config/gazebo_sim/controller.yaml), [yantra.gazebo.xacro](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/gazebo/yantra.gazebo.xacro), sim `walking.yaml` files
   - Raised `controller_manager` `update_rate` from `75` to `200 Hz` (matching `engine_freq: 200.0`).
   - Set `use_sim_time: true` and `update_rate: 200` in `gazebo_sim/modes/{marathon,sprint}/walking.yaml`.
   - Set `<position_proportional_gain>0.25</position_proportional_gain>` in `yantra.gazebo.xacro` (up from default `0.1`; `0.5` proved too aggressive on activation before `initial_position.yaml` matched the settled pose).
2. **Symmetric foot soles & damped ground contact** — [yantravira.urdf.xacro](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/urdf/yantravira/yantravira.urdf.xacro), [yantra.gazebo.xacro](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/gazebo/yantra.gazebo.xacro)
   - STL bounding-box inspection (`left_leg_roll_5.STL` vs `right_leg_roll_6.STL`) confirmed the visual feet are symmetric at `y = ±0.00785 m` in `ank_roll_link` frame, whereas `r_sole_joint` was at `y = 0.0` vs `l_sole_joint` at `y = +0.007`. Mirrored `r_sole_joint` to `origin xyz="0 -0.007 -0.033"` and `r_sole` inertial `y = -0.003`.
   - Added `<gazebo reference="l_sole">` and `<gazebo reference="r_sole">` surface physics (`mu1=1.0, mu2=1.0`, `torsional coefficient=0.5`, `patch_radius=0.05`, critically damped `kp=500000.0, kd=1500.0, minDepth=0.001, maxVel=0.1`; verified via `gz sdf -p`).
3. **Dynamixel MX-28 joint limits** — [yantravira.urdf.xacro](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/urdf/yantravira/yantravira.urdf.xacro)
   - Updated leg joints from `effort="12.0"` to `effort="3.1" velocity="7.0"` (MX-28 @ 14.8V stall) and arms/head from `effort="6.0"` to `effort="2.5" velocity="5.8"` (MX-28 @ 12V).

### Phase 3 — Gait Retuning, CoM Alignment & Real-Robot Safe Mirror

1. **FK CoM finding**: Auditing the URDF revealed `body_link` (`2.80 kg`, 53.6% of total mass) has its CoM at `x = -0.01926 m` in `body_link` frame, and `l_hip_roll`/`r_hip_roll` (`0.479 kg`) are also offset `-0.0266 m` behind `base_link`. Consequently, `trunk_x_offset = 0.005 m` placed the whole-body CoM behind the ankles (`pitch → -90°` on `/reset_pose`), whereas **`trunk_x_offset = 0.020 m`** centers whole-body CoM directly over the soles at `x = +0.0047 m`.
2. **Gait & limit retuning** across [sim marathon walking.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/config/gazebo_sim/modes/marathon/walking.yaml) and [sim sprint walking.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/config/gazebo_sim/modes/sprint/walking.yaml) (plus `robot_name: yantra`):
   - `foot_distance`: `0.16 → 0.12 m` (eliminates `±11.5°` permanent leg splay, matches `0.090 m` hip spacing)
   - `trunk_pitch`: marathon `0.10 → 0.06 rad`, sprint `0.14 → 0.08 rad`
   - `trunk_pitch_p_coef_forward`: `0.20 → 0.08`
   - `double_support_ratio`: marathon `0.07 → 0.18`, sprint `0.05 → 0.12`
   - `trunk_swing`: marathon `0.10 → 0.30`, sprint `0.08 → 0.25`
   - `foot_rise`: marathon `0.020 → 0.028 m`, sprint `0.025 → 0.032 m`
   - `freq`: marathon `1.4 → 1.3 Hz`, sprint `1.6 → 1.5 Hz`
   - `max_step_{x,y,xy,z,angular}`: clamped from `1.0` to `{0.08, 0.04, 0.08, 0.05, 0.30}` (marathon) and `{0.10, 0.04, 0.10, 0.05, 0.30}` (sprint).
3. **Spawn pose alignment** — [initial_position.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/urdf/initial_position.yaml): Updated to the settled standing IK pose (`l_hip_pitch=-0.251, l_knee=1.031, l_ank_pitch=0.841, roll=±0.073, yaw=±0.004`), eliminating any snap on `WALKING_INIT` / `/reset_pose`.
4. **Real-robot mirror** — [real marathon walking.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/config/modes/marathon/walking.yaml), [real sprint walking.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/config/modes/sprint/walking.yaml), [walking.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/config/walking.yaml): Mirrored all safe gait, PID, stability-stop, and arm-swing defaults while preserving `use_sim_time: false`, `update_rate: 75`, and conservative real-robot step/pitch caps (`max_step_x: 0.06` / `0.08`, `trunk_pitch: 0.05` / `0.07`).

### Phase 4 — Closed-Loop Balance, Stability Stop, Arm Swing & Yaw Damping

1. **Proportional arm swing & natural elbows** — [walk_engine.cpp](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/src/walk_engine.cpp), [quintic_walk.cpp](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/src/quintic_walk.cpp)
   - Replaced hardcoded `x_move_amplitude_ = 0.05` with `std::clamp(request_.linear_orders[0], -0.10, 0.10)` (and zero swing when `IDLE` or stopped).
   - Fixed elbow bend from `±120°` backward to natural `35°` forward (`r_el = +35°`, `l_el = -35°`), and set `arm_swing_enabled: true` in all 5 `walking.yaml` files.
2. **Closed-loop `trunk_pid` & `stability_stop`** (all 5 `walking.yaml` files):
   - Enabled `trunk_pid.pitch` (`p: 0.02, d: 0.004, u_clamp: ±0.015 m`) and `trunk_pid.roll` (`p: 0.02, d: 0.004, u_clamp: ±0.012 m`).
   - Enabled `stability_stop.imu.active: true` with thresholds tuned above normal foot-impact spikes (`peak_wx/wy ≈ 1.5–2.6 rad/s` in walking): marathon `pitch 0.32 rad / 3.5 rad/s, roll 0.35 rad / 4.0 rad/s, pause 0.8 s`; sprint `pitch 0.35 rad / 4.0 rad/s, roll 0.38 rad / 4.5 rad/s, pause 0.6 s`. (An initial `1.8 rad/s` threshold triggered falsely mid-stride and caused `PAUSED` freeze falls; raising to `3.5–4.5 rad/s` gave `0` false triggers.)
3. **Heading damping** — [heading_marathon.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/yantra_heading/config/modes/heading_marathon.yaml), [heading_sprint.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/yantra_heading/config/modes/heading_sprint.yaml): Added `hold_kd: 0.05` and `turn_kd: 0.05` (`yaw_sign: 1.0` confirmed).

### Phase 5 — Per-Joint MX-64 / MX-28 Actuator Alignment (`yantra.robot`)

- Updated all 22 revolute joints in [yantravira.urdf.xacro](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/urdf/yantravira/yantravira.urdf.xacro) to match [yantra.robot](file:///home/zmerrr/Documents/Yantravira/src/yantra_manager/config/yantra.robot) at ROBOTIS recommended **12.0 V** typical ratings:
  - **14× `MX-64` (`effort="6.0"` N·m, `velocity="6.6"` rad/s)**: `l_hip_yaw`, `l_hip_roll`, `l_hip_pitch`, `l_knee`, `l_ank_pitch`, `l_ank_roll`, `r_hip_yaw`, `r_hip_roll`, `r_hip_pitch`, `r_knee`, `r_ank_pitch`, `r_ank_roll`, `l_el`, `r_el`.
  - **8× `MX-28` (`effort="2.5"` N·m, `velocity="5.76"` rad/s)**: `l_sho_pitch`, `l_sho_roll`, `r_sho_pitch`, `r_sho_roll`, `head_pan`, `head_tilt`, `l_claw`, `r_claw`.
- Rebuilt `yantra_description`, validated `/tmp/r.urdf` with `check_urdf`, and verified `22/22` joint limits match `yantra.robot`.
- **Empirical observation**: Both `marathon` and `fira_sprint` passed with **0 falls** and faster `±90°` turns (`5.8–5.9 s` vs `7.4–7.7 s`). Because 12.0 V no-load speed is `6.6 rad/s` (vs `7.0` earlier) and `6.0 N·m` pushes off more briskly, brief sprint swing-knee lag peaks reached `25.7°` (`max_dyaw=23.2°` mid-track while oscillating around held heading) without destabilizing or triggering `stability_stop`.

### Phase 6 — Anti-Jolt Controller Activation, Zero Reach-Clamp & Anti-Jitter

1. **Eliminated `Foot goal beyond leg reach, clamped` warnings & reduced walking jitter** — all 5 `walking.yaml` files:
   - Lowered `trunk_height` from `0.245` → **`0.235 m`** (adding `10 mm` vertical leg margin / `~17 mm` horizontal reach relative to `0.2076 m` leg reach) and softened `trunk_pid.{pitch,roll}.d` from `0.005/0.004` → **`0.002`** to avoid high-frequency IMU impact micro-jitter under `6.0 N·m` MX-64 leg torque.
   - Set `rviz_visualization: false` (keeping `debug_active: true`) in both `gazebo_sim/modes/*/walking.yaml` files to eliminate missed 200 Hz control cycles.
   - **Result**: Reach-clamp warnings dropped from `16+` → **`0`**, missed 200 Hz cycles dropped from `1–2` → **`0`**, sprint `max_jerr` dropped `25.7° → 14.9°`, and sprint `peak_wy` dropped `2.42 → 1.69 rad/s`.
2. **Eliminated controller-load jolt** — [quintic_walk.hpp](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/include/quintic_walk/quintic_walk.hpp), [quintic_walk.cpp](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/src/quintic_walk.cpp), [yantra_gazebo.launch.py](file:///home/zmerrr/Documents/Yantravira/src/yantra_motion/quintic_walk/launch/yantra_gazebo.launch.py), [initial_position.yaml](file:///home/zmerrr/Documents/Yantravira/src/yantra_misc/yantra_description/urdf/initial_position.yaml):
   - In `QuinticWalk::on_activate()`, seeded all 18 claimed command interfaces from live `state_interfaces_` and entered `WALKING_INIT` with a frequency-scaled `1.5 s` cosine blend (`init_total_steps_ = round(1.5 * engine_freq)` = `300` ticks at `200 Hz`) covering both the 12 leg joints and the 6 arm joints (so `r_el/l_el` no longer snap `0° → ±35°` on first step).
   - Lowered Gazebo spawn height from `-z 0.35` → **`-z 0.275`** (`4 mm` above settled standing `z = 0.271 m`) and updated `initial_position.yaml` to the exact settled `trunk_height: 0.235` pose (`hip_pitch=±0.335, knee=±1.214, ank_pitch=±0.959, r_el=+0.611, l_el=-0.611`).
   - **Result**: Spawn → `quintic_walk` activation shift measured **`Δz = +0.1 mm`** (`0.2706 → 0.2707 m`) and **`Δpitch = -0.08°`** (`0.0834 → 0.0821 rad`).

---

## 4. Dynamixel MX-28 & MX-64 Torque & Mass-Budget Analysis

### 4.1 Official ROBOTIS MX-28 & MX-64 Specifications

| Model | Supply Voltage | Stall Torque | No-Load Speed | Stall Current | Applied in `yantravira.urdf.xacro` |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **MX-28** | `11.1 V` (3S LiPo) | `2.3 N·m` | `50 rpm` (`5.24 rad/s`) | `~1.3 A` | — |
| **MX-28** | **`12.0 V` (Recommended)** | **`2.5 N·m`** | **`55 rpm` (`5.76 rad/s`)** | **`1.4 A`** | **Yes (`8` joints: shoulders, head, claws)** |
| **MX-28** | `14.8 V` (4S LiPo / Max) | `3.1 N·m` | `67 rpm` (`7.02 rad/s`) | `1.7 A` | *(Tested earlier as worst-case leg bound)* |
| **MX-64** | `11.1 V` (3S LiPo) | `5.5 N·m` | `58 rpm` (`6.07 rad/s`) | `~3.8 A` | — |
| **MX-64** | **`12.0 V` (Recommended)** | **`6.0 N·m`** | **`63 rpm` (`6.60 rad/s`)** | **`4.1 A`** | **Yes (`14` joints: 12 legs + `l_el`/`r_el`)** |
| **MX-64** | `14.8 V` (4S LiPo / Max) | `7.3 N·m` | `78 rpm` (`8.17 rad/s`) | `5.2 A` | — |

Per [yantra.robot](file:///home/zmerrr/Documents/Yantravira/src/yantra_manager/config/yantra.robot), the 22 Dynamixel actuators map to URDF limits (`12.0 V` typical) as:
- **MX-64 (`effort="6.0"`, `velocity="6.6"`) — 14 joints**: `r_el` (5), `l_el` (6), `r_hip_yaw` (7), `l_hip_yaw` (8), `r_hip_roll` (9), `l_hip_roll` (10), `r_hip_pitch` (11), `l_hip_pitch` (12), `r_knee` (13), `l_knee` (14), `r_ank_pitch` (15), `l_ank_pitch` (16), `r_ank_roll` (17), `l_ank_roll` (18).
- **MX-28 (`effort="2.5"`, `velocity="5.76"`) — 8 joints**: `r_sho_pitch` (1), `l_sho_pitch` (2), `r_sho_roll` (3), `l_sho_roll` (4), `head_pan` (19), `head_tilt` (20), `l_claw` (21), `r_claw` (22).

### 4.2 URDF Mass & Single-Support Torque Requirement

Auditing `/tmp/yantra_audit.urdf` (`yantra_compose.urdf.xacro` + `yantravira.urdf.xacro`) yields a total mass of **`5.220 kg`**:
- Torso (`body_link`): **`2.800 kg`** (`com = [-0.0193, 0.0004, +0.0853] m`)
- Head + IMU + Camera (`head_pan`, `head_tilt`, `imu_link`, `cam_link`): **`0.500 kg`**
- Arms (`2 × [0.013 + 0.139 + 0.085 + 0.013]`): **`0.500 kg`**
- Legs (`2 × [0.023 + 0.239 + 0.142 + 0.024 + 0.239 + 0.033 + 0.010]`): **`1.420 kg`** (`0.710 kg` per leg)

During **single support**, the stance leg supports `~4.51 kg` (`44.2 N` gravitational load above the stance ankle, or up to `~60–75 N` peak dynamic load at `1.3–1.6 g` vertical landing impulse):

| Stance Configuration | Knee Angle | Effective Knee Lever Arm | Static Knee Torque (`44.2 N`) | Dynamic Peak Knee Torque (~1.4×) | vs. MX-64 12.0 V (`6.0 N·m`) | vs. MX-28 14.8 V (`3.1 N·m`) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Old `initial_position.yaml`** | `71.3°` (`1.245 rad`) | `~0.085 m` | **`~3.76 N·m`** | **`~5.26 N·m`** | `63%` static / `88%` peak | **121% / 170% (exceeds stall)** |
| **Retuned Phase 3 Stance** | `59.1°` (`1.031 rad`) | `~0.060 m` | **`~2.65 N·m`** | **`~3.71 N·m`** | **`44%` static / `62%` peak** | `85%` static / `120%` peak |

And for **ankle pitch / hip roll** during single-support COM sway (`~0.06 m` lateral offset from stance sole to CoM):
- Stance `hip_roll` / `ank_roll` static torque: `44.2 N × 0.06 m ≈ 2.65 N·m` (**`44%` of MX-64 12.0 V stall**, vs `85%` on single MX-28 @ 14.8 V).

### 4.3 Empirical Finding & Hardware Notes

> [!IMPORTANT]
> **Matched `yantra.robot` Configuration:** Using **MX-64 (`6.0 N·m`, `6.6 rad/s` @ 12.0 V)** on the 12 leg joints + elbows and **MX-28 (`2.5 N·m`, `5.76 rad/s` @ 12.0 V)** on shoulders/head/claws matches the physical servo bus in [yantra.robot](file:///home/zmerrr/Documents/Yantravira/src/yantra_manager/config/yantra.robot) and reduces leg torque utilization from `85–120%` down to **`44–62%`** on a `5.22 kg` chassis. In Gazebo, both `marathon` (`0.08–0.25`, `-0.08`, `±90°` turns) and the `3.0 m` `fira_sprint` trial completed with **0 falls** and **0 `stability_stop`** triggers.

**Pre-run hardware notes:**
1. **Verify actual voltage & bus configuration**: All 22 joints in [yantra.robot](file:///home/zmerrr/Documents/Yantravira/src/yantra_manager/config/yantra.robot) use Protocol 2.0 at `1 Mbps`; if powered by a 4S LiPo (`14.8 V`) instead of `12.0 V`, real MX-64/MX-28 headroom increases further (`7.3 / 3.1 N·m`, `8.17 / 7.02 rad/s`).
2. **Upper-body loads (`MX-28`)**: With `0.250 kg` per arm (`0.237 m` shoulder-to-claw reach), static shoulder gravity torque stays below `~0.35 N·m` (`~14%` of MX-28 12.0 V stall), leaving ample margin for `arm_swing_enabled: true`.
3. **Thermal telemetry**: Keep `trunk_height` at **`0.235–0.245 m`** (never deep crouch) and monitor Dynamixel `Present_Temperature` / `Present_Current` during initial tethered `marathon` walks (`0.05–0.15 m/s`).

---

## 5. Sim vs. Real-Robot Config Mirror & Pre-Hardware Checklist

| Parameter | Sim Marathon (`gazebo_sim/modes/marathon`) | Real Marathon (`config/modes/marathon`) | Sim Sprint (`gazebo_sim/modes/sprint`) | Real Sprint (`config/modes/sprint`) |
| :--- | :--- | :--- | :--- | :--- |
| `use_sim_time` | `true` | `false` | `true` | `false` |
| `update_rate` | `200` | `75` | `200` | `75` |
| `foot_distance` | `0.12` | `0.12` | `0.12` | `0.12` |
| `trunk_height` | `0.235` | `0.235` | `0.235` | `0.235` |
| `trunk_x_offset` | `0.020` | `0.020` | `0.020` | `0.020` |
| `trunk_pitch` | `0.06` | `0.05` (conservative) | `0.08` | `0.07` (conservative) |
| `double_support_ratio` | `0.18` | `0.18` | `0.12` | `0.12` |
| `trunk_swing` | `0.30` | `0.30` | `0.25` | `0.25` |
| `foot_rise` | `0.028` | `0.028` | `0.032` | `0.032` |
| `freq` | `1.3` | `1.3` | `1.5` | `1.5` |
| `max_step_x / xy` | `0.08 / 0.08` | `0.06 / 0.06` | `0.10 / 0.10` | `0.08 / 0.08` |
| `trunk_pid` (pitch / roll) | `p=0.02, d=0.002` (`±0.015 / ±0.012`) | `p=0.02, d=0.002` (`±0.015 / ±0.012`) | `p=0.02, d=0.002` (`±0.015 / ±0.012`) | `p=0.02, d=0.002` (`±0.015 / ±0.012`) |
| `stability_stop.imu.active` | `true` (`0.32 / 3.5`, `0.35 / 4.0`) | `true` (`0.32 / 3.5`, `0.35 / 4.0`) | `true` (`0.35 / 4.0`, `0.38 / 4.5`) | `true` (`0.35 / 4.0`, `0.38 / 4.5`) |
| `arm_swing_enabled` | `true` | `true` | `true` | `true` |

**Pre-Hardware Bringup Checklist:**
1. Confirm joint offsets (`offset.yaml`) and motor directions (`Drive_Mode`) on a gantry/stand before placing feet on the floor (`initial_position.yaml` standing pose).
2. Verify `/imu_sensor_broadcaster/imu` roll/pitch signs match Gazebo convention (tilting robot forward = `+pitch`, tilting right = `+roll`).
3. Verify `yaw_sign` with a gentle in-place turn (`wz = +0.3`) while supported; flip `yaw_sign: -1.0` in `heading_*.yaml` only if positive `angular.z` turns clockwise.
4. Start tethered in `mode:=marathon` at `vx = 0.05 m/s` before ramping up to `0.10–0.15 m/s` or testing `mode:=sprint`.

---

## 6. Verification Commands

```bash
export PATH=/usr/bin:$PATH
export ROS_DOMAIN_ID=96
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/Documents/Yantravira
source /opt/ros/jazzy/setup.bash

# Build modified packages
colcon build --symlink-install --executor sequential --packages-select \
  yantra_description yantra_moveit_config quintic_walk yantra_heading
source install/setup.bash

# Unit tests & URDF validation
/usr/bin/python3 -m pytest src/yantra_mission/test src/yantra_safety/test src/yantra_motion/yantra_heading/test -q
xacro src/yantra_misc/yantra_description/urdf/yantra_compose.urdf.xacro sim_mode:=true > /tmp/r.urdf && check_urdf /tmp/r.urdf

# Launch simulation (marathon or sprint)
ros2 launch quintic_walk yantra_gazebo.launch.py mode:=sprint world:=fira_sprint
# Command walk via /cmd_vel_raw (10 Hz)
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 0.20}}"
```
