#!/usr/bin/env bash
# Install the ROS dependencies for the packages this deployment builds.
#
# Run this INSIDE the container after `docker compose ... up -d`, before
# `colcon build`. The Docker image only carries the base walking stack; rosdep
# resolves the rest (behaviortree_cpp, backward_ros,
# generate_parameter_library, realtime_tools, pybind11, ...).
#
#   docker exec -it altair_ws /home/altair01/altair_ws/scripts/install_deps.sh
#
# Only the packages in PACKAGES are resolved, so the Pi does not download the
# vision / Gazebo dependencies of the rest of the workspace.
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS_DIR"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ERROR: /opt/ros/jazzy/setup.bash not found" >&2
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash

PACKAGES=(
  dynamixel_msgs
  dynamixel_hardware
  microcontroller_hardware_node
  yantra_description
  yantra_moveit_config
  biped_interfaces
  yantra_msgs
  ros2_python_extension
  bio_ik
  rot_conv
  quintic_splines
  param_manager
  command_center
  head_controller
  quintic_walk
  yantra_heading
  yantra_safety
  yantra_odometry_fuser
  yantra_mission
  yantra_control
  yantra_bringup
  yantra_teleop
  yantra_data
  offset_editor
)

# Resolve package directories from the (mounted) source tree.
mapfile -t PKG_PATHS < <(colcon list --paths-only --packages-select "${PACKAGES[@]}")

if [ "${#PKG_PATHS[@]}" -eq 0 ]; then
  echo "ERROR: none of the expected packages were found under $WS_DIR/src" >&2
  exit 1
fi

echo "==> Updating rosdep"
rosdep update

echo "==> Installing workspace dependencies for ${#PKG_PATHS[@]} packages"
# -r keeps going when a package has an unresolvable dependency (for example
# the stale yantra_robot_description key in quintic_walk/package.xml).
rosdep install --from-paths "${PKG_PATHS[@]}" --ignore-src -y -r

echo "==> Done"
