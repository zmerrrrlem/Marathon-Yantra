#!/usr/bin/env bash
# Host-side preflight for the Raspberry Pi 5 deployment.
#
# Run this on the Pi host (not inside the container) once, with the robot
# connected. It installs the udev rules that create /dev/u2d2 and /dev/stm32,
# makes the headless Xauthority file, and checks Docker/devices.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_DIR"

echo "==> Installing udev rules (sudo required)"
sudo cp 99-dynamixel.rules 99-usb-microcontroller.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "==> Preparing a headless-safe ~/.Xauthority"
touch "$HOME/.Xauthority"

echo "==> Checking robot devices"
missing=0
for dev in /dev/u2d2 /dev/stm32; do
  if [ -e "$dev" ]; then
    ls -l "$dev"
  else
    echo "WARNING: $dev not found (check the U2D2 / STM32 USB connections)"
    missing=1
  fi
done

echo "==> Checking Docker"
if ! command -v docker >/dev/null 2>&1; then
  echo "ERROR: docker is not installed" >&2
  exit 1
fi
docker info >/dev/null
if ! docker compose version >/dev/null 2>&1; then
  echo "ERROR: the Docker Compose plugin is not installed (docker compose ...)" >&2
  exit 1
fi

echo "==> Checking git submodule (dynamixel_msgs)"
if [ -z "$(ls -A src/yantra_msgs/dynamixel_msgs 2>/dev/null)" ]; then
  echo "WARNING: src/yantra_msgs/dynamixel_msgs is empty; run:" >&2
  echo "  git submodule update --init --recursive" >&2
fi

echo
echo "==> Preflight finished"
if [ "$missing" -ne 0 ]; then
  echo "Connect the missing device(s), then re-run this script." >&2
fi
cat <<'EOF'

Next steps on the Pi:
  docker compose -f compose.pi.yaml up -d --build
  docker exec -it altair_ws bash
  # inside the container:
  cd /home/altair01/altair_ws
  source /opt/ros/jazzy/setup.bash
  ./scripts/install_deps.sh
  colcon build --symlink-install --executor sequential --parallel-workers 2 \
    --packages-select \
    dynamixel_msgs dynamixel_hardware \
    microcontroller_hardware_node yantra_description yantra_moveit_config \
    biped_interfaces yantra_msgs ros2_python_extension bio_ik rot_conv \
    quintic_splines param_manager command_center head_controller quintic_walk \
    yantra_heading yantra_safety yantra_odometry_fuser yantra_mission \
    yantra_control yantra_bringup yantra_teleop yantra_data offset_editor
  source install/setup.bash
EOF
