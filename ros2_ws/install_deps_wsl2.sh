#!/usr/bin/env bash
set -eo pipefail

# Install required ROS 2 Humble off-the-shelf packages (MoveIt 2, Pilz, ros2_control, FANUC URDF)
# and build the in-house `arm_cell_bridge` package in WSL2 Ubuntu 22.04 / native Ubuntu 22.04.

export PYTHONNOUSERSITE=1
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "[arm_cell] Installing ROS 2 Humble MoveIt 2, Pilz, ros2_control & FANUC M-10iA packages..."
sudo apt-get update
sudo apt-get install -y \
  ros-humble-moveit \
  ros-humble-pilz-industrial-motion-planner \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-joint-state-broadcaster \
  ros-humble-joint-trajectory-controller \
  ros-humble-moveit-resources-fanuc-description \
  ros-humble-moveit-resources-fanuc-moveit-config \
  python3-colcon-common-extensions

echo "[arm_cell] Building arm_cell_bridge in ${WS_DIR}..."
source /opt/ros/humble/setup.bash
cd "${WS_DIR}"
colcon build --base-paths src/arm_cell_bridge --packages-select arm_cell_bridge

echo "[arm_cell] Setup complete! Start the ROS 2 stack with: bash ${WS_DIR}/start_arm_cell.sh"
