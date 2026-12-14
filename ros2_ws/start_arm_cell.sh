#!/usr/bin/env bash
set -eo pipefail

# Isolate ROS 2 Humble Python tooling from newer ~/.local setuptools/packaging packages
export PYTHONNOUSERSITE=1
export PYTHONUNBUFFERED=1

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash

# Cleanly terminate any stale previous arm_cell ROS 2 instance so port 9100 & DDS never conflict.
pkill -f "arm_cell_bringup.launch.py" 2>/dev/null || true
pkill -f "/arm_cell_bridge/lib/arm_cell_bridge/bridge_node" 2>/dev/null || true
pkill -f "moveit_ros_move_group/move_group" 2>/dev/null || true
pkill -f "controller_manager/ros2_control_node" 2>/dev/null || true
pkill -f "robot_state_publisher" 2>/dev/null || true
sleep 0.6

if [ ! -f "${WS_DIR}/install/setup.bash" ]; then
  echo "[arm_cell] Building ROS 2 Humble workspace (arm_cell_bridge)..."
  cd "${WS_DIR}"
  colcon build --base-paths src/arm_cell_bridge --packages-select arm_cell_bridge
fi

source "${WS_DIR}/install/setup.bash"
echo "[arm_cell] Launching FANUC M-10iA MoveIt 2 + ros2_control + Axiom TCP Bridge (port 9100)..."
exec ros2 launch arm_cell_bridge arm_cell_bringup.launch.py "$@"
