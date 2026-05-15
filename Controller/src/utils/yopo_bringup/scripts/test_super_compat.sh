#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../../../.." && pwd)"

source_safe() {
  set +u
  # shellcheck disable=SC1090
  source "$1"
  set -u
}

source_safe /opt/ros/humble/setup.bash

if [[ -f "${REPO_ROOT}/Controller/src/install_ros2/setup.bash" ]]; then
  source_safe "${REPO_ROOT}/Controller/src/install_ros2/setup.bash"
fi

if [[ -f "${REPO_ROOT}/Simulator/src/install_ros2/setup.bash" ]]; then
  source_safe "${REPO_ROOT}/Simulator/src/install_ros2/setup.bash"
fi

LOG_FILE="${REPO_ROOT}/super_compat_test.log"
echo "[test] launching super_compat system..."
ros2 launch yopo_bringup system.launch.py planner_method:=super_compat \
  lidar_topic:=/lidar_points odom_topic:=/sim/odom ctrl_topic:=/so3_control/pos_cmd \
  world_frame_cloud:=false >"${LOG_FILE}" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  if kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    kill "${LAUNCH_PID}" || true
    wait "${LAUNCH_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

sleep 8

echo "[test] publish one goal..."
timeout 5 ros2 topic pub --once /move_base_simple/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 8.0, y: 2.0, z: 2.0}, orientation: {w: 1.0}}}" >/dev/null

echo "[test] check /sim/odom ..."
timeout 10 ros2 topic echo /sim/odom --once >/dev/null
if timeout 5 ros2 topic info /lidar_points >/dev/null 2>&1; then
  echo "[test] check /lidar_points ..."
  timeout 10 ros2 topic echo /lidar_points --once >/dev/null
else
  echo "[test] check /lidar_points_world ..."
  timeout 10 ros2 topic echo /lidar_points_world --once >/dev/null
fi
echo "[test] check /so3_control/pos_cmd ..."
timeout 10 ros2 topic echo /so3_control/pos_cmd --once >/dev/null

echo "[test] PASS: super_compat branch publishes control commands."
