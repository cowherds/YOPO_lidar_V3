#!/usr/bin/env python3
from pathlib import Path
import shutil
import signal
import subprocess
import sys


def main() -> int:
    ros2_bin = shutil.which("ros2")
    if ros2_bin is None:
        print("[test_super] 'ros2' not found in PATH.")
        print("[test_super] Please source ROS2 first, e.g. source /opt/ros/humble/setup.bash")
        return 1

    repo_root = Path(__file__).resolve().parents[1]
    launch_file = (
        repo_root
        / "Controller"
        / "src"
        / "utils"
        / "yopo_bringup"
        / "launch"
        / "super_compat_only.launch.py"
    )
    if not launch_file.exists():
        print(f"[test_super] Launch file not found: {launch_file}")
        return 1

    workspace_setup = repo_root / "install" / "setup.bash"
    if not workspace_setup.exists():
        print(f"[test_super] Missing setup file: {workspace_setup}")
        print("[test_super] Please build workspace once so yopo_bringup is installed.")
        return 1

    launch_cmd = (
        "unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH; "
        "source /opt/ros/humble/setup.bash; "
        f"source '{workspace_setup}'; "
        f"ros2 launch '{launch_file}' "
        "odom_topic:=/sim/odom "
        "lidar_topic:=/lidar_points "
        "ctrl_topic:=/so3_control/pos_cmd "
        "world_frame_cloud:=false "
        "use_default_goal:=false"
    )
    cmd = ["bash", "-lc", launch_cmd]
    print("[test_super] Launching SUPER-compat method:")
    print(f"[test_super] ros2 launch {launch_file} ...")
    print("[test_super] This script starts planner only (no simulator/controller).")

    try:
        proc = subprocess.Popen(cmd)
    except FileNotFoundError:
        print("[test_super] Failed to execute ros2 command.")
        return 1

    def _forward_signal(sig_num, _frame):
        if proc.poll() is None:
            proc.send_signal(sig_num)

    signal.signal(signal.SIGINT, _forward_signal)
    signal.signal(signal.SIGTERM, _forward_signal)

    return proc.wait()


if __name__ == "__main__":
    sys.exit(main())
