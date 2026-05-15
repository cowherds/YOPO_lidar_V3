import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

_DEFAULT_YOPO = str(Path(__file__).resolve().parents[5] / "YOPO")


def generate_launch_description():
    yopo_root = LaunchConfiguration("yopo_root")
    weight = LaunchConfiguration("weight")
    planner_method = LaunchConfiguration("planner_method")
    odom_topic = LaunchConfiguration("odom_topic")
    lidar_topic = LaunchConfiguration("lidar_topic")
    ctrl_topic = LaunchConfiguration("ctrl_topic")
    world_frame_cloud = LaunchConfiguration("world_frame_cloud")

    yopo_root_arg = DeclareLaunchArgument(
        "yopo_root",
        default_value=_DEFAULT_YOPO,
        description="Absolute path to the YOPO/ folder.",
    )
    weight_arg = DeclareLaunchArgument(
        "weight",
        default_value="saved/YOPO_1/epoch50.pth",
        description="Weights .pth path (relative to yopo_root unless absolute).",
    )
    planner_method_arg = DeclareLaunchArgument(
        "planner_method",
        default_value="yopo",
        description="Planner branch to run: yopo | super_compat",
    )
    odom_topic_arg = DeclareLaunchArgument("odom_topic", default_value="/sim/odom")
    lidar_topic_arg = DeclareLaunchArgument("lidar_topic", default_value="/lidar_points")
    ctrl_topic_arg = DeclareLaunchArgument("ctrl_topic", default_value="/so3_control/pos_cmd")
    world_frame_cloud_arg = DeclareLaunchArgument(
        "world_frame_cloud",
        default_value="false",
        description="Whether lidar points are already in world frame for super_compat branch.",
    )

    sim_ctrl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("so3_quadrotor_simulator"),
                "launch",
                "simulator_attitude_control.launch.py",
            )
        )
    )

    sensor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("sensor_simulator"),
                "launch",
                "sensor_simulator.launch.py",
            )
        )
    )

    yopo_node = ExecuteProcess(
        cmd=[
            "bash",
            "-lc",
            [
                "cd ",
                yopo_root,
                " && source /opt/ros/${ROS_DISTRO:-humble}/setup.bash",
                " && conda run -n yopo bash scripts/run_yopo_ros2.sh ",
                " --weight=",
                weight,
            ],
        ],
        output="screen",
        emulate_tty=False,
        condition=IfCondition(PythonExpression(["'", planner_method, "' == 'yopo'"])),
    )

    super_compat_node = Node(
        package="yopo_bringup",
        executable="super_compat_planner.py",
        name="super_compat_planner",
        output="screen",
        condition=IfCondition(PythonExpression(["'", planner_method, "' == 'super_compat'"])),
        parameters=[
            {
                "odom_topic": odom_topic,
                "lidar_topic": lidar_topic,
                "ctrl_topic": ctrl_topic,
                "world_frame_cloud": world_frame_cloud,
            }
        ],
    )

    return LaunchDescription([
        yopo_root_arg,
        weight_arg,
        planner_method_arg,
        odom_topic_arg,
        lidar_topic_arg,
        ctrl_topic_arg,
        world_frame_cloud_arg,
        sim_ctrl_launch,
        sensor_launch,
        yopo_node,
        super_compat_node,
    ])
