from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    odom_topic = LaunchConfiguration("odom_topic")
    lidar_topic = LaunchConfiguration("lidar_topic")
    ctrl_topic = LaunchConfiguration("ctrl_topic")
    world_frame_cloud = LaunchConfiguration("world_frame_cloud")
    use_default_goal = LaunchConfiguration("use_default_goal")

    return LaunchDescription(
        [
            DeclareLaunchArgument("odom_topic", default_value="/sim/odom"),
            DeclareLaunchArgument("lidar_topic", default_value="/lidar_points"),
            DeclareLaunchArgument("ctrl_topic", default_value="/so3_control/pos_cmd"),
            DeclareLaunchArgument("world_frame_cloud", default_value="false"),
            DeclareLaunchArgument("use_default_goal", default_value="false"),
            Node(
                package="yopo_bringup",
                executable="super_compat_planner.py",
                name="super_compat_planner",
                output="screen",
                parameters=[
                    {
                        "odom_topic": odom_topic,
                        "lidar_topic": lidar_topic,
                        "ctrl_topic": ctrl_topic,
                        "world_frame_cloud": world_frame_cloud,
                        "use_default_goal": use_default_goal,
                    }
                ],
            ),
        ]
    )
