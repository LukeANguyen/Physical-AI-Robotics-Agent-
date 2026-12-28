"""ROS 2 launch file bringing up Gazebo warehouse, TurtleBot3, and EdgeAgent safety watchdog."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("edgeagent_bringup")
    world_path = os.path.join(pkg_share, "worlds", "warehouse_room.sdf")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    x_pose = LaunchConfiguration("x_pose", default="-2.2")
    y_pose = LaunchConfiguration("y_pose", default="0.0")

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
        ),
        launch_arguments={"world": world_path}.items(),
    )

    tb3_spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("turtlebot3_gazebo"), "launch", "spawn_turtlebot3.launch.py")
        ),
        launch_arguments={"x_pose": x_pose, "y_pose": y_pose}.items(),
    )

    safety_watchdog = Node(
        package="edgeagent_bringup",
        executable="safety_watchdog",
        name="edgeagent_safety_watchdog",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "max_linear_mps": 0.20,
                "max_angular_rps": 1.50,
                "stop_distance_m": 0.42,
                "cmd_timeout_s": 0.50,
            }
        ],
    )

    bridge_node = Node(
        package="edgeagent_bringup",
        executable="ros2_bridge_node",
        name="edgeagent_bridge_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("x_pose", default_value="-2.2"),
            DeclareLaunchArgument("y_pose", default_value="0.0"),
            gazebo_launch,
            tb3_spawn,
            safety_watchdog,
            bridge_node,
        ]
    )
