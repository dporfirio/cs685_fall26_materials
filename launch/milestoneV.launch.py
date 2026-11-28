"""Launch milestone V in the large house environment."""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    start_arguments = [
        DeclareLaunchArgument(
            "minimal", default_value="false", choices=["true", "false"],
            description="Load only the kitchen counter, floor, and robot",
        ),
        DeclareLaunchArgument(
            "start_lift_fraction", default_value="0.8",
            description="Initial lift travel fraction: 0 is bottom, 1 is top",
        ),
        DeclareLaunchArgument(
            "start_head_pan", default_value=str(-math.pi / 2),
            description="Initial head pan in radians, or 'model' for the default pose",
        ),
        DeclareLaunchArgument(
            "start_head_tilt", default_value=str(-math.pi / 6),
            description="Initial head tilt in radians, or 'model' for the default pose",
        ),
        DeclareLaunchArgument("start_x", default_value="3.0", description="Initial world x position in meters"),
        DeclareLaunchArgument("start_y", default_value="-1.0", description="Initial world y position in meters"),
        DeclareLaunchArgument("start_yaw", default_value="3.14", description="Initial world yaw in radians, or model to retain the scene orientation"),
    ]
    return LaunchDescription(start_arguments + [
        GroupAction([
            # Use the project's recommended ROS middleware, preserving overrides.
            SetEnvironmentVariable(
                "RMW_IMPLEMENTATION",
                EnvironmentVariable("RMW_IMPLEMENTATION", default_value="rmw_cyclonedds_cpp"),
            ),
            SetEnvironmentVariable("CS685_LARGE_HOUSE_MINIMAL", LaunchConfiguration("minimal")),
            SetEnvironmentVariable(
                "CS685_START_LIFT_FRACTION", LaunchConfiguration("start_lift_fraction")
            ),
            SetEnvironmentVariable("CS685_START_HEAD_PAN", LaunchConfiguration("start_head_pan")),
            SetEnvironmentVariable("CS685_START_HEAD_TILT", LaunchConfiguration("start_head_tilt")),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("cs685_fall26_materials"),
                        "launch",
                        "large_house_bringup.launch.py",
                    ])
                ),
                launch_arguments={
                    "start_x": LaunchConfiguration("start_x"),
                    "start_y": LaunchConfiguration("start_y"),
                    "start_yaw": LaunchConfiguration("start_yaw"),
                    "mode": "position",
                }.items(),
            ),
        ]),
    ])
