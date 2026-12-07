"""Start Stretch in the rearranged large house."""

from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        GroupAction([
            SetEnvironmentVariable("CS685_HOUSE_SCENE", "new_large_house"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("cs685_fall26_materials"),
                        "launch",
                        "large_house.launch.py",
                    ])
                ),
            ),
        ]),
    ])
