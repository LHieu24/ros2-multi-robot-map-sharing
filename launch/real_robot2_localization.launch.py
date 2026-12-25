"""Compatibility entry point: localize robot2 on its own map, without map fitting."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2'),
        IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(__file__).with_name('robot_localization.launch.py'))),
        launch_arguments={'namespace':LaunchConfiguration('namespace')}.items())])
