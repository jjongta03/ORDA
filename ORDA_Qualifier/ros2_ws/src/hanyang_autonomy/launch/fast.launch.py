"""Lap-time experiments: the existing drive stack with config/fast.yaml (see docs/FAST.md).

Same nodes as drive.launch.py (one command publisher: the hanyang_autonomy main node),
different parameters. Other drive.launch.py arguments pass through, e.g. params_file:=...
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('hanyang_autonomy')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([share, 'config', 'fast.yaml'])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'drive.launch.py'])),
            launch_arguments={'params_file': LaunchConfiguration('params_file')}.items()),
    ])
