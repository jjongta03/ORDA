"""Lap-time stack (docs/FAST.md): the drive.launch.py nodes with config/fast.yaml, except that the
main node runs hanyang_autonomy.fast.fast_main (same node name, still the only command publisher).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = FindPackageShare('hanyang_autonomy')
    params = LaunchConfiguration('params_file')
    stage = ParameterValue(LaunchConfiguration('stage_aware_processing'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([share, 'config', 'fast.yaml'])),
        DeclareLaunchArgument('cone_params_file',
                              default_value=PathJoinSubstitution([share, 'config', 'cone_fast_observer.yaml'])),
        DeclareLaunchArgument('stage_aware_processing', default_value='true'),
        DeclareLaunchArgument('publish_debug', default_value='false'),
        DeclareLaunchArgument('main_module', default_value='hanyang_autonomy.fast.fast_main'),
        DeclareLaunchArgument('lane_module', default_value='hanyang_autonomy.fast.fast_lane'),
        ExecuteProcess(cmd=['python3', '-m', LaunchConfiguration('main_module'), '--ros-args',
                            '-r', '__node:=hanyang_autonomy', '--params-file', params],
                       name='fast_main', output='screen'),
        Node(package='hanyang_autonomy', executable='object_detection', name='object_detection',
             output='screen', parameters=[params]),
        Node(package='hanyang_autonomy', executable='perception_judge', name='perception_judge',
             output='screen', parameters=[params]),
        # Lane node with the pedestrian lateral shift input (fast/fast_lane.py, subclass of lane_node).
        ExecuteProcess(cmd=['python3', '-m', LaunchConfiguration('lane_module'), '--ros-args',
                            '-r', '__node:=lane_node', '--params-file', params,
                            '-p', ['stage_aware_processing:=', LaunchConfiguration('stage_aware_processing')],
                            '-p', ['publish_debug:=', LaunchConfiguration('publish_debug')],
                            '-p', 'debug_rate_hz:=2.0'],
                       name='lane', output='screen'),
        Node(package='hanyang_autonomy', executable='cone_observer', name='cone_observer', output='screen',
             parameters=[LaunchConfiguration('cone_params_file')]),
        Node(package='hanyang_autonomy', executable='road_observer', name='road_observer', output='screen',
             parameters=[params, {'stage_aware_processing': stage}]),
    ])
