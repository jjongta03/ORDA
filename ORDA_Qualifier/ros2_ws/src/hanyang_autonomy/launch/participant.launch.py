from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution([
        FindPackageShare('hanyang_autonomy'), 'config', 'participant.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('run_object_detection', default_value='true'),
        Node(package='hanyang_autonomy', executable='autonomy',
             name='hanyang_autonomy', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
        Node(package="hanyang_autonomy", executable="object_detection",
             name="object_detection", output="screen",
             condition=IfCondition(LaunchConfiguration('run_object_detection')),
             parameters=[LaunchConfiguration("params_file")]),
    ])
