from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def stack_description(debug=False):
    default_params = PathJoinSubstitution([
        FindPackageShare('hanyang_autonomy'), 'config', 'participant.yaml',
    ])
    cone_params = PathJoinSubstitution([
        FindPackageShare('hanyang_autonomy'), 'config', 'cone_fast_observer.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('stage_aware_processing', default_value='true'),
        DeclareLaunchArgument('publish_debug', default_value='true' if debug else 'false'),
        DeclareLaunchArgument('debug_rate_hz', default_value='2.0'),
        DeclareLaunchArgument('enable_cone_observer', default_value='true'),
        DeclareLaunchArgument('enable_road_observer', default_value='true'),
        DeclareLaunchArgument('cone_params_file', default_value=cone_params),
        DeclareLaunchArgument('enable_object_detection', default_value='true'),
        DeclareLaunchArgument('enable_perception_judge', default_value='true'),
        DeclareLaunchArgument('enable_lane', default_value='true'),
        Node(package='hanyang_autonomy', executable='autonomy',
             name='hanyang_autonomy', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
        Node(package="hanyang_autonomy", executable="object_detection",
             name="object_detection", output="screen",
             condition=IfCondition(LaunchConfiguration('enable_object_detection')),
             parameters=[LaunchConfiguration("params_file")]),
        Node(package='hanyang_autonomy', executable='perception_judge',
             name='perception_judge', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_perception_judge')),
             parameters=[LaunchConfiguration('params_file')]),
        Node(package='hanyang_autonomy', executable='lane',
             name='lane_node', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_lane')),
             parameters=[LaunchConfiguration('params_file'), {
                 'stage_aware_processing': ParameterValue(LaunchConfiguration('stage_aware_processing'), value_type=bool),
                 'publish_debug': ParameterValue(LaunchConfiguration('publish_debug'), value_type=bool),
                 'debug_rate_hz': ParameterValue(LaunchConfiguration('debug_rate_hz'), value_type=float)}]),
        Node(package='hanyang_autonomy', executable='cone_observer',
             name='cone_observer', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_cone_observer')),
             parameters=[LaunchConfiguration('cone_params_file')]),
        Node(package='hanyang_autonomy',executable='road_observer',name='road_observer',output='screen',
             condition=IfCondition(LaunchConfiguration('enable_road_observer')),
             parameters=[LaunchConfiguration('params_file'), {
                 'stage_aware_processing': ParameterValue(LaunchConfiguration('stage_aware_processing'), value_type=bool)}]),
    ])
