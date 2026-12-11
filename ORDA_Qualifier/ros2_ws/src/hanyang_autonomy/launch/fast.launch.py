"""Lap-time stack (docs/FAST.md): the drive.launch.py nodes with config/fast.yaml, except that the
main node runs fast_main (hanyang_autonomy.fast.fast_main, same node name, still the only command
publisher) and the lane node runs fast_lane. Object detection runs on ONNX + cv2.dnn (fast/onnx_detection.py,
executable fast_detection, node name object_detection): no ultralytics/torch/scipy/Pillow, which the scoring server
does not have. detector:=yolo starts the old ultralytics node instead (dev comparison only).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = FindPackageShare('hanyang_autonomy')
    params = LaunchConfiguration('params_file')
    stage = ParameterValue(LaunchConfiguration('stage_aware_processing'), value_type=bool)

    def detector_is(kind):
        return IfCondition(PythonExpression(["'", LaunchConfiguration('detection'), "'.lower() == 'true' and '",
                                             LaunchConfiguration('detector'), f"' == '{kind}'"]))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([share, 'config', 'fast.yaml'])),
        DeclareLaunchArgument('cone_params_file',
                              default_value=PathJoinSubstitution([share, 'config', 'cone_fast_observer.yaml'])),
        DeclareLaunchArgument('stage_aware_processing', default_value='true'),
        DeclareLaunchArgument('publish_debug', default_value='false'),
        DeclareLaunchArgument('detection', default_value='true'),
        DeclareLaunchArgument('detector', default_value='onnx'),
        # Main node (only command publisher) and lane node are the fast subclasses, as registered
        # executables (setup.py entry points), started by the launch system like the other nodes.
        Node(package='hanyang_autonomy', executable='fast_main', name='hanyang_autonomy', output='screen',
             parameters=[params]),
        Node(package='hanyang_autonomy', executable='fast_detection', name='object_detection',
             output='screen', parameters=[params], condition=detector_is('onnx')),
        Node(package='hanyang_autonomy', executable='object_detection', name='object_detection',
             output='screen', parameters=[params], condition=detector_is('yolo')),
        Node(package='hanyang_autonomy', executable='perception_judge', name='perception_judge',
             output='screen', parameters=[params]),
        # Lane node with the pedestrian lateral shift input (fast/fast_lane.py, subclass of lane_node).
        Node(package='hanyang_autonomy', executable='fast_lane', name='lane_node', output='screen',
             parameters=[params, {'stage_aware_processing': stage,
                                  'publish_debug': ParameterValue(LaunchConfiguration('publish_debug'), value_type=bool),
                                  'debug_rate_hz': 2.0}]),
        Node(package='hanyang_autonomy', executable='cone_observer', name='cone_observer', output='screen',
             parameters=[LaunchConfiguration('cone_params_file')]),
        Node(package='hanyang_autonomy', executable='road_observer', name='road_observer', output='screen',
             parameters=[params, {'stage_aware_processing': stage}]),
    ])
