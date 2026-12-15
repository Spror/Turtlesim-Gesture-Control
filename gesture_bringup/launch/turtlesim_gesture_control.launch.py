"""
Turtlesim + gesture detection + gesture-to-Twist bridge.

ros2 launch gesture_bringup turtlesim_gesture_control.launch.py \
    camera_index:=0 show_debug_windows:=true

Node parameters come from each package's config/*.yaml; pass your own file with
detection_params:=/path/to/file.yaml or teleop_params:=/path/to/file.yaml.
detector, camera_index and show_debug_windows override the file only when given explicitly.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def detection_parameters(context):
    """Return the parameter file, plus overrides for the arguments that were given."""
    overrides = {}
    for name, value_type in (
            ('detector', str), ('camera_index', int), ('show_debug_windows', bool)):
        argument = LaunchConfiguration(name)
        if argument.perform(context):
            overrides[name] = ParameterValue(argument, value_type=value_type)

    parameters = [LaunchConfiguration('detection_params')]
    if overrides:
        parameters.append(overrides)
    return parameters


def detection_node(context):
    return [Node(
        package='gesture_detection',
        executable='gesture_detection',
        parameters=detection_parameters(context),
        output='screen',
    )]


def generate_launch_description():
    teleop_params = LaunchConfiguration('teleop_params')

    return LaunchDescription([
        DeclareLaunchArgument(
            'detection_params',
            default_value=PathJoinSubstitution(
                [FindPackageShare('gesture_detection'), 'config', 'gesture_detection.yaml']),
            description='Parameter file for the gesture_detection node'),
        DeclareLaunchArgument(
            'teleop_params',
            default_value=PathJoinSubstitution(
                [FindPackageShare('gesture_teleop'), 'config', 'gesture_teleop.yaml']),
            description='Parameter file for the gesture_to_twist node'),
        DeclareLaunchArgument('detector', default_value='',
                              description='landmarks or convexity_defects; '
                                          'empty: use detection_params'),
        DeclareLaunchArgument('camera_index', default_value='',
                              description='OpenCV camera index; empty: use detection_params'),
        DeclareLaunchArgument('show_debug_windows', default_value='',
                              description='Show OpenCV preview windows (true/false); '
                                          'empty: use detection_params'),

        Node(package='turtlesim', executable='turtlesim_node', name='turtlesim'),

        OpaqueFunction(function=detection_node),

        Node(
            package='gesture_teleop',
            executable='gesture_to_twist',
            parameters=[teleop_params],
            remappings=[('cmd_vel', '/turtle1/cmd_vel')],
            output='screen',
        ),
    ])
