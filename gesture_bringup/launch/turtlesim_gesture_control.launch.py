"""
Turtlesim + gesture detection + gesture-to-Twist bridge.

ros2 launch gesture_bringup turtlesim_gesture_control.launch.py \
    camera_index:=0 show_debug_windows:=true

Node parameters come from each package's config/*.yaml; pass your own file with
detection_params:=/path/to/file.yaml or teleop_params:=/path/to/file.yaml.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    detection_params = LaunchConfiguration('detection_params')
    teleop_params = LaunchConfiguration('teleop_params')
    camera_index = LaunchConfiguration('camera_index')
    show_debug_windows = LaunchConfiguration('show_debug_windows')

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
        DeclareLaunchArgument('camera_index', default_value='0',
                              description='OpenCV camera index'),
        DeclareLaunchArgument('show_debug_windows', default_value='true',
                              description='Show OpenCV preview windows'),

        Node(package='turtlesim', executable='turtlesim_node', name='turtlesim'),

        Node(
            package='gesture_detection',
            executable='gesture_detection',
            parameters=[
                detection_params,
                {
                    'camera_index': ParameterValue(camera_index, value_type=int),
                    'show_debug_windows': ParameterValue(show_debug_windows, value_type=bool),
                },
            ],
            output='screen',
        ),

        Node(
            package='gesture_teleop',
            executable='gesture_to_twist',
            parameters=[teleop_params],
            remappings=[('cmd_vel', '/turtle1/cmd_vel')],
            output='screen',
        ),
    ])
