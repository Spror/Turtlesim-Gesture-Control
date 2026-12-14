"""
Turtlesim + gesture detection + gesture-to-Twist bridge.

ros2 launch gesture_detection turtlesim_gesture_control.launch.py \
    camera_index:=0 show_debug_windows:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    camera_index = LaunchConfiguration('camera_index')
    show_debug_windows = LaunchConfiguration('show_debug_windows')
    linear_speed = LaunchConfiguration('linear_speed')
    angular_speed = LaunchConfiguration('angular_speed')

    return LaunchDescription([
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument('show_debug_windows', default_value='true'),
        DeclareLaunchArgument('linear_speed', default_value='2.0'),
        DeclareLaunchArgument('angular_speed', default_value='1.5'),

        Node(package='turtlesim', executable='turtlesim_node', name='turtlesim'),

        Node(
            package='gesture_detection',
            executable='gesture_detection',
            parameters=[{
                'camera_index': ParameterValue(camera_index, value_type=int),
                'show_debug_windows': ParameterValue(show_debug_windows, value_type=bool),
            }],
            output='screen',
        ),

        Node(
            package='gesture_detection',
            executable='gesture_to_twist',
            parameters=[{
                'linear_speed': ParameterValue(linear_speed, value_type=float),
                'angular_speed': ParameterValue(angular_speed, value_type=float),
            }],
            remappings=[('cmd_vel', '/turtle1/cmd_vel')],
            output='screen',
        ),
    ])
