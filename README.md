# Turtlesim Gesture Control with ROS2 and OpenCV

## Project Overview

This project controls the **Turtlesim** simulation in **ROS2** with **hand gestures** captured by a camera. **OpenCV** counts the raised fingers in each frame, and the count is translated into `geometry_msgs/Twist` movement commands for the turtle, so no keyboard is needed.

### Key Features
- **Gesture Recognition with OpenCV:** skin-colour segmentation in YCrCb plus convex-hull / convexity-defect analysis to count raised fingers in real time.
- **ROS2 Communication:** the finger count is published on `gesture_topic` (`std_msgs/UInt8`) and converted to `geometry_msgs/Twist` on `/turtle1/cmd_vel`.
- **Safety watchdog:** if no gesture arrives for `gesture_timeout` seconds (detector crashed, camera lost), the turtle is stopped.
- **Modular Design:** gesture recognition and command conversion are separate nodes, so the detector can drive any robot that accepts `Twist`.

### Technologies
- **C++17** and **ROS2** (tested on Jazzy)
- **OpenCV 4** for hand detection
- **Turtlesim** as the simulation environment

## Architecture

```
camera ──> gesture_detection ──(gesture_topic: UInt8)──> gesture_to_twist ──(/turtle1/cmd_vel: Twist)──> turtlesim
```

## Gesture mapping

| Fingers | Gesture              | Command                     |
|---------|----------------------|-----------------------------|
| 0       | no hand / fist       | stop                        |
| 1       | one finger           | forward (`linear_speed`)    |
| 2       | two fingers          | rotate left (`angular_speed`) |
| 3       | three fingers        | rotate right                |
| 4       | four fingers         | backward                    |
| 5       | open palm            | stop                        |

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select gesture_detection
source install/setup.bash
```

## Run

Everything at once (turtlesim + both nodes):

```bash
ros2 launch gesture_detection turtlesim_gesture_control.launch.py camera_index:=0
```

Launch arguments: `camera_index`, `show_debug_windows`, `linear_speed`, `angular_speed`.

Or the nodes one by one:

```bash
ros2 run turtlesim turtlesim_node
ros2 run gesture_detection gesture_detection --ros-args -p camera_index:=0
ros2 run gesture_detection gesture_to_twist --ros-args -r cmd_vel:=/turtle1/cmd_vel
```

## Parameters

### `gesture_detection`

| Name                 | Type      | Default           | Description                               |
|----------------------|-----------|-------------------|-------------------------------------------|
| `lower_bound`        | int[3]    | `[0, 0, 0]`       | Lower YCrCb skin bound (runtime-settable) |
| `upper_bound`        | int[3]    | `[255, 255, 255]` | Upper YCrCb skin bound (runtime-settable) |
| `camera_index`       | int       | `0`               | OpenCV camera index                       |
| `show_debug_windows` | bool      | `true`            | Show OpenCV preview windows               |

Use `scripts/Camera_Filter.py` to find skin bounds for your camera and lighting.

### `gesture_to_twist`

| Name              | Type   | Default | Range       | Description                                 |
|-------------------|--------|---------|-------------|---------------------------------------------|
| `linear_speed`    | double | `2.0`   | 0 – 10      | Forward/backward speed [m/s]                |
| `angular_speed`   | double | `1.5`   | 0 – 10      | Rotation speed [rad/s]                      |
| `gesture_timeout` | double | `0.5`   | 0.05 – 10   | Stop when no gesture arrives for this long [s] |
| `publish_rate`    | double | `10.0`  | 1 – 100     | `cmd_vel` publish rate [Hz] (read-only)     |

## Tests

```bash
colcon test --packages-select gesture_detection
colcon test-result --verbose
```
