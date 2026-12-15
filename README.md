# Turtlesim Gesture Control with ROS2 and OpenCV

## Project Overview

This project controls the **Turtlesim** simulation in **ROS2** with **hand gestures** captured by a camera. **OpenCV** counts the raised fingers in each frame, and the count is translated into `geometry_msgs/Twist` movement commands for the turtle, so no keyboard is needed.

### Key Features
- **Gesture Recognition with OpenCV:** MediaPipe neural networks, run by OpenCV's DNN module, find 21 hand joints, from which raised fingers are counted in real time. No calibration needed.
- **Lightweight alternative:** skin-colour segmentation in YCrCb plus convexity-defect analysis, selected with the `detector` parameter.
- **ROS2 Communication:** gestures are published as `gesture_interfaces/msg/Gesture` and converted to `geometry_msgs/Twist` on `/turtle1/cmd_vel`.
- **Safety watchdog:** if no gesture arrives for `gesture_timeout` seconds (detector crashed, camera lost), the turtle is stopped.
- **Gesture filtering:** a moving gesture must be seen in several consecutive frames before the turtle reacts; stop gestures act immediately.
- **Modular Design:** detection and teleoperation are separate packages, so the detector can drive any robot that accepts `Twist`.

### Technologies
- **C++17** and **ROS2** (tested on Jazzy)
- **OpenCV 4** for hand detection
- **Turtlesim** as the simulation environment

## Repository layout

The repository is a colcon workspace `src` folder with four packages:

```
├── gesture_interfaces/   messages: msg/Gesture.msg
├── gesture_detection/    camera -> Gesture (OpenCV + rclcpp)
│   ├── include/gesture_detection/core/   detection algorithms, OpenCV only, no ROS
│   ├── include/gesture_detection/        ROS node wrapper
│   ├── config/gesture_detection.yaml     default parameters
│   ├── models/                           neural networks (ONNX), their origin and licence
│   ├── scripts/camera_filter.py          interactive skin-colour calibration
│   └── test/{unit,integration}/
├── gesture_teleop/       Gesture -> Twist (rclcpp only, no OpenCV)
│   └── config/gesture_teleop.yaml
├── gesture_bringup/      launch files
└── .clang-format  .clang-tidy  .github/workflows/ci.yml
```

## Architecture

```
camera ──> gesture_detection ──(gesture: gesture_interfaces/Gesture)──> gesture_to_twist ──(/turtle1/cmd_vel: Twist)──> turtlesim
```

`gesture_detection` reads the camera on a separate thread (`core::FrameGrabber`), because a camera read blocks until the next frame is ready. Only the newest frame is kept: if detection is slower than the camera, older frames are dropped, so the turtle never reacts to a backlog of old gestures.

`gesture_interfaces/msg/Gesture`:

| Field           | Type              | Meaning                                         |
|-----------------|-------------------|-------------------------------------------------|
| `header`        | `std_msgs/Header` | stamp: when the frame was captured              |
| `hand_detected` | `bool`            | `false`: no hand in view                        |
| `fingers`       | `uint8`           | raised fingers `0..MAX_FINGERS` (0 + hand = fist) |

## Gesture mapping

| Hand                  | Command                        |
|-----------------------|--------------------------------|
| no hand               | stop                           |
| fist (0 fingers)      | stop                           |
| 1 finger              | forward (`linear_speed`)       |
| 2 fingers             | rotate left (`angular_speed`)  |
| 3 fingers             | rotate right                   |
| 4 fingers             | backward                       |
| open palm (5 fingers) | stop                           |

A thumb alone counts as a fist, because it often sticks out of one and a fist must stop the turtle.

## Detectors

The `detector` parameter selects how fingers are counted:

| | `landmarks` (default) | `convexity_defects` |
|---|---|---|
| Method | palm detection network, then hand joint network | shape of the largest skin-coloured area |
| Calibration | none | skin colour, see below |
| Hand orientation | any | fingers up |
| Face or other skin in view | ignored | may be taken for the hand |

On 220 photos of people in rooms ([HaGRID](https://github.com/hukenovs/hagrid)), `landmarks` counted the fingers correctly in about 80%. Small, distant hands caused most errors.

Limits of `landmarks`:

- **One hand is followed.** With several in view, any of them may be chosen, also one hanging at your side. Leave the others out with `region_of_interest`; the camera preview shows it as a green rectangle. For example, to use only the right half of the image:
  ```bash
  ros2 param set /gesture_detection region_of_interest "[0.5, 0.0, 0.5, 1.0]"
  ```
- **Spread the thumb for an open palm.** With the thumb against the palm it is 4 fingers: backward, not stop.
- **Very small, dark or blurred hands** are missed or miscounted.

Limits of `convexity_defects`:

- **Keep your face and other skin out of the searched area** with `region_of_interest`. A face larger than the hand is taken for the hand.
- **Hold the hand upright.** Tilted by about 45° or upside down, fingers are miscounted.
- **Skin-coloured backgrounds and changing light** disturb the segmentation; recalibrate when they change (see below).

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Run

Everything at once (turtlesim + both nodes):

```bash
ros2 launch gesture_bringup turtlesim_gesture_control.launch.py camera_index:=0
```

Launch arguments: `detector`, `camera_index`, `show_debug_windows`, `detection_params` (YAML file), `teleop_params` (YAML file).
`detector`, `camera_index` and `show_debug_windows` override the values from `detection_params` only when given.

Or the nodes one by one:

```bash
ros2 run turtlesim turtlesim_node
ros2 run gesture_detection gesture_detection --ros-args \
    --params-file $(ros2 pkg prefix gesture_detection)/share/gesture_detection/config/gesture_detection.yaml
ros2 run gesture_teleop gesture_to_twist --ros-args -r cmd_vel:=/turtle1/cmd_vel
```

### Calibrating skin colour

Only needed for `detector:=convexity_defects`.

```bash
pip install dearpygui
ros2 run gesture_detection camera_filter.py --camera-index 0
```

Move the sliders until only the hand stays visible, then put the values into
`lower_bound` / `upper_bound` of your detection parameter file, or set them live:

```bash
ros2 param set /gesture_detection lower_bound "[0, 133, 77]"
```

## Parameters

### `gesture_detection`

| Name                 | Type   | Node default      | `config/` value    | Description                               |
|----------------------|--------|-------------------|--------------------|-------------------------------------------|
| `detector`           | string | `landmarks`       | `landmarks`        | `landmarks` or `convexity_defects` (read-only) |
| `lower_bound`        | int[3] | `[0, 0, 0]`       | `[0, 135, 77]`     | Lower YCrCb skin bound, `convexity_defects` only (runtime-settable) |
| `upper_bound`        | int[3] | `[255, 255, 255]` | `[255, 173, 127]`  | Upper YCrCb skin bound, `convexity_defects` only (runtime-settable) |
| `region_of_interest` | double[4] | `[0.0, 0.0, 1.0, 1.0]` | same as default | Part of the frame searched for a hand: `[x, y, width, height]` as fractions of the frame (runtime-settable) |
| `camera_index`       | int    | `0`               | `0`                | OpenCV camera index                       |
| `show_debug_windows` | bool   | `true`            | `true`             | Show OpenCV preview windows               |

### `gesture_to_twist`

| Name                  | Type   | Default | Range     | Description                                                                         |
|-----------------------|--------|---------|-----------|-------------------------------------------------------------------------------------|
| `linear_speed`        | double | `2.0`   | 0 – 10    | Forward/backward speed [m/s]                                                        |
| `angular_speed`       | double | `1.5`   | 0 – 10    | Rotation speed [rad/s]                                                              |
| `gesture_timeout`     | double | `0.5`   | 0.05 – 10 | Stop when no gesture arrives for this long [s]                                      |
| `confirmation_frames` | int    | `3`     | 1 – 30    | Identical frames in a row needed to accept a moving gesture; `1` disables filtering |
| `publish_rate`        | double | `10.0`  | 1 – 100   | `cmd_vel` publish rate [Hz] (read-only)                                             |

## Development

```bash
colcon test && colcon test-result --verbose               # unit + integration tests, linters
clang-format -i $(git ls-files '*.cpp' '*.hpp')           # format
clang-tidy -p build/gesture_detection gesture_detection/src/core/*.cpp   # static analysis
```

The capture thread is also tested with ThreadSanitizer. ROS is left out, because its libraries are not built for it:

```bash
g++ -std=c++17 -g -O1 -fsanitize=thread -pthread -Igesture_detection/include \
    $(pkg-config --cflags opencv4) \
    gesture_detection/src/core/frame_grabber.cpp gesture_detection/test/unit/test_frame_grabber.cpp \
    -lgtest_main -lgtest -lopencv_core -o /tmp/test_frame_grabber_tsan
/tmp/test_frame_grabber_tsan
```
