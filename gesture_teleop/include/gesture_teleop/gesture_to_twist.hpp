#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <gesture_interfaces/msg/gesture.hpp>

namespace gesture_teleop {

// Gesture -> motion mapping:
//   no hand, fist (0), open palm (5), invalid count   stop
//   1 finger                                          forward
//   2 fingers                                         rotate left  (counter-clockwise)
//   3 fingers                                         rotate right (clockwise)
//   4 fingers                                         backward
geometry_msgs::msg::Twist toTwist(const gesture_interfaces::msg::Gesture& gesture,
                                  double linear_speed,
                                  double angular_speed);

// True when the mapping above turns the gesture into a stop.
bool isStop(const gesture_interfaces::msg::Gesture& gesture);

}  // namespace gesture_teleop
