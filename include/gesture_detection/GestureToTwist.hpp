#pragma once

#include <cstdint>
#include <vector>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include "gesture_detection/Gesture.hpp"

namespace gesture_to_twist {

// Gesture -> motion mapping:
//   No_gesture (no hand / fist)  stop
//   One                          forward
//   Two                          rotate left  (counter-clockwise)
//   Three                        rotate right (clockwise)
//   Four                         backward
//   Five (open palm)             stop
geometry_msgs::msg::Twist toTwist(Gesture gesture, double linearSpeed, double angularSpeed);

// Interprets a raw `gesture_topic` value; anything outside 0..5 is No_gesture.
Gesture fromFingerCount(uint8_t fingers);

}  // namespace gesture_to_twist

// Subscribes to `gesture_topic` (std_msgs/UInt8) and publishes geometry_msgs/Twist on
// `cmd_vel` at a fixed rate. Remap `cmd_vel` to `/turtle1/cmd_vel` to drive turtlesim.
//
// Safety: if no gesture arrives for `gesture_timeout` seconds, a single zero Twist is
// published and output stops until gestures arrive again, so a crashed detector or a
// lost camera never leaves the robot moving.
class GestureToTwist : public rclcpp::Node {
public:
    explicit GestureToTwist(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    void onGesture(const std_msgs::msg::UInt8& msg);
    void publishCommand();
    // Ranges are enforced by the parameter descriptors, so this only applies new values.
    void onParametersSet(const std::vector<rclcpp::Parameter>& parameters);

    double linear_speed_;
    double angular_speed_;
    rclcpp::Duration gesture_timeout_{0, 0};

    Gesture last_gesture_ = Gesture::No_gesture;
    rclcpp::Time last_gesture_time_;
    bool active_ = false;  // true while gestures keep arriving within the timeout

    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr subscription_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr param_callback_;
};
