#pragma once

#include <chrono>
#include <vector>
#include <geometry_msgs/msg/twist.hpp>
#include <gesture_interfaces/msg/gesture.hpp>
#include <rclcpp/rclcpp.hpp>
#include "gesture_teleop/gesture_filter.hpp"

namespace gesture_teleop {

// Subscribes to `gesture` (gesture_interfaces/msg/Gesture) and publishes
// geometry_msgs/Twist on `cmd_vel` at a fixed rate. Remap `cmd_vel` to
// `/turtle1/cmd_vel` to drive turtlesim.
//
// Moving gestures must be seen in `confirmation_frames` consecutive frames (GestureFilter).
//
// Safety: if no gesture arrives for `gesture_timeout` seconds, a single zero Twist is
// published and output stops until gestures arrive again, so a crashed detector or a
// lost camera never leaves the robot moving.
class GestureToTwistNode : public rclcpp::Node {
public:
    explicit GestureToTwistNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    void onGesture(const gesture_interfaces::msg::Gesture& msg);
    void publishCommand();
    // Ranges are enforced by the parameter descriptors, so this only applies new values.
    void onParametersSet(const std::vector<rclcpp::Parameter>& parameters);

    double linear_speed_;
    double angular_speed_;
    std::chrono::duration<double> gesture_timeout_{0.0};  // [s]

    GestureFilter filter_{1};  // `confirmation_frames` is applied in the constructor
    gesture_interfaces::msg::Gesture last_gesture_;  // as accepted by `filter_`
    // Steady clock, not ROS time: the watchdog must fire even if /clock is paused or missing.
    std::chrono::steady_clock::time_point last_gesture_time_;
    bool active_ = false;  // true while gestures keep arriving within the timeout

    rclcpp::Subscription<gesture_interfaces::msg::Gesture>::SharedPtr subscription_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr param_callback_;
};

}  // namespace gesture_teleop
