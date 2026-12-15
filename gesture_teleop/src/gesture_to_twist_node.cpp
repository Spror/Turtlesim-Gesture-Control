#include "gesture_teleop/gesture_to_twist_node.hpp"

#include <chrono>
#include <cstdint>
#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <string>
#include "gesture_teleop/gesture_to_twist.hpp"

namespace gesture_teleop {

namespace {

rcl_interfaces::msg::ParameterDescriptor rangeDescriptor(const std::string& description,
                                                         double from,
                                                         double to,
                                                         bool read_only = false) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = read_only;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = from;
    range.to_value = to;
    range.step = 0.0;  // continuous
    descriptor.floating_point_range.push_back(range);
    return descriptor;
}

rcl_interfaces::msg::ParameterDescriptor rangeDescriptor(const std::string& description,
                                                         int64_t from,
                                                         int64_t to) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    rcl_interfaces::msg::IntegerRange range;
    range.from_value = from;
    range.to_value = to;
    range.step = 1;
    descriptor.integer_range.push_back(range);
    return descriptor;
}

}  // namespace

GestureToTwistNode::GestureToTwistNode(const rclcpp::NodeOptions& options)
    : Node("gesture_to_twist", options) {
    // declare_parameter throws InvalidParameterValueException for out-of-range overrides
    linear_speed_ = declare_parameter<double>(
        "linear_speed", 2.0, rangeDescriptor("Forward/backward speed [m/s]", 0.0, 10.0));
    angular_speed_ = declare_parameter<double>(
        "angular_speed", 1.5, rangeDescriptor("Rotation speed [rad/s]", 0.0, 10.0));
    const double timeout_s = declare_parameter<double>(
        "gesture_timeout", 0.5,
        rangeDescriptor("Stop when no gesture arrives for this long [s]", 0.05, 10.0));
    const double rate_hz = declare_parameter<double>(
        "publish_rate", 10.0, rangeDescriptor("cmd_vel publish rate [Hz]", 1.0, 100.0, true));

    const auto confirmation_frames = declare_parameter<int64_t>(
        "confirmation_frames", 3,
        rangeDescriptor("Identical frames needed to accept a moving gesture; 1: no filtering",
                        int64_t{1}, int64_t{30}));

    gesture_timeout_ = std::chrono::duration<double>(timeout_s);
    filter_.setConfirmationFrames(static_cast<int>(confirmation_frames));

    publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    subscription_ = create_subscription<gesture_interfaces::msg::Gesture>(
        "gesture", 10,
        [this](const gesture_interfaces::msg::Gesture& msg) { onGesture(msg); });

    param_callback_ = add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) { onParametersSet(parameters); });

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                               [this] { publishCommand(); });

    RCLCPP_INFO(get_logger(),
                "linear_speed=%.2f angular_speed=%.2f gesture_timeout=%.2fs publish_rate=%.1fHz "
                "confirmation_frames=%d",
                linear_speed_, angular_speed_, timeout_s, rate_hz,
                static_cast<int>(confirmation_frames));
}

void GestureToTwistNode::onGesture(const gesture_interfaces::msg::Gesture& msg) {
    const auto gesture = filter_.update(msg);
    if (gesture.fingers != last_gesture_.fingers ||
        gesture.hand_detected != last_gesture_.hand_detected) {
        RCLCPP_DEBUG(get_logger(), "Gesture changed: fingers=%u hand=%d",
                     static_cast<unsigned>(gesture.fingers), gesture.hand_detected);
    }
    last_gesture_ = gesture;
    last_gesture_time_ = std::chrono::steady_clock::now();

    if (!active_) {
        active_ = true;
        RCLCPP_INFO(get_logger(), "Receiving gestures, driving");
    }
}

void GestureToTwistNode::publishCommand() {
    if (!active_) {
        return;
    }

    if (std::chrono::steady_clock::now() - last_gesture_time_ > gesture_timeout_) {
        active_ = false;
        filter_.reset();
        last_gesture_ = gesture_interfaces::msg::Gesture{};
        publisher_->publish(geometry_msgs::msg::Twist{});
        RCLCPP_WARN(get_logger(), "No gesture for %.2fs, stopping", gesture_timeout_.count());
        return;
    }

    publisher_->publish(toTwist(last_gesture_, linear_speed_, angular_speed_));
}

void GestureToTwistNode::onParametersSet(const std::vector<rclcpp::Parameter>& parameters) {
    for (const auto& param : parameters) {
        const auto& name = param.get_name();
        if (name == "linear_speed") {
            linear_speed_ = param.as_double();
        } else if (name == "angular_speed") {
            angular_speed_ = param.as_double();
        } else if (name == "gesture_timeout") {
            gesture_timeout_ = std::chrono::duration<double>(param.as_double());
        } else if (name == "confirmation_frames") {
            filter_.setConfirmationFrames(static_cast<int>(param.as_int()));
        } else {
            continue;
        }
        RCLCPP_INFO(get_logger(), "Updated %s = %s", name.c_str(), param.value_to_string().c_str());
    }
}

}  // namespace gesture_teleop
