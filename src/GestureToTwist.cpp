#include "gesture_detection/GestureToTwist.hpp"

#include <chrono>
#include <string>

namespace gesture_to_twist {

geometry_msgs::msg::Twist toTwist(const Gesture gesture,
                                  const double linearSpeed,
                                  const double angularSpeed) {
    geometry_msgs::msg::Twist twist;  // all zeros = stop

    switch (gesture) {
        case Gesture::One:
            twist.linear.x = linearSpeed;
            break;
        case Gesture::Two:
            twist.angular.z = angularSpeed;
            break;
        case Gesture::Three:
            twist.angular.z = -angularSpeed;
            break;
        case Gesture::Four:
            twist.linear.x = -linearSpeed;
            break;
        case Gesture::No_gesture:
        case Gesture::Five:
            break;
    }
    return twist;
}

Gesture fromFingerCount(const uint8_t fingers) {
    if (fingers > static_cast<uint8_t>(Gesture::Five)) {
        return Gesture::No_gesture;
    }
    return static_cast<Gesture>(fingers);
}

}  // namespace gesture_to_twist

namespace {

rcl_interfaces::msg::ParameterDescriptor rangeDescriptor(const std::string& description,
                                                         double from,
                                                         double to,
                                                         bool readOnly = false) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = readOnly;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = from;
    range.to_value = to;
    range.step = 0.0;  // continuous
    descriptor.floating_point_range.push_back(range);
    return descriptor;
}

}  // namespace

GestureToTwist::GestureToTwist(const rclcpp::NodeOptions& options)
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

    gesture_timeout_ = rclcpp::Duration::from_seconds(timeout_s);
    last_gesture_time_ = now();

    publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    subscription_ = create_subscription<std_msgs::msg::UInt8>(
        "gesture_topic", 10, [this](const std_msgs::msg::UInt8& msg) { onGesture(msg); });

    param_callback_ = add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) { onParametersSet(parameters); });

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                               [this] { publishCommand(); });

    RCLCPP_INFO(get_logger(),
                "linear_speed=%.2f angular_speed=%.2f gesture_timeout=%.2fs publish_rate=%.1fHz",
                linear_speed_, angular_speed_, timeout_s, rate_hz);
}

void GestureToTwist::onGesture(const std_msgs::msg::UInt8& msg) {
    const auto gesture = gesture_to_twist::fromFingerCount(msg.data);
    if (gesture != last_gesture_) {
        RCLCPP_DEBUG(get_logger(), "Gesture changed: %u", static_cast<unsigned>(msg.data));
    }
    last_gesture_ = gesture;
    last_gesture_time_ = now();

    if (!active_) {
        active_ = true;
        RCLCPP_INFO(get_logger(), "Receiving gestures, driving");
    }
}

void GestureToTwist::publishCommand() {
    if (!active_) {
        return;
    }

    if (now() - last_gesture_time_ > gesture_timeout_) {
        active_ = false;
        last_gesture_ = Gesture::No_gesture;
        publisher_->publish(geometry_msgs::msg::Twist{});
        RCLCPP_WARN(get_logger(), "No gesture for %.2fs, stopping",
                    gesture_timeout_.seconds());
        return;
    }

    publisher_->publish(gesture_to_twist::toTwist(last_gesture_, linear_speed_, angular_speed_));
}

void GestureToTwist::onParametersSet(const std::vector<rclcpp::Parameter>& parameters) {
    for (const auto& param : parameters) {
        const auto& name = param.get_name();
        if (name == "linear_speed") {
            linear_speed_ = param.as_double();
        } else if (name == "angular_speed") {
            angular_speed_ = param.as_double();
        } else if (name == "gesture_timeout") {
            gesture_timeout_ = rclcpp::Duration::from_seconds(param.as_double());
        } else {
            continue;
        }
        RCLCPP_INFO(get_logger(), "Updated %s = %.2f", name.c_str(), param.as_double());
    }
}
