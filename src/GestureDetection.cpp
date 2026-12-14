#include "gesture_detection/GestureDetection.hpp"
#include <algorithm>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

std::optional<cv::Scalar> toColorBound(const std::vector<int64_t>& values, std::string& error) {
    if (values.size() != 3) {
        error = "expected exactly 3 values, got " + std::to_string(values.size());
        return std::nullopt;
    }

    const bool in_range = std::all_of(begin(values), end(values),
                                      [](const int64_t x) { return x >= 0 && x <= 255; });
    if (!in_range) {
        error = "values must be in range [0, 255]";
        return std::nullopt;
    }

    return cv::Scalar(static_cast<double>(values[0]), static_cast<double>(values[1]),
                      static_cast<double>(values[2]));
}

GestureDetection::GestureDetection(const rclcpp::NodeOptions& options,
                                   std::shared_ptr<CameraControl> camera)
    : Node("gesture_detection", options), finger_count_(0) {
    this->declare_parameter<std::vector<int64_t>>("lower_bound", {0, 0, 0});
    this->declare_parameter<std::vector<int64_t>>("upper_bound", {255, 255, 255});
    this->declare_parameter<int64_t>("camera_index", 0);
    this->declare_parameter<bool>("show_debug_windows", true);
    show_debug_windows_ = this->get_parameter("show_debug_windows").as_bool();

    std::string error;
    auto lower = toColorBound(this->get_parameter("lower_bound").as_integer_array(), error);
    if (!lower) {
        throw std::invalid_argument("Invalid 'lower_bound' parameter: " + error);
    }
    auto upper = toColorBound(this->get_parameter("upper_bound").as_integer_array(), error);
    if (!upper) {
        throw std::invalid_argument("Invalid 'upper_bound' parameter: " + error);
    }
    lower_bound_ = *lower;
    upper_bound_ = *upper;

    camera_p_ = camera ? std::move(camera)
                       : std::make_shared<CameraControl>(
                             static_cast<int>(this->get_parameter("camera_index").as_int()));
    if (!camera_p_->isOpened()) {
        throw std::runtime_error("Camera opening failure");
    }

    publisher_ = this->create_publisher<std_msgs::msg::UInt8>("gesture_topic", 10);
    hand_detector_p_ = std::make_shared<HandDetector>(lower_bound_, upper_bound_);
    strategy_detection_p_ =
        std::make_shared<ConvexityDefectsDetection>(this->get_logger(), hand_detector_p_);

    param_callback_ = this->add_on_set_parameters_callback(
        std::bind(&GestureDetection::parametersCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Initial lower_bound: [%f, %f, %f]", lower_bound_[0],
                lower_bound_[1], lower_bound_[2]);
    RCLCPP_INFO(this->get_logger(), "Initial upper_bound: [%f, %f, %f]", upper_bound_[0],
                upper_bound_[1], upper_bound_[2]);

    timer_ = create_wall_timer(20ms, std::bind(&GestureDetection::publishGesture, this));
}

void GestureDetection::publishGesture() {
    auto frame = camera_p_->captureFrame();
    if (frame.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Frame is empty, skipping");
        return;
    }

    cv::Mat hand;
    auto current_gesture = strategy_detection_p_->gestureDetection(frame, hand);

    auto message = std_msgs::msg::UInt8();
    finger_count_ = static_cast<uint8_t>(current_gesture);
    message.data = finger_count_;
    RCLCPP_INFO(this->get_logger(), "Publishing: %d", message.data);
    publisher_->publish(message);

    if (show_debug_windows_) {
        cv::imshow("Camera view", frame);
        if (!hand.empty()) {
            cv::imshow("Processed view", hand);
        }
        cv::waitKey(1);
    }
}

rcl_interfaces::msg::SetParametersResult GestureDetection::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    // Validate everything first so a rejected batch leaves the node unchanged.
    std::optional<cv::Scalar> new_lower;
    std::optional<cv::Scalar> new_upper;

    for (const auto& param : parameters) {
        const auto& name = param.get_name();
        if (name != "lower_bound" && name != "upper_bound") {
            continue;  // not ours (e.g. use_sim_time) - let rclcpp handle it
        }
        if (param.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
            result.successful = false;
            result.reason = "'" + name + "' must be an integer array";
            return result;
        }

        std::string error;
        auto bound = toColorBound(param.as_integer_array(), error);
        if (!bound) {
            result.successful = false;
            result.reason = "Invalid '" + name + "': " + error;
            return result;
        }
        (name == "lower_bound" ? new_lower : new_upper) = bound;
    }

    if (new_lower) {
        lower_bound_ = *new_lower;
        hand_detector_p_->setLowerBound(lower_bound_);
        RCLCPP_INFO(this->get_logger(), "Updated lower_bound [%f, %f, %f]", lower_bound_[0],
                    lower_bound_[1], lower_bound_[2]);
    }
    if (new_upper) {
        upper_bound_ = *new_upper;
        hand_detector_p_->setUpperBound(upper_bound_);
        RCLCPP_INFO(this->get_logger(), "Updated upper_bound [%f, %f, %f]", upper_bound_[0],
                    upper_bound_[1], upper_bound_[2]);
    }

    return result;
}
