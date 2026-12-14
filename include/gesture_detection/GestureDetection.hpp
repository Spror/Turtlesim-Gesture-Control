#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>
#include "gesture_detection/CameraControl.hpp"
#include "gesture_detection/ConvexityDefectsDetection.hpp"

#include "std_msgs/msg/u_int8.hpp"

using namespace std::chrono_literals;

// Converts a [c0, c1, c2] integer array into a cv::Scalar.
// Returns std::nullopt (and fills `error`) when the size or any value is out of range [0, 255].
std::optional<cv::Scalar> toColorBound(const std::vector<int64_t>& values, std::string& error);

class GestureDetection : public rclcpp::Node {
public:
    // `camera` lets callers (e.g. tests) supply their own frame source;
    // when null, the camera at the `camera_index` parameter is opened.
    explicit GestureDetection(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                              std::shared_ptr<CameraControl> camera = nullptr);

private:
    uint8_t finger_count_;
    bool show_debug_windows_;
    void publishGesture();

    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter>& parameters);

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr publisher_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_;

    cv::Scalar lower_bound_;
    cv::Scalar upper_bound_;

    std::shared_ptr<CameraControl> camera_p_;
    std::shared_ptr<HandDetector> hand_detector_p_;
    std::shared_ptr<GestureDetectionStrategy> strategy_detection_p_;
};
