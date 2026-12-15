#pragma once

#include <memory>
#include <vector>
#include <gesture_interfaces/msg/gesture.hpp>
#include <rclcpp/rclcpp.hpp>
#include "gesture_detection/core/camera_control.hpp"
#include "gesture_detection/core/gesture_detector.hpp"
#include "gesture_detection/core/hand_detector.hpp"

namespace gesture_detection {

// ROS wrapper around the core detection pipeline: reads camera frames on a timer and
// publishes gesture_interfaces/msg/Gesture on `gesture`.
class GestureDetectionNode : public rclcpp::Node {
public:
    // `camera` lets callers (e.g. tests) supply their own frame source;
    // when null, the camera at the `camera_index` parameter is opened.
    explicit GestureDetectionNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                                  std::shared_ptr<core::CameraControl> camera = nullptr);

private:
    void processFrame();
    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter>& parameters);

    bool show_debug_windows_;

    std::shared_ptr<core::CameraControl> camera_;
    std::shared_ptr<core::HandDetector> hand_detector_;
    std::unique_ptr<core::GestureDetector> detector_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<gesture_interfaces::msg::Gesture>::SharedPtr publisher_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_;
};

}  // namespace gesture_detection
