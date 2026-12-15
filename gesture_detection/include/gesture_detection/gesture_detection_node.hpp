#pragma once

#include <chrono>
#include <memory>
#include <vector>
#include <gesture_interfaces/msg/gesture.hpp>
#include <opencv2/core.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include "gesture_detection/core/frame_grabber.hpp"
#include "gesture_detection/core/frame_source.hpp"
#include "gesture_detection/core/gesture_detector.hpp"
#include "gesture_detection/core/hand_detector.hpp"

namespace gesture_detection {

// ROS wrapper around the core detection pipeline: a FrameGrabber reads the
// camera on its own thread, a timer picks up the newest frame and publishes
// gesture_interfaces/msg/Gesture on `gesture`.
class GestureDetectionNode : public rclcpp::Node {
public:
    // `frame_source` lets callers (e.g. tests) supply their own frames;
    // when null, the camera at the `camera_index` parameter is opened.
    explicit GestureDetectionNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                                  std::shared_ptr<core::FrameSource> frame_source = nullptr);

private:
    void processLatestFrame();
    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter>& parameters);

    bool show_debug_windows_;
    cv::Rect2d region_of_interest_;  // only this part of a frame is searched for a hand

    std::shared_ptr<core::HandDetector> hand_detector_;
    std::unique_ptr<core::GestureDetector> detector_;
    std::unique_ptr<core::FrameGrabber> frame_grabber_;
    std::chrono::steady_clock::time_point last_frame_time_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<gesture_interfaces::msg::Gesture>::SharedPtr publisher_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_;
};

}  // namespace gesture_detection
