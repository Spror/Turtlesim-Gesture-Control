#pragma once

#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include "gesture_detection/core/gesture_detector.hpp"
#include "gesture_detection/core/hand_landmark_model.hpp"
#include "gesture_detection/core/hand_region.hpp"
#include "gesture_detection/core/palm_detector.hpp"

namespace gesture_detection::core {

// Counts raised fingers from the hand joints found by neural networks.
// Follows the hand from frame to frame and searches the whole frame only when it is lost,
// so frames should come from one video, in order.
class LandmarkDetector : public GestureDetector {
public:
    // `model_directory` must hold palm_detection.onnx and hand_landmarks.onnx;
    // throws cv::Exception when they cannot be loaded.
    // `draw_debug_image` fills DetectionResult::debug_image, which costs time on every frame.
    explicit LandmarkDetector(const std::string& model_directory, bool draw_debug_image = false);

    DetectionResult detect(const cv::Mat& frame) override;

private:
    std::optional<HandLandmarks> findHand(const cv::Mat& frame);

    PalmDetector palm_detector_;
    HandLandmarkModel landmark_model_;
    std::optional<HandRegion> tracked_region_;  // where the next frame should show the hand
    bool draw_debug_image_;
};

}  // namespace gesture_detection::core
