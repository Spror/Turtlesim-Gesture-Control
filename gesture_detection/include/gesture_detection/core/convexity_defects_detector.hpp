#pragma once

#include <memory>
#include <utility>
#include "gesture_detection/core/gesture_detector.hpp"
#include "gesture_detection/core/hand_detector.hpp"

namespace gesture_detection::core {

// Counts raised fingers from the convexity defects of the hand contour.
// Stateless between frames.
class ConvexityDefectsDetector : public GestureDetector {
public:
    // The hand detector is shared so its colour bounds can be changed at runtime.
    // `draw_debug_image` fills DetectionResult::debug_image, which costs time on every frame.
    explicit ConvexityDefectsDetector(std::shared_ptr<const HandDetector> hand_detector,
                                      bool draw_debug_image = false)
        : hand_detector_(std::move(hand_detector)), draw_debug_image_(draw_debug_image) {}

    DetectionResult detect(const cv::Mat& frame) override;

private:
    std::shared_ptr<const HandDetector> hand_detector_;
    bool draw_debug_image_;
};

}  // namespace gesture_detection::core
