#pragma once

#include <memory>
#include <utility>
#include "gesture_detection/core/gesture_detector.hpp"
#include "gesture_detection/core/hand_detector.hpp"

namespace gesture_detection::core {

// Counts raised fingers from the convexity defects of the hand contour.
// Stateless between frames apart from the shared HandDetector.
class ConvexityDefectsDetector : public GestureDetector {
public:
    explicit ConvexityDefectsDetector(std::shared_ptr<HandDetector> handDetector)
        : handDetector_(std::move(handDetector)) {}

    DetectionResult detect(const cv::Mat& frame) override;

private:
    std::shared_ptr<HandDetector> handDetector_;
};

}  // namespace gesture_detection::core
