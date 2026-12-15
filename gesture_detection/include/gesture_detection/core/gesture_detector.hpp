#pragma once

#include <opencv2/core.hpp>
#include "gesture_detection/core/gesture.hpp"

namespace gesture_detection::core {

struct DetectionResult {
    Gesture gesture = Gesture::NoGesture;
    // A hand-sized skin blob was found. Tells "fist" (true, NoGesture)
    // apart from "nothing in view" (false, NoGesture).
    bool hand_detected = false;
    // Annotated image for debugging; empty when the detector was not asked to draw it
    // or the input frame was empty.
    cv::Mat debug_image;
};

// Strategy interface: one algorithm that turns a camera frame into a gesture.
class GestureDetector {
public:
    virtual ~GestureDetector() = default;

    virtual DetectionResult detect(const cv::Mat& frame) = 0;
};

}  // namespace gesture_detection::core
