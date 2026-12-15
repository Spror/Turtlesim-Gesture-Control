#pragma once

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <optional>
#include <string>
#include <vector>
#include "gesture_detection/core/hand_region.hpp"

namespace gesture_detection::core {

// Finds a palm anywhere in an image with the MediaPipe palm detection network.
class PalmDetector {
public:
    // Throws cv::Exception when the model cannot be loaded.
    explicit PalmDetector(const std::string& model_path);

    // The most certain palm in a non-empty BGR image, if there is any.
    std::optional<PalmDetection> detect(const cv::Mat& image);

private:
    cv::dnn::Net net_;
    std::vector<cv::Point2f> anchors_;  // fractions of the network input size
};

}  // namespace gesture_detection::core
