#pragma once

#include <opencv2/core.hpp>
#include <vector>

namespace gesture_detection::core {

struct HandDetection {
    cv::Mat mask;                    // CV_8UC1, same size as the frame; all zeros without a hand
    std::vector<cv::Point> contour;  // empty without a hand
};

// Segments the hand as the largest skin-coloured blob, using YCrCb colour bounds.
// Blobs covering less than 1% of the frame are ignored.
class HandDetector {
public:
    HandDetector(const cv::Scalar& lower_bound, const cv::Scalar& upper_bound);

    HandDetection detectHand(const cv::Mat& frame) const;

    void setLowerBound(const cv::Scalar& lower_bound);
    void setUpperBound(const cv::Scalar& upper_bound);

private:
    cv::Mat segmentSkin(const cv::Mat& frame) const;

    cv::Scalar lower_bound_;
    cv::Scalar upper_bound_;
    cv::Mat kernel_;  // for the noise-removing erode / dilate
};

}  // namespace gesture_detection::core
