#pragma once

#include <opencv2/core.hpp>
#include <vector>

namespace gesture_detection::core {

// Segments the hand as the largest skin-coloured blob, using YCrCb colour bounds.
class HandDetector {
public:
    HandDetector(const cv::Scalar& lower_bound, const cv::Scalar& upper_bound)
        : lower_bound_(lower_bound), upper_bound_(upper_bound) {}

    // Returns the hand mask (CV_8UC1) and stores the hand contour for getHandContour().
    cv::Mat detectHand(const cv::Mat& frame);
    const std::vector<cv::Point>& getHandContour() const { return handContour_; }

    void setLowerBound(const cv::Scalar& lower_bound);
    void setUpperBound(const cv::Scalar& upper_bound);

private:
    cv::Scalar lower_bound_;
    cv::Scalar upper_bound_;

    std::vector<cv::Point> handContour_;

    cv::Mat imageProcess(const cv::Mat& frame) const;
    cv::Mat extractHand(const cv::Mat& frame);
};

}  // namespace gesture_detection::core
