#include "gesture_detection/core/hand_detector.hpp"

#include <cstddef>
#include <opencv2/imgproc.hpp>
#include <utility>

namespace gesture_detection::core {

namespace {

// Smaller blobs are noise or background, not a hand. Fraction of the frame area, so it
// does not depend on the camera resolution (1% of 640x480 is about 55x55 px).
constexpr double kMinHandAreaFraction = 0.01;

HandDetection extractLargestBlob(const cv::Mat& skin_mask) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(skin_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    int largest_index = -1;
    double max_area = kMinHandAreaFraction * static_cast<double>(skin_mask.total());
    for (std::size_t i = 0; i < contours.size(); ++i) {
        const double area = cv::contourArea(contours[i]);
        if (area >= max_area) {
            max_area = area;
            largest_index = static_cast<int>(i);
        }
    }

    HandDetection detection;
    detection.mask = cv::Mat::zeros(skin_mask.size(), CV_8UC1);
    if (largest_index != -1) {
        cv::drawContours(detection.mask, contours, largest_index, cv::Scalar(255), cv::FILLED);
        // Keep the holes that the filled contour covers
        cv::bitwise_and(detection.mask, skin_mask, detection.mask);
        detection.contour = std::move(contours[static_cast<std::size_t>(largest_index)]);
    }
    return detection;
}

}  // namespace

HandDetector::HandDetector(const cv::Scalar& lower_bound, const cv::Scalar& upper_bound)
    : lower_bound_(lower_bound),
      upper_bound_(upper_bound),
      kernel_(cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5))) {}

void HandDetector::setLowerBound(const cv::Scalar& lower_bound) {
    lower_bound_ = lower_bound;
}

void HandDetector::setUpperBound(const cv::Scalar& upper_bound) {
    upper_bound_ = upper_bound;
}

HandDetection HandDetector::detectHand(const cv::Mat& frame) const {
    return extractLargestBlob(segmentSkin(frame));
}

cv::Mat HandDetector::segmentSkin(const cv::Mat& frame) const {
    cv::Mat ycrcb;
    cv::cvtColor(frame, ycrcb, cv::COLOR_BGR2YCrCb);

    cv::Mat skin_mask;
    cv::inRange(ycrcb, lower_bound_, upper_bound_, skin_mask);

    cv::erode(skin_mask, skin_mask, kernel_, cv::Point(-1, -1), 1);
    cv::dilate(skin_mask, skin_mask, kernel_, cv::Point(-1, -1), 2);

    return skin_mask;
}

}  // namespace gesture_detection::core
