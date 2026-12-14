#pragma once
#include <opencv2/opencv.hpp>
#include "gesture_detection/Gesture.hpp"

class GestureDetectionStrategy {
public:
    virtual ~GestureDetectionStrategy() = default;

    virtual Gesture gestureDetection(const cv::Mat& frame, cv::Mat& output) = 0;
};
