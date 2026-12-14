#pragma once
#include <array>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include "gesture_detection/GestureDetectionStrategy.hpp"
#include "gesture_detection/HandDetector.hpp"
#include "gesture_detection/PointUtils.hpp"

class ConvexityDefectsDetection : public GestureDetectionStrategy {
public:
    ConvexityDefectsDetection() = delete;
    explicit ConvexityDefectsDetection(const rclcpp::Logger& logger,
                                       std::shared_ptr<HandDetector> handDetecotr_ptr)
        : logger_{logger},
          handDetecotr_ptr_(handDetecotr_ptr) {};

    Gesture gestureDetection(const cv::Mat& frame, cv::Mat& output) override;

private:
    const rclcpp::Logger logger_;
    std::shared_ptr<HandDetector> handDetecotr_ptr_;
    int fingers_num_ = 0;

    void drawDebugInfo(cv::Mat& frame,
                       const pointsVec& startPoints,
                       const pointsVec& farPoints,
                       const cv::Rect& boundingRect,
                       const cv::Point& palmCenter) const;

    std::pair<pointsVec, std::vector<int>> calculateConvexHull(const pointsVec& contour) const;
    std::vector<cv::Vec4i> calculateConvexityDefects(const pointsVec& contour,
                                                     const std::vector<int>& hullInts) const;

    std::pair<pointsVec, pointsVec> processDefects(const std::vector<cv::Vec4i>& defects,
                                                   const pointsVec& contour,
                                                   const cv::Rect& boundingRect,
                                                   const cv::Point& center) const;

    Gesture countFingers(const pointsVec& startPoints,
                         const pointsVec& farPoints,
                         const cv::Rect& boundingRect,
                         const cv::Point& palmCenter);
};