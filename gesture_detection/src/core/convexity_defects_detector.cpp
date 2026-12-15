#include "gesture_detection/core/convexity_defects_detector.hpp"

#include <opencv2/imgproc.hpp>
#include <string>
#include <utility>
#include <vector>
#include "gesture_detection/core/point_utils.hpp"

namespace gesture_detection::core {

namespace {

using point_utils::compressPointsByDistance;
using point_utils::findClosestOnX;
using point_utils::isFinger;
using point_utils::pointDistance;
using point_utils::reducePointsToMedians;
using point_utils::toGesture;

// Fractions of the hand's bounding box
constexpr double kFingerSizeScaling = 0.3;
constexpr double kNeighborDistanceScalingFar = 0.1;
constexpr double kNeighborDistanceScalingStart = 0.18;

void drawDebugInfo(cv::Mat& image,
                   const pointsVec& startPoints,
                   const pointsVec& farPoints,
                   const cv::Rect& boundingRect,
                   const cv::Point& palmCenter,
                   int fingers) {
    cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
    cv::rectangle(image, boundingRect.tl(), boundingRect.br(), cv::Scalar(255), 2, 8, 0);

    for (const auto& point : farPoints) {
        cv::circle(image, point, 4, cv::Scalar(0, 255, 0), -1);
    }
    for (const auto& point : startPoints) {
        cv::circle(image, point, 4, cv::Scalar(0, 0, 255), -1);
    }

    cv::circle(image, palmCenter, 10, cv::Scalar(255, 0, 0), -1);

    const auto text = "Fingers num: " + std::to_string(fingers);
    cv::putText(image, text, cv::Point(50, 50), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                cv::Scalar(0, 255, 0), 2);
}

std::pair<pointsVec, pointsVec> processDefects(const std::vector<cv::Vec4i>& defects,
                                               const pointsVec& contour,
                                               const cv::Rect& boundingRect,
                                               const cv::Point& center) {
    pointsVec startPoints;
    pointsVec farPoints;

    for (const auto& defect : defects) {
        if (contour[defect.val[0]].y < center.y) {
            startPoints.push_back(contour[defect.val[0]]);
        }

        const double distance = pointDistance(contour[defect.val[2]], center);
        if (distance < boundingRect.height * kFingerSizeScaling &&
            contour[defect.val[2]].y < center.y) {
            farPoints.push_back(contour[defect.val[2]]);
        }
    }

    reducePointsToMedians(startPoints, boundingRect.width * kNeighborDistanceScalingStart);
    reducePointsToMedians(farPoints, boundingRect.width * kNeighborDistanceScalingFar);
    compressPointsByDistance(startPoints, boundingRect.height * kNeighborDistanceScalingFar);

    return {startPoints, farPoints};
}

Gesture countFingers(const pointsVec& startPoints,
                     const pointsVec& farPoints,
                     const cv::Rect& boundingRect,
                     const cv::Point& palmCenter) {
    // Every fingertip is checked against its two nearest defect points
    if (farPoints.size() < 2) {
        return Gesture::No_gesture;
    }

    int fingers = 0;
    for (const auto& point : startPoints) {
        const closestPointsArr closest = findClosestOnX(farPoints, point);
        if (isFinger(point, closest[0], closest[1], palmCenter,
                     boundingRect.height * kFingerSizeScaling)) {
            ++fingers;
        }
    }
    return toGesture(fingers);
}

}  // namespace

DetectionResult ConvexityDefectsDetector::detect(const cv::Mat& frame) {
    DetectionResult result;
    if (frame.empty()) {
        return result;
    }

    result.debug_image = handDetector_->detectHand(frame);

    const auto& contour = handDetector_->getHandContour();
    if (contour.size() < 3) {
        return result;  // no hand in view
    }
    result.hand_detected = true;

    pointsVec hull;
    std::vector<int> hull_ints;
    cv::convexHull(contour, hull, true);
    cv::convexHull(contour, hull_ints, false);
    if (hull_ints.size() < 3) {
        return result;  // degenerate contour, defects need at least 3 hull points
    }

    std::vector<cv::Vec4i> defects;
    cv::convexityDefects(contour, hull_ints, defects);

    const cv::Rect bounding_rect = cv::boundingRect(hull);
    const cv::Point center((bounding_rect.tl().x + bounding_rect.br().x) / 2,
                           (bounding_rect.tl().y + bounding_rect.br().y) / 2);

    const auto [start_points, far_points] = processDefects(defects, contour, bounding_rect, center);
    result.gesture = countFingers(start_points, far_points, bounding_rect, center);
    drawDebugInfo(result.debug_image, start_points, far_points, bounding_rect, center,
                  static_cast<int>(result.gesture));

    return result;
}

}  // namespace gesture_detection::core
