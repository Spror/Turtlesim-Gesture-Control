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
using point_utils::reducePointsToMeans;
using point_utils::toGesture;

// Fractions of the hand's bounding box
constexpr double kFingerSizeScaling = 0.3;
constexpr double kNeighborDistanceScalingFar = 0.1;
constexpr double kNeighborDistanceScalingStart = 0.18;

void drawDebugInfo(cv::Mat& image,
                   const Points& start_points,
                   const Points& far_points,
                   const cv::Rect& bounding_rect,
                   const cv::Point& palm_center,
                   int fingers) {
    cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
    cv::rectangle(image, bounding_rect.tl(), bounding_rect.br(), cv::Scalar(255), 2, 8, 0);

    for (const auto& point : far_points) {
        cv::circle(image, point, 4, cv::Scalar(0, 255, 0), -1);
    }
    for (const auto& point : start_points) {
        cv::circle(image, point, 4, cv::Scalar(0, 0, 255), -1);
    }

    cv::circle(image, palm_center, 10, cv::Scalar(255, 0, 0), -1);

    const auto text = "Fingers num: " + std::to_string(fingers);
    cv::putText(image, text, cv::Point(50, 50), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                cv::Scalar(0, 255, 0), 2);
}

std::pair<Points, Points> processDefects(const std::vector<cv::Vec4i>& defects,
                                         const Points& contour,
                                         const cv::Rect& bounding_rect,
                                         const cv::Point& center) {
    Points start_points;
    Points far_points;

    for (const auto& defect : defects) {
        if (contour[defect.val[0]].y < center.y) {
            start_points.push_back(contour[defect.val[0]]);
        }

        const double distance = pointDistance(contour[defect.val[2]], center);
        if (distance < bounding_rect.height * kFingerSizeScaling &&
            contour[defect.val[2]].y < center.y) {
            far_points.push_back(contour[defect.val[2]]);
        }
    }

    reducePointsToMeans(start_points, bounding_rect.width * kNeighborDistanceScalingStart);
    reducePointsToMeans(far_points, bounding_rect.width * kNeighborDistanceScalingFar);
    compressPointsByDistance(start_points, bounding_rect.height * kNeighborDistanceScalingFar);

    return {start_points, far_points};
}

Gesture countFingers(const Points& start_points,
                     const Points& far_points,
                     const cv::Rect& bounding_rect,
                     const cv::Point& palm_center) {
    // Every fingertip is checked against its two nearest defect points
    if (far_points.size() < 2) {
        return Gesture::NoGesture;
    }

    int fingers = 0;
    for (const auto& point : start_points) {
        const ClosestPoints closest = findClosestOnX(far_points, point);
        if (isFinger(point, closest[0], closest[1], palm_center,
                     bounding_rect.height * kFingerSizeScaling)) {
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

    const HandDetection hand = hand_detector_->detectHand(frame);
    if (draw_debug_image_) {
        result.debug_image = hand.mask;
    }

    const auto& contour = hand.contour;
    if (contour.size() < 3) {
        return result;  // no hand in view
    }
    result.hand_detected = true;

    std::vector<int> hull;  // indices into `contour`
    cv::convexHull(contour, hull, false);
    if (hull.size() < 3) {
        return result;  // degenerate contour, defects need at least 3 hull points
    }

    std::vector<cv::Vec4i> defects;
    cv::convexityDefects(contour, hull, defects);

    const cv::Rect bounding_rect = cv::boundingRect(contour);
    const cv::Point center((bounding_rect.tl().x + bounding_rect.br().x) / 2,
                           (bounding_rect.tl().y + bounding_rect.br().y) / 2);

    const auto [start_points, far_points] = processDefects(defects, contour, bounding_rect, center);
    result.gesture = countFingers(start_points, far_points, bounding_rect, center);
    if (draw_debug_image_) {
        drawDebugInfo(result.debug_image, start_points, far_points, bounding_rect, center,
                      static_cast<int>(result.gesture));
    }

    return result;
}

}  // namespace gesture_detection::core
