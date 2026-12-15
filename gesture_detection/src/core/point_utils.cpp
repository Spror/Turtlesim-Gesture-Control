#include "gesture_detection/core/point_utils.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace gesture_detection::core::point_utils {

double pointDistanceOnX(const cv::Point& a, const cv::Point& b) {
    return std::abs(a.x - b.x);
}

double pointDistance(const cv::Point& a, const cv::Point& b) {
    return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
}

cv::Point calculateMedian(const pointsVec& group) {
    cv::Point sum(0, 0);
    for (const auto& point : group) {
        sum += point;
    }

    return sum / static_cast<int>(group.size());
}

closestPointsArr findClosestOnX(pointsVec points, const cv::Point& pivot) {
    if (points.size() < 2) {
        return {};
    }

    // Place the two closest points (on X) at the front, in order
    std::partial_sort(begin(points), begin(points) + 2, end(points),
                      [&pivot](const auto& a, const auto& b) {
                          return pointDistanceOnX(pivot, a) < pointDistanceOnX(pivot, b);
                      });

    return {points[0], points[1]};
}

void reducePointsToMedians(pointsVec& points, const double maxDistance) {
    pointsVec median_points;

    if (points.empty() || maxDistance <= 0)
        return;

    pointsVec current_group;
    current_group.push_back(points[0]);

    for (size_t i = 1; i < points.size(); ++i) {
        if (pointDistance(current_group.back(), points[i]) > maxDistance) {
            median_points.push_back(calculateMedian(current_group));

            current_group.clear();
        }
        current_group.push_back(points[i]);
    }

    if (!current_group.empty()) {
        median_points.push_back(calculateMedian(current_group));
    }

    points = std::move(median_points);
}

void compressPointsByDistance(pointsVec& points, const double maxDistance) {
    auto is_close = [maxDistance](const auto& point_a, const auto& point_b) {
        return pointDistance(point_a, point_b) < maxDistance;
    };

    pointsVec compressedPoints;
    compressedPoints.reserve(points.size());

    for (const auto& point : points) {
        if (std::none_of(begin(compressedPoints), end(compressedPoints),
                         [&point, &is_close](const auto& existing_point) {
                             return is_close(point, existing_point);
                         })) {
            compressedPoints.push_back(point);
        }
    }

    points = std::move(compressedPoints);
}

bool isFinger(const cv::Point& tipPoint,
              const cv::Point& defPoint_1,
              const cv::Point& defPoint_2,
              const cv::Point& palmCenter,
              const double minDistance) {
    // Fingertip should not be under the two defects points
    auto diff_y_1 = tipPoint.y - defPoint_1.y;
    auto diff_y_2 = tipPoint.y - defPoint_2.y;
    if (diff_y_1 > 0 && diff_y_2 > 0) {
        return false;
    }

    // Distance from palm to fingertip should be greater than minDistance
    auto palmTip_distance = pointDistance(tipPoint, palmCenter);
    if (palmTip_distance < minDistance) {
        return false;
    }

    return true;
}

Gesture toGesture(const int fingersNum) {
    if (fingersNum < 1 || fingersNum > 5) {
        return Gesture::No_gesture;
    }
    return static_cast<Gesture>(fingersNum);
}

}  // namespace gesture_detection::core::point_utils
