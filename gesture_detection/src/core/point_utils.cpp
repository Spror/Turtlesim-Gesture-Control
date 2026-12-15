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

cv::Point calculateMean(const Points& group) {
    cv::Point sum(0, 0);
    for (const auto& point : group) {
        sum += point;
    }

    return sum / static_cast<int>(group.size());
}

ClosestPoints findClosestOnX(Points points, const cv::Point& pivot) {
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

void reducePointsToMeans(Points& points, const double max_distance) {
    Points mean_points;

    if (points.empty() || max_distance <= 0)
        return;

    Points current_group;
    current_group.push_back(points[0]);

    for (size_t i = 1; i < points.size(); ++i) {
        if (pointDistance(current_group.back(), points[i]) > max_distance) {
            mean_points.push_back(calculateMean(current_group));

            current_group.clear();
        }
        current_group.push_back(points[i]);
    }

    if (!current_group.empty()) {
        mean_points.push_back(calculateMean(current_group));
    }

    points = std::move(mean_points);
}

void compressPointsByDistance(Points& points, const double max_distance) {
    auto is_close = [max_distance](const auto& point_a, const auto& point_b) {
        return pointDistance(point_a, point_b) < max_distance;
    };

    Points compressed_points;
    compressed_points.reserve(points.size());

    for (const auto& point : points) {
        if (std::none_of(begin(compressed_points), end(compressed_points),
                         [&point, &is_close](const auto& existing_point) {
                             return is_close(point, existing_point);
                         })) {
            compressed_points.push_back(point);
        }
    }

    points = std::move(compressed_points);
}

bool isFinger(const cv::Point& tip,
              const cv::Point& defect_1,
              const cv::Point& defect_2,
              const cv::Point& palm_center,
              const double min_distance) {
    // Fingertip should not be under the two defects points
    auto diff_y_1 = tip.y - defect_1.y;
    auto diff_y_2 = tip.y - defect_2.y;
    if (diff_y_1 > 0 && diff_y_2 > 0) {
        return false;
    }

    // Distance from palm to fingertip should be greater than min_distance
    auto palm_tip_distance = pointDistance(tip, palm_center);
    if (palm_tip_distance < min_distance) {
        return false;
    }

    return true;
}

Gesture toGesture(const int fingers) {
    if (fingers < 1 || fingers > 5) {
        return Gesture::NoGesture;
    }
    return static_cast<Gesture>(fingers);
}

}  // namespace gesture_detection::core::point_utils
