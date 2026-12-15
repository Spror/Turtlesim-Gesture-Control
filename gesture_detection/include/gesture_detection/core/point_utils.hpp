#pragma once
#include <array>
#include <opencv2/core.hpp>
#include <vector>
#include "gesture_detection/core/gesture.hpp"

namespace gesture_detection::core {

using Points = std::vector<cv::Point>;
using ClosestPoints = std::array<cv::Point, 2>;

// Pure geometry helpers used by ConvexityDefectsDetector.
// Kept as free functions so they can be unit-tested in isolation.
namespace point_utils {

double pointDistanceOnX(const cv::Point& a, const cv::Point& b);
double pointDistance(const cv::Point& a, const cv::Point& b);

// Arithmetic mean of the points. `group` must not be empty.
cv::Point calculateMean(const Points& group);

// The two points closest to `pivot` on the X axis, closest first.
// Returns two default (0, 0) points when fewer than 2 points are given.
ClosestPoints findClosestOnX(Points points, const cv::Point& pivot);

// Replaces each run of consecutive points closer than `max_distance` with their mean.
void reducePointsToMeans(Points& points, double max_distance);

// Drops every point closer than `max_distance` to an already kept point.
void compressPointsByDistance(Points& points, double max_distance);

// A fingertip must not lie below both neighbouring defect points
// and must be at least `min_distance` away from the palm centre.
bool isFinger(const cv::Point& tip,
              const cv::Point& defect_1,
              const cv::Point& defect_2,
              const cv::Point& palm_center,
              double min_distance);

// Maps a finger count to a Gesture; anything outside 1..5 is NoGesture.
Gesture toGesture(int fingers);

}  // namespace point_utils
}  // namespace gesture_detection::core
