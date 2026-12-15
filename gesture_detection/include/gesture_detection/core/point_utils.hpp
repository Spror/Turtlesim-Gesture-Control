#pragma once
#include <array>
#include <opencv2/core.hpp>
#include <vector>
#include "gesture_detection/core/gesture.hpp"

namespace gesture_detection::core {

using pointsVec = std::vector<cv::Point>;
using closestPointsArr = std::array<cv::Point, 2>;

// Pure geometry helpers used by ConvexityDefectsDetector.
// Kept as free functions so they can be unit-tested in isolation.
namespace point_utils {

double pointDistanceOnX(const cv::Point& a, const cv::Point& b);
double pointDistance(const cv::Point& a, const cv::Point& b);

// Arithmetic mean of the points. `group` must not be empty.
cv::Point calculateMedian(const pointsVec& group);

// The two points closest to `pivot` on the X axis, closest first.
// Returns two default (0, 0) points when fewer than 2 points are given.
closestPointsArr findClosestOnX(pointsVec points, const cv::Point& pivot);

// Replaces each run of consecutive points closer than `maxDistance` with their mean.
void reducePointsToMedians(pointsVec& points, double maxDistance);

// Drops every point closer than `maxDistance` to an already kept point.
void compressPointsByDistance(pointsVec& points, double maxDistance);

// A fingertip must not lie below both neighbouring defect points
// and must be at least `minDistance` away from the palm centre.
bool isFinger(const cv::Point& tipPoint,
              const cv::Point& defPoint_1,
              const cv::Point& defPoint_2,
              const cv::Point& palmCenter,
              double minDistance);

// Maps a finger count to a Gesture; anything outside 1..5 is No_gesture.
Gesture toGesture(int fingersNum);

}  // namespace point_utils
}  // namespace gesture_detection::core
