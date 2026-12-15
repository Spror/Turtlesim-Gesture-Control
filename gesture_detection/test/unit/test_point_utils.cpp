#include <gtest/gtest.h>
#include "gesture_detection/core/point_utils.hpp"

using namespace gesture_detection::core;
using namespace gesture_detection::core::point_utils;

// ---------------------------------------------------------------- distances

TEST(PointDistance, OnXIgnoresY) {
    EXPECT_DOUBLE_EQ(pointDistanceOnX({1, 100}, {4, -50}), 3.0);
    EXPECT_DOUBLE_EQ(pointDistanceOnX({4, 0}, {1, 0}), 3.0);
    EXPECT_DOUBLE_EQ(pointDistanceOnX({7, 1}, {7, 9}), 0.0);
}

TEST(PointDistance, Euclidean) {
    EXPECT_DOUBLE_EQ(pointDistance({0, 0}, {3, 4}), 5.0);
    EXPECT_DOUBLE_EQ(pointDistance({3, 4}, {0, 0}), 5.0);
    EXPECT_DOUBLE_EQ(pointDistance({-2, -2}, {-2, -2}), 0.0);
}

// ---------------------------------------------------------------- calculateMedian (mean)

TEST(CalculateMedian, SinglePointIsItself) {
    EXPECT_EQ(calculateMedian({{5, 7}}), cv::Point(5, 7));
}

TEST(CalculateMedian, ReturnsMeanOfPoints) {
    EXPECT_EQ(calculateMedian({{0, 0}, {10, 20}}), cv::Point(5, 10));
    EXPECT_EQ(calculateMedian({{0, 0}, {3, 3}, {6, 6}}), cv::Point(3, 3));
}

// ---------------------------------------------------------------- findClosestOnX

TEST(FindClosestOnX, ReturnsTwoClosestInOrder) {
    // Regression: partial_sort used to place only the first element,
    // so the second result was not the second-closest point.
    const pointsVec points{{100, 0}, {12, 0}, {50, 0}, {9, 0}, {30, 0}};
    const auto closest = findClosestOnX(points, {10, 0});
    EXPECT_EQ(closest[0], cv::Point(9, 0));
    EXPECT_EQ(closest[1], cv::Point(12, 0));
}

TEST(FindClosestOnX, UsesOnlyXDistance) {
    const pointsVec points{{10, 1000}, {40, 0}, {13, -500}};
    const auto closest = findClosestOnX(points, {11, 0});
    EXPECT_EQ(closest[0], cv::Point(10, 1000));
    EXPECT_EQ(closest[1], cv::Point(13, -500));
}

TEST(FindClosestOnX, WorksWithExactlyTwoPoints) {
    // Regression: two points used to return default (0, 0) points.
    const auto closest = findClosestOnX({{50, 5}, {20, 6}}, {25, 0});
    EXPECT_EQ(closest[0], cv::Point(20, 6));
    EXPECT_EQ(closest[1], cv::Point(50, 5));
}

TEST(FindClosestOnX, FewerThanTwoPointsReturnsDefaults) {
    const closestPointsArr empty{};
    EXPECT_EQ(findClosestOnX({}, {0, 0}), empty);
    EXPECT_EQ(findClosestOnX({{5, 5}}, {0, 0}), empty);
}

TEST(FindClosestOnX, EqualDistancesAreHandled) {
    // Regression: a `<=` comparator broke strict weak ordering (undefined behaviour).
    const pointsVec points(50, cv::Point(10, 0));
    const auto closest = findClosestOnX(points, {0, 0});
    EXPECT_EQ(closest[0], cv::Point(10, 0));
    EXPECT_EQ(closest[1], cv::Point(10, 0));
}

TEST(FindClosestOnX, DoesNotModifyInput) {
    const pointsVec points{{3, 0}, {1, 0}, {2, 0}};
    const pointsVec copy = points;
    findClosestOnX(points, {0, 0});
    EXPECT_EQ(points, copy);
}

// ---------------------------------------------------------------- reducePointsToMedians

TEST(ReducePointsToMedians, MergesConsecutiveNeighbours) {
    pointsVec points{{0, 0}, {2, 0}, {100, 0}, {104, 0}, {300, 0}};
    reducePointsToMedians(points, 10.0);
    EXPECT_EQ(points, (pointsVec{{1, 0}, {102, 0}, {300, 0}}));
}

TEST(ReducePointsToMedians, ChainsThroughLastPointOfGroup) {
    // Each point is compared with the previous one, so a chain of close points merges
    pointsVec points{{0, 0}, {8, 0}, {16, 0}};
    reducePointsToMedians(points, 10.0);
    EXPECT_EQ(points, (pointsVec{{8, 0}}));
}

TEST(ReducePointsToMedians, FarApartPointsStay) {
    pointsVec points{{0, 0}, {50, 0}, {100, 0}};
    const pointsVec expected = points;
    reducePointsToMedians(points, 10.0);
    EXPECT_EQ(points, expected);
}

TEST(ReducePointsToMedians, EmptyInputOrNonPositiveDistanceIsNoOp) {
    pointsVec empty;
    reducePointsToMedians(empty, 10.0);
    EXPECT_TRUE(empty.empty());

    pointsVec points{{0, 0}, {1, 0}};
    const pointsVec expected = points;
    reducePointsToMedians(points, 0.0);
    EXPECT_EQ(points, expected);
    reducePointsToMedians(points, -5.0);
    EXPECT_EQ(points, expected);
}

// ---------------------------------------------------------------- compressPointsByDistance

TEST(CompressPointsByDistance, KeepsFirstOfCloseGroup) {
    pointsVec points{{0, 0}, {3, 0}, {50, 0}, {0, 4}, {52, 1}};
    compressPointsByDistance(points, 10.0);
    EXPECT_EQ(points, (pointsVec{{0, 0}, {50, 0}}));
}

TEST(CompressPointsByDistance, ComparesAgainstAllKeptPoints) {
    // Unlike reducePointsToMedians, non-consecutive duplicates are removed too
    pointsVec points{{0, 0}, {100, 0}, {1, 1}};
    compressPointsByDistance(points, 10.0);
    EXPECT_EQ(points, (pointsVec{{0, 0}, {100, 0}}));
}

TEST(CompressPointsByDistance, EmptyInput) {
    pointsVec points;
    compressPointsByDistance(points, 10.0);
    EXPECT_TRUE(points.empty());
}

// ---------------------------------------------------------------- isFinger

TEST(IsFinger, TipAboveDefectsAndFarFromPalm) {
    // Image coordinates: smaller y is higher
    EXPECT_TRUE(isFinger({100, 50}, {80, 150}, {120, 150}, {100, 300}, 100.0));
}

TEST(IsFinger, TipBelowBothDefectsIsRejected) {
    EXPECT_FALSE(isFinger({100, 200}, {80, 150}, {120, 150}, {100, 600}, 100.0));
}

TEST(IsFinger, TipBelowOnlyOneDefectIsAccepted) {
    EXPECT_TRUE(isFinger({100, 120}, {80, 100}, {120, 150}, {100, 300}, 100.0));
}

TEST(IsFinger, TipTooCloseToPalmIsRejected) {
    EXPECT_FALSE(isFinger({100, 250}, {80, 260}, {120, 260}, {100, 300}, 100.0));
}

TEST(IsFinger, DistanceExactlyAtMinimumIsAccepted) {
    EXPECT_TRUE(isFinger({100, 200}, {80, 260}, {120, 260}, {100, 300}, 100.0));
}

// ---------------------------------------------------------------- toGesture

TEST(ToGesture, MapsOneToFive) {
    EXPECT_EQ(toGesture(1), Gesture::One);
    EXPECT_EQ(toGesture(2), Gesture::Two);
    EXPECT_EQ(toGesture(3), Gesture::Three);
    EXPECT_EQ(toGesture(4), Gesture::Four);
    EXPECT_EQ(toGesture(5), Gesture::Five);
}

TEST(ToGesture, OutOfRangeIsNoGesture) {
    EXPECT_EQ(toGesture(0), Gesture::No_gesture);
    EXPECT_EQ(toGesture(6), Gesture::No_gesture);
    EXPECT_EQ(toGesture(-1), Gesture::No_gesture);
    EXPECT_EQ(toGesture(1000), Gesture::No_gesture);
}

TEST(ToGesture, EnumValuesMatchFingerCount) {
    // The node publishes static_cast<uint8_t>(gesture) as the finger count
    for (int n = 0; n <= 5; ++n) {
        EXPECT_EQ(static_cast<int>(toGesture(n)), n);
    }
}
