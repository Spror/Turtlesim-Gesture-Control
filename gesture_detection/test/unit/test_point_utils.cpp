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

// ---------------------------------------------------------------- calculateMean

TEST(CalculateMean, SinglePointIsItself) {
    EXPECT_EQ(calculateMean({{5, 7}}), cv::Point(5, 7));
}

TEST(CalculateMean, ReturnsMeanOfPoints) {
    EXPECT_EQ(calculateMean({{0, 0}, {10, 20}}), cv::Point(5, 10));
    EXPECT_EQ(calculateMean({{0, 0}, {3, 3}, {6, 6}}), cv::Point(3, 3));
}

// ---------------------------------------------------------------- findClosestOnX

TEST(FindClosestOnX, ReturnsTwoClosestInOrder) {
    // Regression: partial_sort used to place only the first element,
    // so the second result was not the second-closest point.
    const Points points{{100, 0}, {12, 0}, {50, 0}, {9, 0}, {30, 0}};
    const auto closest = findClosestOnX(points, {10, 0});
    EXPECT_EQ(closest[0], cv::Point(9, 0));
    EXPECT_EQ(closest[1], cv::Point(12, 0));
}

TEST(FindClosestOnX, UsesOnlyXDistance) {
    const Points points{{10, 1000}, {40, 0}, {13, -500}};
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
    const ClosestPoints empty{};
    EXPECT_EQ(findClosestOnX({}, {0, 0}), empty);
    EXPECT_EQ(findClosestOnX({{5, 5}}, {0, 0}), empty);
}

TEST(FindClosestOnX, EqualDistancesAreHandled) {
    // Regression: a `<=` comparator broke strict weak ordering (undefined behaviour).
    const Points points(50, cv::Point(10, 0));
    const auto closest = findClosestOnX(points, {0, 0});
    EXPECT_EQ(closest[0], cv::Point(10, 0));
    EXPECT_EQ(closest[1], cv::Point(10, 0));
}

TEST(FindClosestOnX, DoesNotModifyInput) {
    const Points points{{3, 0}, {1, 0}, {2, 0}};
    const Points copy = points;
    findClosestOnX(points, {0, 0});
    EXPECT_EQ(points, copy);
}

// ---------------------------------------------------------------- reducePointsToMeans

TEST(ReducePointsToMeans, MergesConsecutiveNeighbours) {
    Points points{{0, 0}, {2, 0}, {100, 0}, {104, 0}, {300, 0}};
    reducePointsToMeans(points, 10.0);
    EXPECT_EQ(points, (Points{{1, 0}, {102, 0}, {300, 0}}));
}

TEST(ReducePointsToMeans, ChainsThroughLastPointOfGroup) {
    // Each point is compared with the previous one, so a chain of close points merges
    Points points{{0, 0}, {8, 0}, {16, 0}};
    reducePointsToMeans(points, 10.0);
    EXPECT_EQ(points, (Points{{8, 0}}));
}

TEST(ReducePointsToMeans, FarApartPointsStay) {
    Points points{{0, 0}, {50, 0}, {100, 0}};
    const Points expected = points;
    reducePointsToMeans(points, 10.0);
    EXPECT_EQ(points, expected);
}

TEST(ReducePointsToMeans, EmptyInputOrNonPositiveDistanceIsNoOp) {
    Points empty;
    reducePointsToMeans(empty, 10.0);
    EXPECT_TRUE(empty.empty());

    Points points{{0, 0}, {1, 0}};
    const Points expected = points;
    reducePointsToMeans(points, 0.0);
    EXPECT_EQ(points, expected);
    reducePointsToMeans(points, -5.0);
    EXPECT_EQ(points, expected);
}

// ---------------------------------------------------------------- compressPointsByDistance

TEST(CompressPointsByDistance, KeepsFirstOfCloseGroup) {
    Points points{{0, 0}, {3, 0}, {50, 0}, {0, 4}, {52, 1}};
    compressPointsByDistance(points, 10.0);
    EXPECT_EQ(points, (Points{{0, 0}, {50, 0}}));
}

TEST(CompressPointsByDistance, ComparesAgainstAllKeptPoints) {
    // Unlike reducePointsToMeans, non-consecutive duplicates are removed too
    Points points{{0, 0}, {100, 0}, {1, 1}};
    compressPointsByDistance(points, 10.0);
    EXPECT_EQ(points, (Points{{0, 0}, {100, 0}}));
}

TEST(CompressPointsByDistance, EmptyInput) {
    Points points;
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
    EXPECT_EQ(toGesture(0), Gesture::NoGesture);
    EXPECT_EQ(toGesture(6), Gesture::NoGesture);
    EXPECT_EQ(toGesture(-1), Gesture::NoGesture);
    EXPECT_EQ(toGesture(1000), Gesture::NoGesture);
}

TEST(ToGesture, EnumValuesMatchFingerCount) {
    // The node publishes static_cast<uint8_t>(gesture) as the finger count
    for (int n = 0; n <= 5; ++n) {
        EXPECT_EQ(static_cast<int>(toGesture(n)), n);
    }
}
