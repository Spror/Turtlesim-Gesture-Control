#include <gtest/gtest.h>
#include <limits>
#include "gesture_detection/core/region_of_interest.hpp"

using gesture_detection::core::toPixels;
using gesture_detection::core::toRegionOfInterest;

TEST(ToRegionOfInterest, AcceptsRegionsInsideTheFrame) {
    const auto [region, error] = toRegionOfInterest({0.5, 0.0, 0.5, 1.0});
    ASSERT_TRUE(region.has_value());
    EXPECT_EQ(*region, cv::Rect2d(0.5, 0.0, 0.5, 1.0));
    EXPECT_TRUE(error.empty());

    EXPECT_TRUE(toRegionOfInterest({0.0, 0.0, 1.0, 1.0}).region.has_value());
    EXPECT_TRUE(toRegionOfInterest({0.7, 0.9, 0.3, 0.1}).region.has_value());
}

TEST(ToRegionOfInterest, RejectsInvalidRegions) {
    EXPECT_EQ(toRegionOfInterest({0.0, 0.0, 1.0}).error, "expected exactly 4 values, got 3");
    EXPECT_EQ(toRegionOfInterest({-0.1, 0.0, 0.5, 0.5}).error, "values must be in range [0, 1]");
    EXPECT_EQ(toRegionOfInterest({0.0, 0.0, 1.5, 0.5}).error, "values must be in range [0, 1]");
    EXPECT_EQ(toRegionOfInterest({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.5, 0.5}).error,
              "values must be in range [0, 1]");
    EXPECT_EQ(toRegionOfInterest({0.0, 0.0, 0.0, 1.0}).error,
              "width and height must be greater than 0");
    EXPECT_EQ(toRegionOfInterest({0.6, 0.0, 0.5, 1.0}).error, "region must lie inside the frame");
    EXPECT_FALSE(toRegionOfInterest({0.6, 0.0, 0.5, 1.0}).region.has_value());
}

TEST(ToPixels, ScalesWithTheFrame) {
    const cv::Rect2d right_half(0.5, 0.0, 0.5, 1.0);
    EXPECT_EQ(toPixels(right_half, {640, 480}), cv::Rect(320, 0, 320, 480));
    EXPECT_EQ(toPixels(right_half, {320, 240}), cv::Rect(160, 0, 160, 240));
    EXPECT_EQ(toPixels({0.0, 0.0, 1.0, 1.0}, {641, 479}), cv::Rect(0, 0, 641, 479));
}

TEST(ToPixels, TinyRegionsStayInsideTheFrame) {
    EXPECT_EQ(toPixels({0.0, 0.0, 1e-6, 1e-6}, {640, 480}), cv::Rect(0, 0, 1, 1));
    EXPECT_EQ(toPixels({1.0 - 1e-6, 1.0 - 1e-6, 1e-6, 1e-6}, {640, 480}), cv::Rect(639, 479, 1, 1));
}
