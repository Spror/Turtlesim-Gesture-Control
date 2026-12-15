#include <gtest/gtest.h>
#include "gesture_detection/core/color_bounds.hpp"

using gesture_detection::core::toColorBound;

TEST(ToColorBound, AcceptsThreeValuesInRange) {
    const auto [bound, error] = toColorBound({0, 128, 255});
    ASSERT_TRUE(bound.has_value());
    EXPECT_EQ(*bound, cv::Scalar(0, 128, 255));
    EXPECT_TRUE(error.empty());
}

TEST(ToColorBound, RejectsWrongSize) {
    const auto too_few = toColorBound({1, 2});
    EXPECT_FALSE(too_few.bound.has_value());
    EXPECT_EQ(too_few.error, "expected exactly 3 values, got 2");

    const auto too_many = toColorBound({1, 2, 3, 4});
    EXPECT_FALSE(too_many.bound.has_value());
    EXPECT_EQ(too_many.error, "expected exactly 3 values, got 4");

    EXPECT_FALSE(toColorBound({}).bound.has_value());
}

TEST(ToColorBound, RejectsOutOfRangeValues) {
    const auto too_large = toColorBound({0, 0, 256});
    EXPECT_FALSE(too_large.bound.has_value());
    EXPECT_EQ(too_large.error, "values must be in range [0, 255]");

    EXPECT_FALSE(toColorBound({-1, 0, 0}).bound.has_value());
}
