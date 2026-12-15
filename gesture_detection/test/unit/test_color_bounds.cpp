#include <gtest/gtest.h>
#include <string>
#include "gesture_detection/core/color_bounds.hpp"

using gesture_detection::core::toColorBound;

TEST(ToColorBound, AcceptsThreeValuesInRange) {
    std::string error;
    const auto bound = toColorBound({0, 128, 255}, error);
    ASSERT_TRUE(bound.has_value());
    EXPECT_EQ(*bound, cv::Scalar(0, 128, 255));
    EXPECT_TRUE(error.empty());
}

TEST(ToColorBound, RejectsWrongSize) {
    std::string error;
    EXPECT_FALSE(toColorBound({1, 2}, error).has_value());
    EXPECT_EQ(error, "expected exactly 3 values, got 2");
    EXPECT_FALSE(toColorBound({1, 2, 3, 4}, error).has_value());
    EXPECT_EQ(error, "expected exactly 3 values, got 4");
    EXPECT_FALSE(toColorBound({}, error).has_value());
}

TEST(ToColorBound, RejectsOutOfRangeValues) {
    std::string error;
    EXPECT_FALSE(toColorBound({0, 0, 256}, error).has_value());
    EXPECT_EQ(error, "values must be in range [0, 255]");
    EXPECT_FALSE(toColorBound({-1, 0, 0}, error).has_value());
}
