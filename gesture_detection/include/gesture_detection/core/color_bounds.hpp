#pragma once

#include <cstdint>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

namespace gesture_detection::core {

// Either a bound, or the reason why there is none.
struct ColorBoundResult {
    std::optional<cv::Scalar> bound;
    std::string error;  // empty when `bound` is set
};

// Converts a [c0, c1, c2] integer array into a cv::Scalar.
// Fails unless there are exactly 3 values, all in range [0, 255].
ColorBoundResult toColorBound(const std::vector<int64_t>& values);

}  // namespace gesture_detection::core
