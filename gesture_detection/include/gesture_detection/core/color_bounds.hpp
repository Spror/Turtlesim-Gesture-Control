#pragma once

#include <cstdint>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

namespace gesture_detection::core {

// Converts a [c0, c1, c2] integer array into a cv::Scalar.
// Returns std::nullopt (and fills `error`) when the size or any value is out of range [0, 255].
std::optional<cv::Scalar> toColorBound(const std::vector<int64_t>& values, std::string& error);

}  // namespace gesture_detection::core
