#include "gesture_detection/core/color_bounds.hpp"

#include <algorithm>

namespace gesture_detection::core {

std::optional<cv::Scalar> toColorBound(const std::vector<int64_t>& values, std::string& error) {
    if (values.size() != 3) {
        error = "expected exactly 3 values, got " + std::to_string(values.size());
        return std::nullopt;
    }

    const bool in_range = std::all_of(begin(values), end(values),
                                      [](const int64_t x) { return x >= 0 && x <= 255; });
    if (!in_range) {
        error = "values must be in range [0, 255]";
        return std::nullopt;
    }

    return cv::Scalar(static_cast<double>(values[0]), static_cast<double>(values[1]),
                      static_cast<double>(values[2]));
}

}  // namespace gesture_detection::core
