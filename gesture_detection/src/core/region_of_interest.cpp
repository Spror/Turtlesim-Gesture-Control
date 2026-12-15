#include "gesture_detection/core/region_of_interest.hpp"

#include <algorithm>
#include <cmath>

namespace gesture_detection::core {

RegionOfInterestResult toRegionOfInterest(const std::vector<double>& values) {
    if (values.size() != 4) {
        return {std::nullopt, "expected exactly 4 values, got " + std::to_string(values.size())};
    }

    // Written so that NaN fails too
    const bool in_range = std::all_of(values.begin(), values.end(),
                                      [](const double v) { return v >= 0.0 && v <= 1.0; });
    if (!in_range) {
        return {std::nullopt, "values must be in range [0, 1]"};
    }

    const cv::Rect2d region(values[0], values[1], values[2], values[3]);
    if (region.width <= 0.0 || region.height <= 0.0) {
        return {std::nullopt, "width and height must be greater than 0"};
    }

    constexpr double kTolerance = 1e-9;  // sums such as 0.7 + 0.3 may round to just above 1
    if (region.x + region.width > 1.0 + kTolerance || region.y + region.height > 1.0 + kTolerance) {
        return {std::nullopt, "region must lie inside the frame"};
    }

    return {region, ""};
}

cv::Rect toPixels(const cv::Rect2d& region, const cv::Size& frame_size) {
    const auto scale = [](const double fraction, const int size) {
        return static_cast<int>(std::lround(fraction * size));
    };

    const int left = std::min(scale(region.x, frame_size.width), frame_size.width - 1);
    const int top = std::min(scale(region.y, frame_size.height), frame_size.height - 1);
    const int right =
        std::clamp(scale(region.x + region.width, frame_size.width), left + 1, frame_size.width);
    const int bottom =
        std::clamp(scale(region.y + region.height, frame_size.height), top + 1, frame_size.height);

    return {left, top, right - left, bottom - top};
}

}  // namespace gesture_detection::core
