#pragma once

#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

namespace gesture_detection::core {

// Either a region, or the reason why there is none.
struct RegionOfInterestResult {
    std::optional<cv::Rect2d> region;  // fractions of the frame size
    std::string error;                 // empty when `region` is set
};

// Converts [x, y, width, height], given as fractions of the frame size, into a region.
// Fails unless the region is non-empty and lies inside the frame.
RegionOfInterestResult toRegionOfInterest(const std::vector<double>& values);

// The pixels `region` covers in a frame of `frame_size`: at least 1x1, never outside the frame.
// `region` must come from toRegionOfInterest and `frame_size` must not be empty.
cv::Rect toPixels(const cv::Rect2d& region, const cv::Size& frame_size);

}  // namespace gesture_detection::core
