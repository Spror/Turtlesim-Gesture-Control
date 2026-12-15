#pragma once

#include <array>
#include <cstddef>
#include <opencv2/core.hpp>

namespace gesture_detection::core {

constexpr std::size_t kLandmarkCount = 21;

// Landmark order of the MediaPipe hand model: the wrist, then 4 joints per finger from
// its base to its tip (thumb 1-4, index 5-8, middle 9-12, ring 13-16, pinky 17-20).
using ImageLandmarks = std::array<cv::Point2f, kLandmarkCount>;

// The palm found by PalmDetector, in pixels.
struct PalmDetection {
    cv::Rect2f box;
    cv::Point2f wrist;
    cv::Point2f middle_finger_base;
    float score = 0.0F;
};

// A square around the whole hand, turned so that the fingers point to its top edge.
// The landmark model expects its input cropped this way.
struct HandRegion {
    cv::Point2f center;     // pixels
    float size = 0.0F;      // side length, pixels
    float rotation = 0.0F;  // radians, clockwise on the image; 0: fingers point up
};

// Where the hand is, given its palm.
HandRegion regionFromPalm(const PalmDetection& palm);

// Where the hand is, given its landmarks; used to follow the hand into the next frame.
HandRegion regionFromLandmarks(const ImageLandmarks& landmarks);

// Maps pixels of the region, resized to `crop_size` x `crop_size`, to pixels of the image.
cv::Matx23f cropToImage(const HandRegion& region, int crop_size);

}  // namespace gesture_detection::core
