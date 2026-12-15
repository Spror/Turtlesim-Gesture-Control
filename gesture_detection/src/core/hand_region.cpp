#include "gesture_detection/core/hand_region.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gesture_detection::core {

namespace {

// The scales and shifts below are the ones MediaPipe uses with these models.
constexpr float kPalmScale = 2.6F;
constexpr float kPalmShift = 0.5F;  // towards the fingers, fraction of the palm box
constexpr float kLandmarksScale = 2.0F;
constexpr float kLandmarksShift = 0.1F;

// The wrist and finger joints without the tips, which move too much to give a steady region
constexpr std::array<std::size_t, 12> kStableLandmarks = {0, 1, 2, 3, 5, 6, 9, 10, 13, 14, 17, 18};

// Clockwise angle from "up" to the direction from `wrist` to `fingers`.
float handRotation(const cv::Point2f& wrist, const cv::Point2f& fingers) {
    const cv::Point2f direction = fingers - wrist;
    return std::atan2(direction.x, -direction.y);
}

cv::Point2f rotate(const cv::Point2f& point, const float angle) {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    return {c * point.x - s * point.y, s * point.x + c * point.y};
}

}  // namespace

HandRegion regionFromPalm(const PalmDetection& palm) {
    const float rotation = handRotation(palm.wrist, palm.middle_finger_base);
    const cv::Point2f box_center = (palm.box.tl() + palm.box.br()) * 0.5F;
    const cv::Point2f shift = rotate({0.0F, -kPalmShift * palm.box.height}, rotation);
    return {box_center + shift, std::max(palm.box.width, palm.box.height) * kPalmScale, rotation};
}

HandRegion regionFromLandmarks(const ImageLandmarks& landmarks) {
    const cv::Point2f knuckles = ((landmarks[5] + landmarks[13]) * 0.5F + landmarks[9]) * 0.5F;
    const float rotation = handRotation(landmarks[0], knuckles);

    // Bounding box in the hand's own, upright frame
    constexpr float limit = std::numeric_limits<float>::max();
    cv::Point2f min(limit, limit);
    cv::Point2f max(-limit, -limit);
    for (const std::size_t index : kStableLandmarks) {
        const cv::Point2f upright = rotate(landmarks[index], -rotation);
        min = {std::min(min.x, upright.x), std::min(min.y, upright.y)};
        max = {std::max(max.x, upright.x), std::max(max.y, upright.y)};
    }
    const cv::Point2f extent = max - min;
    const cv::Point2f center = (min + max) * 0.5F + cv::Point2f(0.0F, -kLandmarksShift * extent.y);

    return {rotate(center, rotation), std::max(extent.x, extent.y) * kLandmarksScale, rotation};
}

cv::Matx23f cropToImage(const HandRegion& region, const int crop_size) {
    const float scale = region.size / static_cast<float>(crop_size);
    const float c = std::cos(region.rotation) * scale;
    const float s = std::sin(region.rotation) * scale;
    const float half = static_cast<float>(crop_size) / 2.0F;
    return {c, -s, region.center.x - c * half + s * half,  //
            s, c,  region.center.y - s * half - c * half};
}

}  // namespace gesture_detection::core
