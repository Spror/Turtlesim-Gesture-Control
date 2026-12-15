#pragma once

#include <array>
#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <optional>
#include <string>
#include "gesture_detection/core/hand_region.hpp"

namespace gesture_detection::core {

// 3D positions in metres. The axes follow the crop given to the network, not the image,
// so use them only for angles and distances within the hand.
using WorldLandmarks = std::array<cv::Point3f, kLandmarkCount>;

struct HandLandmarks {
    ImageLandmarks image;  // pixels
    WorldLandmarks world;
};

// Locates the joints of one hand with the MediaPipe hand landmark network.
class HandLandmarkModel {
public:
    // Throws cv::Exception when the model cannot be loaded.
    explicit HandLandmarkModel(const std::string& model_path);

    // Joints of the hand inside `region` of a BGR image; nullopt when there is no hand in it.
    std::optional<HandLandmarks> locate(const cv::Mat& image, const HandRegion& region);

private:
    cv::dnn::Net net_;
};

}  // namespace gesture_detection::core
