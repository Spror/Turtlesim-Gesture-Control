#include "gesture_detection/core/hand_landmark_model.hpp"

#include <cstddef>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace gesture_detection::core {

namespace {

constexpr int kInputSize = 224;
constexpr float kMinHandConfidence = 0.5F;

}  // namespace

HandLandmarkModel::HandLandmarkModel(const std::string& model_path)
    : net_(cv::dnn::readNetFromONNX(model_path)) {}

std::optional<HandLandmarks> HandLandmarkModel::locate(const cv::Mat& image,
                                                       const HandRegion& region) {
    const cv::Matx23f to_image = cropToImage(region, kInputSize);
    cv::Mat input;
    cv::warpAffine(image, input, to_image, cv::Size(kInputSize, kInputSize),
                   cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
    cv::cvtColor(input, input, cv::COLOR_BGR2RGB);
    input.convertTo(input, CV_32F, 1.0 / 255.0);

    const std::array<int, 4> shape = {1, kInputSize, kInputSize, 3};
    net_.setInput(cv::Mat(static_cast<int>(shape.size()), shape.data(), CV_32F, input.data));
    // Landmarks in crop pixels, confidence that there is a hand, landmarks in metres
    std::vector<cv::Mat> outputs;
    net_.forward(outputs, std::vector<cv::String>{"Identity", "Identity_1", "Identity_3"});

    CV_Assert(outputs[0].total() == kLandmarkCount * 3 && outputs[2].total() == kLandmarkCount * 3);
    if (outputs[1].ptr<float>()[0] < kMinHandConfidence) {
        return std::nullopt;
    }

    HandLandmarks landmarks;
    const float* crop_points = outputs[0].ptr<float>();
    const float* world_points = outputs[2].ptr<float>();
    for (std::size_t i = 0; i < kLandmarkCount; ++i) {
        const cv::Vec2f point =
            to_image * cv::Vec3f(crop_points[3 * i], crop_points[3 * i + 1], 1.0F);
        landmarks.image[i] = {point[0], point[1]};
        landmarks.world[i] = {world_points[3 * i], world_points[3 * i + 1],
                              world_points[3 * i + 2]};
    }
    return landmarks;
}

}  // namespace gesture_detection::core
