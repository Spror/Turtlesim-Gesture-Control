#include "gesture_detection/core/palm_detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <opencv2/imgproc.hpp>

namespace gesture_detection::core {

namespace {

constexpr int kInputSize = 192;
constexpr float kMinScore = 0.5F;

// Each anchor has a box (center x, center y, width, height) and 7 keypoints (x, y),
// in input pixels; positions are relative to the anchor.
constexpr int kValuesPerAnchor = 18;
constexpr int kWristValue = 4;
constexpr int kMiddleFingerBaseValue = 8;

// The network looks for palms on a 24x24 grid, 2 anchors per cell, and on a 12x12 grid, 6 per cell.
std::vector<cv::Point2f> makeAnchors() {
    struct Grid {
        int cells;
        int anchors_per_cell;
    };
    constexpr std::array<Grid, 2> grids = {{{24, 2}, {12, 6}}};

    std::vector<cv::Point2f> anchors;
    for (const auto& grid : grids) {
        const auto cells = static_cast<float>(grid.cells);
        for (int y = 0; y < grid.cells; ++y) {
            for (int x = 0; x < grid.cells; ++x) {
                const cv::Point2f center((static_cast<float>(x) + 0.5F) / cells,
                                         (static_cast<float>(y) + 0.5F) / cells);
                anchors.insert(anchors.end(), static_cast<std::size_t>(grid.anchors_per_cell),
                               center);
            }
        }
    }
    return anchors;
}

}  // namespace

PalmDetector::PalmDetector(const std::string& model_path)
    : net_(cv::dnn::readNetFromONNX(model_path)), anchors_(makeAnchors()) {}

std::optional<PalmDetection> PalmDetector::detect(const cv::Mat& image) {
    // Fit the image into the square input, keeping its proportions
    const float scale =
        static_cast<float>(kInputSize) / static_cast<float>(std::max(image.cols, image.rows));
    const cv::Size scaled_size(
        std::max(1, static_cast<int>(static_cast<float>(image.cols) * scale)),
        std::max(1, static_cast<int>(static_cast<float>(image.rows) * scale)));
    const cv::Rect placement(
        cv::Point((kInputSize - scaled_size.width) / 2, (kInputSize - scaled_size.height) / 2),
        scaled_size);

    cv::Mat input = cv::Mat::zeros(kInputSize, kInputSize, CV_8UC3);
    cv::resize(image, input(placement), scaled_size, 0, 0, cv::INTER_AREA);
    cv::cvtColor(input, input, cv::COLOR_BGR2RGB);
    input.convertTo(input, CV_32F, 1.0 / 255.0);

    const std::array<int, 4> shape = {1, kInputSize, kInputSize, 3};
    net_.setInput(cv::Mat(static_cast<int>(shape.size()), shape.data(), CV_32F, input.data));
    std::vector<cv::Mat> outputs;
    net_.forward(outputs, std::vector<cv::String>{"Identity", "Identity_1"});

    CV_Assert(outputs[0].total() == anchors_.size() * kValuesPerAnchor);
    CV_Assert(outputs[1].total() == anchors_.size());
    const cv::Mat values = outputs[0].reshape(1, static_cast<int>(anchors_.size()));
    const cv::Mat logits = outputs[1].reshape(1, static_cast<int>(anchors_.size()));

    double best_logit = 0.0;
    cv::Point best;
    cv::minMaxLoc(logits, nullptr, &best_logit, nullptr, &best);
    const auto score = static_cast<float>(1.0 / (1.0 + std::exp(-best_logit)));
    if (score < kMinScore) {
        return std::nullopt;
    }

    const float* palm = values.ptr<float>(best.y);
    const cv::Point2f anchor =
        anchors_[static_cast<std::size_t>(best.y)] * static_cast<float>(kInputSize);
    const cv::Point2f offset = anchor - cv::Point2f(placement.tl());
    const auto to_image = [&](const int index) {
        return (cv::Point2f(palm[index], palm[index + 1]) + offset) / scale;
    };

    const cv::Size2f box_size(palm[2] / scale, palm[3] / scale);
    const cv::Point2f box_center = to_image(0);
    const cv::Point2f half_box(box_size.width / 2.0F, box_size.height / 2.0F);
    return PalmDetection{cv::Rect2f(box_center - half_box, box_size), to_image(kWristValue),
                         to_image(kMiddleFingerBaseValue), score};
}

}  // namespace gesture_detection::core
