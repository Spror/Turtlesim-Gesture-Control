#include "gesture_detection/core/landmark_detector.hpp"

#include <cstddef>
#include <opencv2/imgproc.hpp>
#include "gesture_detection/core/finger_counter.hpp"
#include "gesture_detection/core/point_utils.hpp"

namespace gesture_detection::core {

namespace {

constexpr std::size_t kJointsPerFinger = 4;

void drawHand(cv::Mat& image, const ImageLandmarks& landmarks, const int fingers) {
    for (std::size_t i = 1; i < landmarks.size(); ++i) {
        const bool is_finger_base = (i - 1) % kJointsPerFinger == 0;
        cv::line(image, landmarks[is_finger_base ? 0 : i - 1], landmarks[i], cv::Scalar(0, 255, 0),
                 2);
    }
    for (const auto& point : landmarks) {
        cv::circle(image, point, 4, cv::Scalar(0, 0, 255), cv::FILLED);
    }
    cv::putText(image, "Fingers num: " + std::to_string(fingers), cv::Point(50, 50),
                cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
}

}  // namespace

LandmarkDetector::LandmarkDetector(const std::string& model_directory, const bool draw_debug_image)
    : palm_detector_(model_directory + "/palm_detection.onnx"),
      landmark_model_(model_directory + "/hand_landmarks.onnx"),
      draw_debug_image_(draw_debug_image) {}

DetectionResult LandmarkDetector::detect(const cv::Mat& frame) {
    DetectionResult result;
    if (frame.empty()) {
        tracked_region_.reset();
        return result;
    }
    if (draw_debug_image_) {
        result.debug_image = frame.clone();
    }

    const auto hand = findHand(frame);
    if (!hand) {
        tracked_region_.reset();
        return result;
    }
    tracked_region_ = regionFromLandmarks(hand->image);

    const int fingers = countRaisedFingers(hand->world);
    result.hand_detected = true;
    result.gesture = point_utils::toGesture(fingers);
    if (draw_debug_image_) {
        drawHand(result.debug_image, hand->image, fingers);
    }
    return result;
}

std::optional<HandLandmarks> LandmarkDetector::findHand(const cv::Mat& frame) {
    if (tracked_region_) {
        if (auto hand = landmark_model_.locate(frame, *tracked_region_)) {
            return hand;
        }
    }
    const auto palm = palm_detector_.detect(frame);
    return palm ? landmark_model_.locate(frame, regionFromPalm(*palm)) : std::nullopt;
}

}  // namespace gesture_detection::core
