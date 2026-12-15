#include "gesture_detection/core/camera_control.hpp"

namespace gesture_detection::core {

bool CameraControl::isOpened() const {
    return camera_.isOpened();
}

cv::Mat CameraControl::captureFrame() {
    cv::Mat frame;

    if (camera_.isOpened()) {
        camera_ >> frame;
    }

    return frame;
}

}  // namespace gesture_detection::core
