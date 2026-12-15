#pragma once

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <string>

namespace gesture_detection::core {

class CameraControl {
public:
    explicit CameraControl(int index = 0) : camera_(index) {}
    // Video file, stream URL or image sequence (e.g. "frames/img_%03d.png")
    explicit CameraControl(const std::string& source) : camera_(source) {}

    CameraControl(const CameraControl&) = delete;
    CameraControl& operator=(const CameraControl&) = delete;
    CameraControl(CameraControl&&) = delete;
    CameraControl& operator=(CameraControl&&) = delete;
    ~CameraControl() = default;

    // Next frame, or an empty Mat when the source is closed or exhausted.
    cv::Mat captureFrame();
    bool isOpened() const;

private:
    cv::VideoCapture camera_;
};

}  // namespace gesture_detection::core
