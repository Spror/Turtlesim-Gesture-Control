#pragma once

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <string>
#include "gesture_detection/core/frame_source.hpp"

namespace gesture_detection::core {

// Frames from cv::VideoCapture.
class CameraControl : public FrameSource {
public:
    explicit CameraControl(int index = 0) : camera_(index) {}
    // Video file, stream URL or image sequence (e.g. "frames/img_%03d.png")
    explicit CameraControl(const std::string& source) : camera_(source) {}

    bool isOpened() const override;
    cv::Mat captureFrame() override;

private:
    cv::VideoCapture camera_;
};

}  // namespace gesture_detection::core
