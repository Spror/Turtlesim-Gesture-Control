#pragma once

#include <opencv2/opencv.hpp>
#include <string>

class CameraControl {
public:
    CameraControl() = delete;
    explicit CameraControl(const int index = 0) : camera_(index) {}
    // Video file, stream URL or image sequence (e.g. "frames/img_%03d.png")
    explicit CameraControl(const std::string& source) : camera_(source) {}
    ~CameraControl() = default;

    CameraControl(const CameraControl& other) = delete;
    CameraControl& operator=(const CameraControl& other) = delete;

    CameraControl(CameraControl&& other) = delete;
    CameraControl& operator=(CameraControl&& other) = delete;

    cv::Mat captureFrame();
    bool isOpened() const;

private:
    cv::VideoCapture camera_;
};