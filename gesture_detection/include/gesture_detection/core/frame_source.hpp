#pragma once

#include <opencv2/core.hpp>

namespace gesture_detection::core {

// Where frames come from: a camera, a recording or a test double.
class FrameSource {
public:
    FrameSource() = default;
    FrameSource(const FrameSource&) = delete;
    FrameSource& operator=(const FrameSource&) = delete;
    FrameSource(FrameSource&&) = delete;
    FrameSource& operator=(FrameSource&&) = delete;
    virtual ~FrameSource() = default;

    virtual bool isOpened() const = 0;
    // Next frame, or an empty Mat when the source is closed or exhausted.
    virtual cv::Mat captureFrame() = 0;
};

}  // namespace gesture_detection::core
