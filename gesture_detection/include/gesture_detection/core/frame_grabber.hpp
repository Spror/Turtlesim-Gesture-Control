#pragma once

#include <chrono>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <optional>
#include <thread>
#include "gesture_detection/core/frame_source.hpp"

namespace gesture_detection::core {

struct CapturedFrame {
    cv::Mat image;  // never empty
    std::chrono::steady_clock::time_point captured_at;
};

// Reads a FrameSource on its own thread, so that a slow camera never blocks the caller.
// Keeps only the newest frame: when the caller is slower than the camera, older frames are
// dropped rather than queued, because a robot should react to what the hand does now.
class FrameGrabber {
public:
    // Starts reading at once. From now on only the grabber may call `source->captureFrame()`.
    // `source` must not be null.
    explicit FrameGrabber(std::shared_ptr<FrameSource> source);
    // Waits for a captureFrame() call in progress to return.
    ~FrameGrabber();

    FrameGrabber(const FrameGrabber&) = delete;
    FrameGrabber& operator=(const FrameGrabber&) = delete;
    FrameGrabber(FrameGrabber&&) = delete;
    FrameGrabber& operator=(FrameGrabber&&) = delete;

    // The newest frame, or nullopt when none arrived since the last call. Does not wait for one.
    // Rethrows the exception that ended the capture thread, if there was one.
    std::optional<CapturedFrame> takeLatest();

private:
    void run();
    void captureUntilStopped();

    std::shared_ptr<FrameSource> source_;  // used by the capture thread only

    std::mutex mutex_;  // guards the members below, up to `thread_`
    std::condition_variable stop_condition_;
    bool stopping_ = false;
    std::optional<CapturedFrame> latest_;
    std::exception_ptr error_;

    std::thread thread_;  // last, so that it starts when everything it uses is ready
};

}  // namespace gesture_detection::core
