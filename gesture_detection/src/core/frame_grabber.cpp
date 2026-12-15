#include "gesture_detection/core/frame_grabber.hpp"

#include <utility>

namespace gesture_detection::core {

namespace {

// Pause after an empty frame, so that a lost camera does not keep a CPU core busy
constexpr std::chrono::milliseconds kRetryDelay{10};

}  // namespace

FrameGrabber::FrameGrabber(std::shared_ptr<FrameSource> source)
    : source_(std::move(source)), thread_([this] { run(); }) {}

FrameGrabber::~FrameGrabber() {
    {
        const std::lock_guard lock(mutex_);
        stopping_ = true;
    }
    stop_condition_.notify_one();
    thread_.join();
}

std::optional<CapturedFrame> FrameGrabber::takeLatest() {
    const std::lock_guard lock(mutex_);
    if (error_) {
        std::rethrow_exception(error_);
    }
    return std::exchange(latest_, std::nullopt);
}

void FrameGrabber::run() {
    // An exception leaving a thread would terminate the process; hand it to the caller instead
    try {
        captureUntilStopped();
    } catch (...) {
        const std::lock_guard lock(mutex_);
        error_ = std::current_exception();
    }
}

void FrameGrabber::captureUntilStopped() {
    std::unique_lock lock(mutex_);
    while (!stopping_) {
        // Reading blocks until the camera has a frame, so the mutex must not be held meanwhile
        lock.unlock();
        cv::Mat image = source_->captureFrame();
        const auto captured_at = std::chrono::steady_clock::now();
        lock.lock();

        if (image.empty()) {
            stop_condition_.wait_for(lock, kRetryDelay, [this] { return stopping_; });
        } else {
            latest_ = CapturedFrame{std::move(image), captured_at};
        }
    }
}

}  // namespace gesture_detection::core
