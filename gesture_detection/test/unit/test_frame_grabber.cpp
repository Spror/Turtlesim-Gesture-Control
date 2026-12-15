#include <gtest/gtest.h>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <optional>
#include <stdexcept>
#include <thread>
#include "gesture_detection/core/frame_grabber.hpp"

// CI also builds this file on its own with ThreadSanitizer, so it uses only OpenCV core.

using namespace std::chrono_literals;
using gesture_detection::core::CapturedFrame;
using gesture_detection::core::FrameGrabber;
using gesture_detection::core::FrameSource;
using Clock = std::chrono::steady_clock;

namespace {

// A frame that carries its number in its only pixel.
cv::Mat numberedFrame(const int number) {
    return cv::Mat(1, 1, CV_32SC1, cv::Scalar(number));
}

int numberOf(const CapturedFrame& frame) {
    return frame.image.at<int>(0, 0);
}

// Delivers frames 1, 2, 3... but, like a camera, makes the reader wait for each one
// until the test releases it.
class BlockingSource : public FrameSource {
public:
    bool isOpened() const override { return true; }

    cv::Mat captureFrame() override {
        std::unique_lock lock(mutex_);
        ++calls_;
        changed_.notify_all();
        changed_.wait(lock, [this] { return released_ > delivered_ || closed_; });
        return released_ > delivered_ ? numberedFrame(++delivered_) : cv::Mat();
    }

    // Lets `count` frames through and waits until the reader has stored them and come back.
    void release(const int count) {
        std::unique_lock lock(mutex_);
        released_ += count;
        changed_.notify_all();
        changed_.wait(lock, [this] { return calls_ > released_; });
    }

    void waitUntilRead() {
        std::unique_lock lock(mutex_);
        changed_.wait(lock, [this] { return calls_ > 0; });
    }

    // Stops blocking; must be called before the grabber is destroyed.
    void close() {
        const std::lock_guard lock(mutex_);
        closed_ = true;
        changed_.notify_all();
    }

private:
    std::mutex mutex_;
    std::condition_variable changed_;
    int calls_ = 0;
    int released_ = 0;
    int delivered_ = 0;
    bool closed_ = false;
};

class FrameGrabberTest : public ::testing::Test {
protected:
    void TearDown() override { source_->close(); }

    std::shared_ptr<BlockingSource> source_ = std::make_shared<BlockingSource>();
    FrameGrabber grabber_{source_};
};

std::optional<CapturedFrame> waitForFrame(FrameGrabber& grabber) {
    const auto deadline = Clock::now() + 5s;
    while (Clock::now() < deadline) {
        if (auto frame = grabber.takeLatest()) {
            return frame;
        }
        std::this_thread::sleep_for(1ms);
    }
    return std::nullopt;
}

}  // namespace

TEST_F(FrameGrabberTest, WaitingCameraDoesNotBlockTheCaller) {
    source_->waitUntilRead();  // the capture thread is now stuck in captureFrame()
    EXPECT_FALSE(grabber_.takeLatest());
}

TEST_F(FrameGrabberTest, EachFrameIsTakenOnce) {
    source_->release(1);
    const auto frame = grabber_.takeLatest();
    ASSERT_TRUE(frame);
    EXPECT_EQ(numberOf(*frame), 1);
    EXPECT_FALSE(grabber_.takeLatest());
}

TEST_F(FrameGrabberTest, OlderFramesAreDropped) {
    source_->release(5);
    const auto frame = grabber_.takeLatest();
    ASSERT_TRUE(frame);
    EXPECT_EQ(numberOf(*frame), 5);
    EXPECT_FALSE(grabber_.takeLatest());
}

TEST_F(FrameGrabberTest, FrameKeepsItsCaptureTime) {
    const auto before = Clock::now();
    source_->release(1);
    const auto after = Clock::now();
    std::this_thread::sleep_for(20ms);  // taking it late must not change the time

    const auto frame = grabber_.takeLatest();
    ASSERT_TRUE(frame);
    EXPECT_GE(frame->captured_at, before);
    EXPECT_LE(frame->captured_at, after);
}

TEST(FrameGrabber, EmptyFramesAreSkipped) {
    // A camera that loses every other frame
    class FlakySource : public FrameSource {
    public:
        bool isOpened() const override { return true; }
        cv::Mat captureFrame() override {
            ++calls_;
            return calls_ % 2 == 0 ? numberedFrame(calls_) : cv::Mat();
        }

    private:
        int calls_ = 0;
    };

    FrameGrabber grabber(std::make_shared<FlakySource>());
    for (int i = 0; i < 3; ++i) {
        const auto frame = waitForFrame(grabber);
        ASSERT_TRUE(frame);
        EXPECT_FALSE(frame->image.empty());
    }
}

TEST(FrameGrabber, CaptureErrorReachesTheCaller) {
    class BrokenSource : public FrameSource {
    public:
        bool isOpened() const override { return true; }
        cv::Mat captureFrame() override { throw std::runtime_error("camera on fire"); }
    };

    FrameGrabber grabber(std::make_shared<BrokenSource>());
    EXPECT_THROW(waitForFrame(grabber), std::runtime_error);
    EXPECT_THROW(grabber.takeLatest(), std::runtime_error);  // and it stays reported
}

TEST(FrameGrabber, FramesArriveInOrderUnderLoad) {
    // Both threads run flat out; meant mostly for ThreadSanitizer
    class FastSource : public FrameSource {
    public:
        bool isOpened() const override { return true; }
        cv::Mat captureFrame() override { return numberedFrame(++count_); }

    private:
        int count_ = 0;
    };

    FrameGrabber grabber(std::make_shared<FastSource>());
    int previous = 0;
    for (int i = 0; i < 1000; ++i) {
        const auto frame = waitForFrame(grabber);
        ASSERT_TRUE(frame);
        ASSERT_GT(numberOf(*frame), previous);
        previous = numberOf(*frame);
    }
}

TEST(FrameGrabber, StopsRightAfterStarting) {
    class LostSource : public FrameSource {
    public:
        bool isOpened() const override { return true; }
        cv::Mat captureFrame() override { return {}; }
    };

    for (int i = 0; i < 100; ++i) {
        const FrameGrabber grabber(std::make_shared<LostSource>());
    }
}
