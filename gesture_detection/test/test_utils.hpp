#pragma once

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <random>
#include <string>
#include <utility>
#include <vector>
#include "gesture_detection/core/frame_source.hpp"

namespace test_utils {

// BGR skin tone; in YCrCb it is (173, 162, 98), inside the bounds below.
inline const cv::Scalar kSkinBgr(120, 160, 220);
inline const cv::Scalar kBackgroundBgr(30, 30, 30);
inline const cv::Scalar kSkinLower(0, 133, 77);
inline const cv::Scalar kSkinUpper(255, 173, 127);

constexpr int kWidth = 640;
constexpr int kHeight = 480;

inline cv::Mat blankFrame() {
    return cv::Mat(kHeight, kWidth, CV_8UC3, kBackgroundBgr);
}

// Draws an upright hand: an elliptic palm plus `fingers` round-tipped fingers fanned
// over `spread_deg` degrees, with slightly different lengths like a real hand.
inline cv::Mat makeHand(int fingers,
                        int finger_width = 22,
                        int extra_length = 60,
                        double spread_deg = 70.0,
                        cv::Point palm = {320, 320}) {
    cv::Mat img = blankFrame();
    cv::ellipse(img, palm, cv::Size(85, 100), 0, 0, 360, kSkinBgr, cv::FILLED);

    const int length_offset[] = {0, 10, 25, 10, -10};
    for (int i = 0; i < fingers; ++i) {
        const double angle =
            (fingers == 1) ? 0.0 : -spread_deg / 2.0 + spread_deg * i / (fingers - 1);
        const double rad = angle * CV_PI / 180.0;
        const int length = 100 + extra_length + length_offset[i % 5];
        const cv::Point base(palm.x + static_cast<int>(40 * std::sin(rad)), palm.y - 40);
        const cv::Point tip(palm.x + static_cast<int>(length * std::sin(rad)),
                            palm.y - 40 - static_cast<int>(length * std::cos(rad)));
        cv::line(img, base, tip, kSkinBgr, finger_width, cv::LINE_8);
    }
    return img;
}

// Serves the given frames in order, then empty ones, like a camera that got unplugged.
// Frames may be added while another thread reads.
class FakeFrameSource : public gesture_detection::core::FrameSource {
public:
    explicit FakeFrameSource(std::vector<cv::Mat> frames, bool opened = true)
        : frames_(std::move(frames)), opened_(opened) {}

    bool isOpened() const override { return opened_; }
    cv::Mat captureFrame() override {
        const std::lock_guard lock(mutex_);
        return next_ < frames_.size() ? frames_[next_++] : cv::Mat();
    }
    void addFrame(const cv::Mat& frame) {
        const std::lock_guard lock(mutex_);
        frames_.push_back(frame);
    }

private:
    std::mutex mutex_;  // guards frames_ and next_
    std::vector<cv::Mat> frames_;
    std::size_t next_ = 0;
    bool opened_;
};

// A fresh directory under the system temp dir, removed on destruction.
class TempDir {
public:
    TempDir() {
        std::random_device rd;
        path_ = std::filesystem::temp_directory_path() /
                ("gesture_detection_test_" + std::to_string(rd()));
        std::filesystem::create_directories(path_);
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;

    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

// Writes the frames as an image sequence and returns the cv::VideoCapture pattern for it.
inline std::string writeImageSequence(const TempDir& dir, const std::vector<cv::Mat>& frames) {
    for (size_t i = 0; i < frames.size(); ++i) {
        char name[32];
        std::snprintf(name, sizeof(name), "frame_%03zu.png", i);
        cv::imwrite((dir.path() / name).string(), frames[i]);
    }
    return (dir.path() / "frame_%03d.png").string();
}

}  // namespace test_utils
