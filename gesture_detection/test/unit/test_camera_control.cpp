#include <gtest/gtest.h>
#include "gesture_detection/core/camera_control.hpp"
#include "test_utils.hpp"

using gesture_detection::core::CameraControl;
using namespace test_utils;

TEST(CameraControl, MissingDeviceIsNotOpened) {
    CameraControl camera(99);  // no such /dev/video99
    EXPECT_FALSE(camera.isOpened());
    EXPECT_TRUE(camera.captureFrame().empty());
}

TEST(CameraControl, MissingFileIsNotOpened) {
    CameraControl camera(std::string("/nonexistent/video_%03d.png"));
    EXPECT_FALSE(camera.isOpened());
    EXPECT_TRUE(camera.captureFrame().empty());
}

TEST(CameraControl, ReadsImageSequenceInOrderThenEmpty) {
    TempDir dir;
    const std::vector<cv::Mat> frames{makeHand(1), makeHand(2), makeHand(3)};
    CameraControl camera(writeImageSequence(dir, frames));

    ASSERT_TRUE(camera.isOpened());
    for (const auto& expected : frames) {
        const cv::Mat frame = camera.captureFrame();
        ASSERT_FALSE(frame.empty());
        ASSERT_EQ(frame.size(), expected.size());
        ASSERT_EQ(frame.type(), expected.type());
        EXPECT_EQ(cv::norm(frame, expected, cv::NORM_INF), 0.0);  // PNG is lossless
    }
    // End of the sequence behaves like a dropped camera: empty frames, no crash
    EXPECT_TRUE(camera.captureFrame().empty());
    EXPECT_TRUE(camera.captureFrame().empty());
}
