#include <gtest/gtest.h>
#include "gesture_detection/core/hand_detector.hpp"
#include "test_utils.hpp"

using gesture_detection::core::HandDetector;
using namespace test_utils;

namespace {

HandDetector makeDetector() {
    return HandDetector(kSkinLower, kSkinUpper);
}

}  // namespace

TEST(HandDetector, BlankFrameGivesEmptyMaskAndContour) {
    const auto [mask, contour] = makeDetector().detectHand(blankFrame());

    ASSERT_FALSE(mask.empty());
    EXPECT_EQ(mask.type(), CV_8UC1);
    EXPECT_EQ(mask.size(), cv::Size(kWidth, kHeight));
    EXPECT_EQ(cv::countNonZero(mask), 0);
    EXPECT_TRUE(contour.empty());
}

TEST(HandDetector, DetectsSkinColouredBlob) {
    auto detector = makeDetector();
    cv::Mat frame = blankFrame();
    cv::rectangle(frame, cv::Rect(200, 150, 120, 160), kSkinBgr, cv::FILLED);

    const auto [mask, contour] = detector.detectHand(frame);

    EXPECT_EQ(mask.at<uint8_t>(230, 260), 255);  // inside the blob
    EXPECT_EQ(mask.at<uint8_t>(20, 20), 0);      // background
    ASSERT_GE(contour.size(), 4u);
    const cv::Rect box = cv::boundingRect(contour);
    // Erode once + dilate twice with a 5x5 kernel grows the blob by about 2 px per side
    EXPECT_NEAR(box.x, 200, 4);
    EXPECT_NEAR(box.y, 150, 4);
    EXPECT_NEAR(box.width, 120, 8);
    EXPECT_NEAR(box.height, 160, 8);
}

TEST(HandDetector, KeepsOnlyLargestBlob) {
    auto detector = makeDetector();
    cv::Mat frame = blankFrame();
    cv::rectangle(frame, cv::Rect(40, 40, 40, 40), kSkinBgr, cv::FILLED);      // small
    cv::rectangle(frame, cv::Rect(300, 200, 150, 150), kSkinBgr, cv::FILLED);  // large

    const auto [mask, contour] = detector.detectHand(frame);

    EXPECT_EQ(mask.at<uint8_t>(60, 60), 0) << "small blob must be masked out";
    EXPECT_EQ(mask.at<uint8_t>(275, 375), 255);
    const cv::Rect box = cv::boundingRect(contour);
    EXPECT_TRUE(box.contains({375, 275}));
    EXPECT_FALSE(box.contains({60, 60}));
}

TEST(HandDetector, RemovesSpeckleNoise) {
    auto detector = makeDetector();
    cv::Mat frame = blankFrame();
    cv::rectangle(frame, cv::Rect(100, 100, 2, 2), kSkinBgr, cv::FILLED);  // 2x2 speck

    const auto [mask, contour] = detector.detectHand(frame);

    EXPECT_EQ(cv::countNonZero(mask), 0);
    EXPECT_TRUE(contour.empty());
}

TEST(HandDetector, IgnoresBlobsTooSmallToBeAHand) {
    // Regression: any blob that survived the erosion used to count as a hand
    for (const int size : {5, 20, 40}) {
        cv::Mat frame = blankFrame();
        cv::rectangle(frame, cv::Rect(100, 100, size, size), kSkinBgr, cv::FILLED);

        const auto [mask, contour] = makeDetector().detectHand(frame);

        EXPECT_EQ(cv::countNonZero(mask), 0) << "blob size " << size;
        EXPECT_TRUE(contour.empty()) << "blob size " << size;
    }
}

TEST(HandDetector, MinimumHandSizeScalesWithResolution) {
    // The same 40x40 px blob is too small at 640x480 but hand-sized at 320x240
    cv::Mat frame(kHeight / 2, kWidth / 2, CV_8UC3, kBackgroundBgr);
    cv::rectangle(frame, cv::Rect(100, 100, 40, 40), kSkinBgr, cv::FILLED);

    EXPECT_FALSE(makeDetector().detectHand(frame).contour.empty());
}

TEST(HandDetector, ContourIsClearedWhenHandDisappears) {
    // Regression: the previous frame's contour used to be returned for a frame without a hand.
    const auto detector = makeDetector();
    ASSERT_FALSE(detector.detectHand(makeHand(3)).contour.empty());
    EXPECT_TRUE(detector.detectHand(blankFrame()).contour.empty());
}

TEST(HandDetector, MaskKeepsHolesInsideTheBlob) {
    cv::Mat frame = blankFrame();
    cv::rectangle(frame, cv::Rect(200, 150, 160, 160), kSkinBgr, cv::FILLED);
    cv::rectangle(frame, cv::Rect(260, 210, 40, 40), kBackgroundBgr, cv::FILLED);

    const auto [mask, contour] = makeDetector().detectHand(frame);

    EXPECT_EQ(mask.at<uint8_t>(230, 280), 0);    // hole
    EXPECT_EQ(mask.at<uint8_t>(170, 220), 255);  // blob around it
}

TEST(HandDetector, LowerBoundSetterChangesDetection) {
    auto detector = makeDetector();
    const cv::Mat frame = makeHand(2);
    ASSERT_GT(cv::countNonZero(detector.detectHand(frame).mask), 0);

    // Skin Cr is 162; a lower bound above it excludes the hand
    detector.setLowerBound(cv::Scalar(0, 200, 0));
    EXPECT_EQ(cv::countNonZero(detector.detectHand(frame).mask), 0);
    EXPECT_TRUE(detector.detectHand(frame).contour.empty());
}

TEST(HandDetector, UpperBoundSetterChangesDetection) {
    auto detector = makeDetector();
    const cv::Mat frame = makeHand(2);
    ASSERT_GT(cv::countNonZero(detector.detectHand(frame).mask), 0);

    // Skin Y is 173; an upper bound below it excludes the hand
    detector.setUpperBound(cv::Scalar(100, 255, 255));
    EXPECT_EQ(cv::countNonZero(detector.detectHand(frame).mask), 0);
}
