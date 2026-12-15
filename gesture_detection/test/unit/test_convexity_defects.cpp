#include <gtest/gtest.h>
#include <memory>
#include <tuple>
#include "gesture_detection/core/convexity_defects_detector.hpp"
#include "test_utils.hpp"

using namespace gesture_detection::core;
using namespace test_utils;

namespace {

class ConvexityDefectsTest : public ::testing::Test {
protected:
    std::shared_ptr<HandDetector> hand_detector_ =
        std::make_shared<HandDetector>(kSkinLower, kSkinUpper);
    ConvexityDefectsDetector detector_{hand_detector_, /*draw_debug_image=*/true};
};

}  // namespace

TEST_F(ConvexityDefectsTest, EmptyFrameGivesNoGestureAndNoOutput) {
    const auto result = detector_.detect(cv::Mat());
    EXPECT_EQ(result.gesture, Gesture::NoGesture);
    EXPECT_FALSE(result.hand_detected);
    EXPECT_TRUE(result.debug_image.empty());
}

TEST_F(ConvexityDefectsTest, FrameWithoutHandGivesNoGesture) {
    const auto result = detector_.detect(blankFrame());
    EXPECT_EQ(result.gesture, Gesture::NoGesture);
    EXPECT_FALSE(result.hand_detected);
    // The (empty) mask is still returned for display
    ASSERT_FALSE(result.debug_image.empty());
    EXPECT_EQ(cv::countNonZero(result.debug_image), 0);
}

TEST_F(ConvexityDefectsTest, SmallSkinColouredBlobIsNotAHand) {
    cv::Mat frame = blankFrame();
    cv::rectangle(frame, cv::Rect(100, 100, 20, 20), kSkinBgr, cv::FILLED);

    const auto result = detector_.detect(frame);
    EXPECT_EQ(result.gesture, Gesture::NoGesture);
    EXPECT_FALSE(result.hand_detected);
}

TEST_F(ConvexityDefectsTest, ClosedFistGivesNoGestureButHandDetected) {
    const auto result = detector_.detect(makeHand(0));
    EXPECT_EQ(result.gesture, Gesture::NoGesture);
    EXPECT_TRUE(result.hand_detected);
}

TEST_F(ConvexityDefectsTest, OutputIsAnnotatedColourImage) {
    const auto result = detector_.detect(makeHand(3));
    const cv::Mat& output = result.debug_image;

    EXPECT_TRUE(result.hand_detected);
    ASSERT_FALSE(output.empty());
    EXPECT_EQ(output.type(), CV_8UC3);
    EXPECT_EQ(output.size(), cv::Size(kWidth, kHeight));

    // Debug drawing: blue palm-centre dot, green defect points, red fingertip points
    std::vector<cv::Mat> ch;
    cv::split(output, ch);
    const cv::Mat blue = (ch[0] == 255) & (ch[1] == 0) & (ch[2] == 0);
    const cv::Mat green = (ch[0] == 0) & (ch[1] == 255) & (ch[2] == 0);
    const cv::Mat red = (ch[0] == 0) & (ch[1] == 0) & (ch[2] == 255);
    EXPECT_GT(cv::countNonZero(blue), 0);
    EXPECT_GT(cv::countNonZero(green), 0);
    EXPECT_GT(cv::countNonZero(red), 0);
}

TEST_F(ConvexityDefectsTest, NoDebugImageUnlessRequested) {
    ConvexityDefectsDetector headless(hand_detector_);
    const auto result = headless.detect(makeHand(3));
    EXPECT_EQ(result.gesture, Gesture::Three);
    EXPECT_TRUE(result.hand_detected);
    EXPECT_TRUE(result.debug_image.empty());
}

TEST_F(ConvexityDefectsTest, HandThenEmptySceneResetsGesture) {
    // Regression: a stale contour from the previous frame used to be re-used
    ASSERT_EQ(detector_.detect(makeHand(4)).gesture, Gesture::Four);
    const auto result = detector_.detect(blankFrame());
    EXPECT_EQ(result.gesture, Gesture::NoGesture);
    EXPECT_FALSE(result.hand_detected);
}

TEST_F(ConvexityDefectsTest, ConsecutiveFramesAreIndependent) {
    for (int n : {1, 5, 2, 4, 3, 0, 5}) {
        EXPECT_EQ(static_cast<int>(detector_.detect(makeHand(n)).gesture), n) << "fingers=" << n;
    }
}

TEST_F(ConvexityDefectsTest, HandPositionInFrameDoesNotMatter) {
    for (const cv::Point palm : {cv::Point(200, 330), cv::Point(440, 330), cv::Point(320, 360)}) {
        EXPECT_EQ(detector_.detect(makeHand(3, 22, 60, 70.0, palm)).gesture, Gesture::Three)
            << "palm at " << palm;
    }
}

// ---------------------------------------------------------------- finger counting matrix

// (fingers, finger width px, extra finger length px, spread degrees)
using HandParams = std::tuple<int, int, int, double>;

class FingerCountTest : public ::testing::TestWithParam<HandParams> {};

TEST_P(FingerCountTest, CountsFingers) {
    const auto [fingers, width, length, spread] = GetParam();
    ConvexityDefectsDetector detector(std::make_shared<HandDetector>(kSkinLower, kSkinUpper));

    const auto result = detector.detect(makeHand(fingers, width, length, spread));

    EXPECT_EQ(static_cast<int>(result.gesture), fingers);
    EXPECT_TRUE(result.hand_detected);
}

INSTANTIATE_TEST_SUITE_P(SyntheticHands,
                         FingerCountTest,
                         ::testing::Combine(::testing::Range(0, 6),        // 0..5 fingers
                                            ::testing::Values(22, 28),     // finger width
                                            ::testing::Values(60, 90),     // finger length
                                            ::testing::Values(60.0, 80.0)  // spread
                                            ),
                         [](const ::testing::TestParamInfo<HandParams>& info) {
                             return std::to_string(std::get<0>(info.param)) + "fingers_w" +
                                    std::to_string(std::get<1>(info.param)) + "_l" +
                                    std::to_string(std::get<2>(info.param)) + "_s" +
                                    std::to_string(static_cast<int>(std::get<3>(info.param)));
                         });
