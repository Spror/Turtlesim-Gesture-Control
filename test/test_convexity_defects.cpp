#include <gtest/gtest.h>
#include <memory>
#include <rclcpp/logging.hpp>
#include <tuple>
#include "gesture_detection/ConvexityDefectsDetection.hpp"
#include "test_utils.hpp"

using namespace test_utils;

namespace {

class ConvexityDefectsTest : public ::testing::Test {
protected:
    std::shared_ptr<HandDetector> hand_detector_ =
        std::make_shared<HandDetector>(kSkinLower, kSkinUpper);
    ConvexityDefectsDetection detector_{rclcpp::get_logger("test"), hand_detector_};
};

}  // namespace

TEST_F(ConvexityDefectsTest, EmptyFrameGivesNoGestureAndNoOutput) {
    cv::Mat output;
    EXPECT_EQ(detector_.gestureDetection(cv::Mat(), output), Gesture::No_gesture);
    EXPECT_TRUE(output.empty());
}

TEST_F(ConvexityDefectsTest, FrameWithoutHandGivesNoGesture) {
    cv::Mat output;
    EXPECT_EQ(detector_.gestureDetection(blankFrame(), output), Gesture::No_gesture);
    // The (empty) mask is still returned for display
    ASSERT_FALSE(output.empty());
    EXPECT_EQ(cv::countNonZero(output), 0);
}

TEST_F(ConvexityDefectsTest, ClosedFistGivesNoGesture) {
    cv::Mat output;
    EXPECT_EQ(detector_.gestureDetection(makeHand(0), output), Gesture::No_gesture);
}

TEST_F(ConvexityDefectsTest, OutputIsAnnotatedColourImage) {
    cv::Mat output;
    detector_.gestureDetection(makeHand(3), output);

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

TEST_F(ConvexityDefectsTest, HandThenEmptySceneResetsGesture) {
    // Regression: a stale contour from the previous frame used to be re-used
    cv::Mat output;
    ASSERT_EQ(detector_.gestureDetection(makeHand(4), output), Gesture::Four);
    EXPECT_EQ(detector_.gestureDetection(blankFrame(), output), Gesture::No_gesture);
}

TEST_F(ConvexityDefectsTest, ConsecutiveFramesAreIndependent) {
    cv::Mat output;
    for (int n : {1, 5, 2, 4, 3, 0, 5}) {
        EXPECT_EQ(static_cast<int>(detector_.gestureDetection(makeHand(n), output)), n)
            << "fingers=" << n;
    }
}

TEST_F(ConvexityDefectsTest, HandPositionInFrameDoesNotMatter) {
    cv::Mat output;
    for (const cv::Point palm : {cv::Point(200, 330), cv::Point(440, 330), cv::Point(320, 360)}) {
        EXPECT_EQ(detector_.gestureDetection(makeHand(3, 22, 60, 70.0, palm), output),
                  Gesture::Three)
            << "palm at " << palm;
    }
}

// ---------------------------------------------------------------- finger counting matrix

// (fingers, finger width px, extra finger length px, spread degrees)
using HandParams = std::tuple<int, int, int, double>;

class FingerCountTest : public ::testing::TestWithParam<HandParams> {};

TEST_P(FingerCountTest, CountsFingers) {
    const auto [fingers, width, length, spread] = GetParam();
    auto hand_detector = std::make_shared<HandDetector>(kSkinLower, kSkinUpper);
    ConvexityDefectsDetection detector(rclcpp::get_logger("test"), hand_detector);

    cv::Mat output;
    const Gesture gesture =
        detector.gestureDetection(makeHand(fingers, width, length, spread), output);

    EXPECT_EQ(static_cast<int>(gesture), fingers);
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
