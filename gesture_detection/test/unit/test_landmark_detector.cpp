#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include "gesture_detection/core/landmark_detector.hpp"
#include "test_utils.hpp"

using namespace gesture_detection::core;

namespace {

cv::Mat loadPhoto(const std::string& name) {
    cv::Mat photo = cv::imread(std::string(TEST_DATA_DIRECTORY) + "/" + name);
    EXPECT_FALSE(photo.empty()) << name;
    return photo;
}

class LandmarkDetectorTest : public ::testing::Test {
protected:
    void expectFingers(const cv::Mat& frame, int fingers) {
        const auto result = detector_.detect(frame);
        EXPECT_TRUE(result.hand_detected);
        EXPECT_EQ(static_cast<int>(result.gesture), fingers);
    }

    LandmarkDetector detector_{MODEL_DIRECTORY};
};

}  // namespace

TEST(LandmarkDetector, MissingModelsThrow) {
    EXPECT_THROW(LandmarkDetector("/does/not/exist"), cv::Exception);
}

TEST_F(LandmarkDetectorTest, CountsFingersInPhotos) {
    // Independent photos, so this also covers losing one hand and finding the next
    const std::pair<const char*, int> photos[] = {{"fist.jpg", 0},
                                                  {"pointing_up.jpg", 1},
                                                  {"pointing_up_rotated.jpg", 1},
                                                  {"thumb_up.jpg", 0},  // a thumb alone
                                                  {"victory.jpg", 2}};
    for (const auto& [name, fingers] : photos) {
        SCOPED_TRACE(name);
        detector_.detect(cv::Mat());  // forget the previous hand
        expectFingers(loadPhoto(name), fingers);
    }
}

TEST_F(LandmarkDetectorTest, CountsFingersAtAnyRotation) {
    cv::Mat photo = loadPhoto("victory.jpg");
    for (int quarter = 0; quarter < 4; ++quarter) {
        SCOPED_TRACE(quarter);
        detector_.detect(cv::Mat());
        expectFingers(photo, 2);
        cv::rotate(photo, photo, cv::ROTATE_90_CLOCKWISE);
    }
}

TEST_F(LandmarkDetectorTest, FollowsTheHandBetweenFrames) {
    const cv::Mat photo = loadPhoto("victory.jpg");
    for (int shift = 0; shift <= 100; shift += 10) {
        SCOPED_TRACE(shift);
        cv::Mat frame(photo.rows, photo.cols + 100, CV_8UC3, cv::Scalar(180, 180, 180));
        photo.copyTo(frame(cv::Rect({shift, 0}, photo.size())));
        expectFingers(frame, 2);
    }
}

TEST_F(LandmarkDetectorTest, HandLeavingTheSceneIsReported) {
    const cv::Mat photo = loadPhoto("victory.jpg");
    expectFingers(photo, 2);

    const auto result = detector_.detect(cv::Mat(photo.size(), CV_8UC3, cv::Scalar::all(30)));
    EXPECT_FALSE(result.hand_detected);
    EXPECT_EQ(result.gesture, Gesture::NoGesture);

    expectFingers(photo, 2);
}

TEST_F(LandmarkDetectorTest, SkinColouredShapeIsNotAHand) {
    cv::Mat frame = test_utils::blankFrame();
    cv::ellipse(frame, {320, 240}, {120, 160}, 0, 0, 360, test_utils::kSkinBgr, cv::FILLED);
    EXPECT_FALSE(detector_.detect(frame).hand_detected);
}

TEST_F(LandmarkDetectorTest, EmptyAndTinyFramesGiveNoHand) {
    EXPECT_FALSE(detector_.detect(cv::Mat()).hand_detected);
    EXPECT_FALSE(detector_.detect(cv::Mat(1, 1, CV_8UC3, cv::Scalar::all(0))).hand_detected);
    EXPECT_FALSE(detector_.detect(cv::Mat(1, 640, CV_8UC3, cv::Scalar::all(0))).hand_detected);
}

TEST_F(LandmarkDetectorTest, DebugImageOnlyWhenRequested) {
    const cv::Mat photo = loadPhoto("victory.jpg");
    EXPECT_TRUE(detector_.detect(photo).debug_image.empty());

    const cv::Mat original = photo.clone();
    LandmarkDetector drawing(MODEL_DIRECTORY, /*draw_debug_image=*/true);
    const cv::Mat image = drawing.detect(photo).debug_image;
    ASSERT_EQ(image.size(), photo.size());
    EXPECT_GT(cv::norm(image, photo, cv::NORM_L1), 0);
    EXPECT_EQ(cv::norm(original, photo, cv::NORM_L1), 0);  // the frame itself is untouched
}
