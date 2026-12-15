#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include "gesture_detection/core/hand_region.hpp"

using namespace gesture_detection::core;

namespace {

void expectNear(const cv::Point2f& actual, const cv::Point2f& expected) {
    EXPECT_NEAR(actual.x, expected.x, 0.01);
    EXPECT_NEAR(actual.y, expected.y, 0.01);
}

cv::Point2f mapCropPoint(const HandRegion& region, float x, float y) {
    const cv::Vec2f point = cropToImage(region, 224) * cv::Vec3f(x, y, 1.0F);
    return {point[0], point[1]};
}

}  // namespace

TEST(HandRegion, UprightPalmGivesUnrotatedRegionShiftedToTheFingers) {
    const auto region = regionFromPalm({{100, 100, 50, 50}, {125, 150}, {125, 100}, 1.0F});
    EXPECT_NEAR(region.rotation, 0.0, 1e-5);
    EXPECT_NEAR(region.size, 130.0, 0.01);
    expectNear(region.center, {125, 100});
}

TEST(HandRegion, PalmPointingRightIsTurnedByAQuarter) {
    const auto region = regionFromPalm({{100, 100, 50, 50}, {100, 125}, {150, 125}, 1.0F});
    EXPECT_NEAR(region.rotation, CV_PI / 2, 1e-5);
    expectNear(region.center, {150, 125});
}

TEST(HandRegion, CropTopPointsWhereTheFingersPoint) {
    const HandRegion region{{300, 200}, 100.0F, static_cast<float>(CV_PI / 2)};
    expectNear(mapCropPoint(region, 112, 112), {300, 200});
    expectNear(mapCropPoint(region, 112, 0), {350, 200});
    expectNear(mapCropPoint(region, 0, 112), {300, 150});
}

TEST(HandRegion, LandmarkRegionTurnsWithTheHand) {
    // Wrist at the bottom, the other joints spread above it
    ImageLandmarks upright;
    for (std::size_t i = 0; i < upright.size(); ++i) {
        const auto finger = static_cast<float>(i == 0 ? 2 : (i - 1) / 4);
        const auto joint = static_cast<float>(i == 0 ? 0 : (i - 1) % 4 + 2);
        upright[i] = {20.0F * (finger - 2.0F), -20.0F * joint};
    }
    ImageLandmarks turned;  // a quarter clockwise
    for (std::size_t i = 0; i < upright.size(); ++i) {
        turned[i] = {-upright[i].y, upright[i].x};
    }

    const auto a = regionFromLandmarks(upright);
    const auto b = regionFromLandmarks(turned);
    EXPECT_NEAR(a.size, b.size, 0.01);
    EXPECT_NEAR(b.rotation - a.rotation, CV_PI / 2, 1e-4);
    expectNear(b.center, {-a.center.y, a.center.x});
}
