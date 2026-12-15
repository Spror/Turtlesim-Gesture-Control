#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include "gesture_detection/core/finger_counter.hpp"

using namespace gesture_detection::core;

namespace {

// A simple upright right hand in metres, thumb first in `raised`
WorldLandmarks makeLandmarks(const std::array<bool, 5>& raised) {
    WorldLandmarks hand;
    hand[0] = {0.0F, 0.0F, 0.0F};
    hand[1] = {-0.02F, -0.02F, 0.0F};
    hand[2] = {-0.04F, -0.04F, 0.0F};
    hand[3] = raised[0] ? cv::Point3f(-0.06F, -0.06F, 0.0F) : cv::Point3f(-0.02F, -0.05F, 0.0F);
    hand[4] = raised[0] ? cv::Point3f(-0.08F, -0.07F, 0.0F) : cv::Point3f(0.0F, -0.06F, 0.0F);
    for (std::size_t finger = 0; finger < 4; ++finger) {
        const float x = -0.03F + 0.02F * static_cast<float>(finger);
        const std::size_t base = 5 + 4 * finger;
        const bool up = raised[finger + 1];
        hand[base] = {x, -0.08F, 0.0F};
        hand[base + 1] = {x, -0.11F, 0.0F};
        hand[base + 2] = {x, up ? -0.13F : -0.09F, up ? 0.0F : -0.02F};
        hand[base + 3] = {x, up ? -0.15F : -0.07F, up ? 0.0F : -0.02F};
    }
    return hand;
}

}  // namespace

TEST(FingerCounter, CountsEveryCombinationOfRaisedFingers) {
    for (int bits = 0; bits < 32; ++bits) {
        std::array<bool, 5> raised{};
        int fingers = 0;
        for (std::size_t i = 0; i < raised.size(); ++i) {
            raised[i] = ((bits >> i) & 1) != 0;
            fingers += raised[i] ? 1 : 0;
        }
        const bool thumb_alone = raised[0] && fingers == 1;
        EXPECT_EQ(countRaisedFingers(makeLandmarks(raised)), thumb_alone ? 0 : fingers)
            << "raised fingers (bit 0: thumb): " << bits;
    }
}

TEST(FingerCounter, TurningTheHandDoesNotMatter) {
    const auto upright = makeLandmarks({true, true, false, true, false});
    for (int degrees = 0; degrees < 360; degrees += 30) {
        const auto angle = static_cast<float>(degrees * CV_PI / 180.0);
        WorldLandmarks turned;
        for (std::size_t i = 0; i < upright.size(); ++i) {
            const auto& p = upright[i];
            turned[i] = {std::cos(angle) * p.x - std::sin(angle) * p.y,
                         std::sin(angle) * p.x + std::cos(angle) * p.y, p.z};
        }
        EXPECT_EQ(countRaisedFingers(turned), 3) << degrees << " degrees";
    }
}
