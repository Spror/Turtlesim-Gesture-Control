#include <gtest/gtest.h>
#include <vector>
#include "gesture_teleop/gesture_to_twist.hpp"

using geometry_msgs::msg::Twist;
using gesture_interfaces::msg::Gesture;
using gesture_teleop::toTwist;

namespace {

Gesture hand(uint8_t fingers) {
    Gesture g;
    g.hand_detected = true;
    g.fingers = fingers;
    return g;
}

bool isStop(const Twist& t) {
    return t.linear.x == 0.0 && t.linear.y == 0.0 && t.linear.z == 0.0 && t.angular.x == 0.0 &&
           t.angular.y == 0.0 && t.angular.z == 0.0;
}

}  // namespace

TEST(ToTwist, NoHandStops) {
    Gesture none;  // hand_detected = false
    EXPECT_TRUE(isStop(toTwist(none, 2.0, 1.5)));

    // A stale finger count without a hand must not move the robot
    none.fingers = 1;
    EXPECT_TRUE(isStop(toTwist(none, 2.0, 1.5)));
}

TEST(ToTwist, FistAndOpenPalmStop) {
    EXPECT_TRUE(isStop(toTwist(hand(0), 2.0, 1.5)));
    EXPECT_TRUE(isStop(toTwist(hand(Gesture::MAX_FINGERS), 2.0, 1.5)));
}

TEST(ToTwist, OutOfRangeCountStops) {
    EXPECT_TRUE(isStop(toTwist(hand(6), 2.0, 1.5)));
    EXPECT_TRUE(isStop(toTwist(hand(255), 2.0, 1.5)));
}

TEST(IsStop, MatchesTheMapping) {
    EXPECT_TRUE(gesture_teleop::isStop(Gesture{}));
    for (const uint8_t fingers : std::vector<uint8_t>{0, 5, 6}) {
        EXPECT_TRUE(gesture_teleop::isStop(hand(fingers))) << "fingers=" << int{fingers};
    }
    for (const uint8_t fingers : std::vector<uint8_t>{1, 2, 3, 4}) {
        EXPECT_FALSE(gesture_teleop::isStop(hand(fingers))) << "fingers=" << int{fingers};
    }
}

TEST(ToTwist, ForwardAndBackward) {
    const auto forward = toTwist(hand(1), 2.0, 1.5);
    EXPECT_DOUBLE_EQ(forward.linear.x, 2.0);
    EXPECT_DOUBLE_EQ(forward.angular.z, 0.0);

    const auto backward = toTwist(hand(4), 2.0, 1.5);
    EXPECT_DOUBLE_EQ(backward.linear.x, -2.0);
    EXPECT_DOUBLE_EQ(backward.angular.z, 0.0);
}

TEST(ToTwist, RotateLeftAndRight) {
    const auto left = toTwist(hand(2), 2.0, 1.5);
    EXPECT_DOUBLE_EQ(left.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(left.angular.z, 1.5);

    const auto right = toTwist(hand(3), 2.0, 1.5);
    EXPECT_DOUBLE_EQ(right.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(right.angular.z, -1.5);
}
