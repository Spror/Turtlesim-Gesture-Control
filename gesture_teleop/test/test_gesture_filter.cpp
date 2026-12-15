#include <gtest/gtest.h>
#include <vector>
#include "gesture_teleop/gesture_filter.hpp"

using gesture_interfaces::msg::Gesture;
using gesture_teleop::GestureFilter;

namespace {

Gesture hand(int fingers) {
    Gesture g;
    g.hand_detected = true;
    g.fingers = static_cast<uint8_t>(fingers);
    return g;
}

// Feeds one frame per finger count and returns the accepted count after each of them.
std::vector<int> feed(GestureFilter& filter, const std::vector<int>& frames) {
    std::vector<int> accepted;
    for (const int fingers : frames) {
        accepted.push_back(filter.update(hand(fingers)).fingers);
    }
    return accepted;
}

}  // namespace

TEST(GestureFilter, MovingGestureNeedsConfirmation) {
    GestureFilter filter(3);
    EXPECT_FALSE(filter.update(hand(1)).hand_detected);
    EXPECT_FALSE(filter.update(hand(1)).hand_detected);
    EXPECT_EQ(filter.update(hand(1)), hand(1));
}

TEST(GestureFilter, SingleMisreadFrameIsIgnored) {
    GestureFilter filter(3);
    EXPECT_EQ(feed(filter, {1, 1, 1, 2, 1, 3, 3, 1}), (std::vector<int>{0, 0, 1, 1, 1, 1, 1, 1}));
}

TEST(GestureFilter, SwitchesAfterConfirmation) {
    GestureFilter filter(3);
    EXPECT_EQ(feed(filter, {1, 1, 1, 2, 2, 2}), (std::vector<int>{0, 0, 1, 1, 1, 2}));
}

TEST(GestureFilter, OpeningTheHandSkipsIntermediateCounts) {
    GestureFilter filter(3);
    EXPECT_EQ(feed(filter, {0, 1, 2, 3, 4, 4, 4}), (std::vector<int>{0, 0, 0, 0, 0, 0, 4}));
}

TEST(GestureFilter, StopGesturesAreImmediate) {
    const Gesture no_hand;
    for (const auto& stop : {no_hand, hand(0), hand(5), hand(6)}) {
        GestureFilter filter(3);
        feed(filter, {1, 1, 1});
        EXPECT_EQ(filter.update(stop), stop) << "fingers=" << int{stop.fingers};
    }
}

TEST(GestureFilter, MovingAgainAfterStopNeedsConfirmation) {
    GestureFilter filter(3);
    EXPECT_EQ(feed(filter, {1, 1, 1, 0, 1, 1, 1}), (std::vector<int>{0, 0, 1, 0, 0, 0, 1}));
}

TEST(GestureFilter, OneFrameDisablesFiltering) {
    GestureFilter filter(1);
    EXPECT_EQ(feed(filter, {1, 2, 3}), (std::vector<int>{1, 2, 3}));
}

TEST(GestureFilter, ResetForgetsAcceptedAndPendingGestures) {
    GestureFilter filter(3);
    feed(filter, {1, 1, 1, 2, 2});
    filter.reset();
    EXPECT_FALSE(filter.update(hand(2)).hand_detected);
}

TEST(GestureFilter, ConfirmationFramesCanChange) {
    GestureFilter filter(3);
    filter.setConfirmationFrames(2);
    EXPECT_EQ(feed(filter, {1, 1}), (std::vector<int>{0, 1}));
}
