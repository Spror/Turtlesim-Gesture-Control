#pragma once

#include <gesture_interfaces/msg/gesture.hpp>

namespace gesture_teleop {

// Debounces gestures so that a single misread frame does not move the robot.
// A moving gesture is accepted after `confirmation_frames` identical frames in a row; until
// then the previously accepted gesture stays in effect. Stop gestures are accepted at once.
class GestureFilter {
public:
    explicit GestureFilter(int confirmation_frames);

    // Feeds the gesture of the next frame and returns the accepted one.
    gesture_interfaces::msg::Gesture update(const gesture_interfaces::msg::Gesture& gesture);

    // Forgets everything seen so far; the accepted gesture becomes "no hand".
    void reset();

    void setConfirmationFrames(int confirmation_frames);

private:
    int confirmation_frames_;
    gesture_interfaces::msg::Gesture accepted_;
    gesture_interfaces::msg::Gesture candidate_;
    int candidate_frames_ = 0;  // how many frames in a row showed `candidate_`
};

}  // namespace gesture_teleop
