#include "gesture_teleop/gesture_filter.hpp"

#include "gesture_teleop/gesture_to_twist.hpp"

namespace gesture_teleop {

using gesture_interfaces::msg::Gesture;

GestureFilter::GestureFilter(const int confirmation_frames)
    : confirmation_frames_(confirmation_frames) {}

Gesture GestureFilter::update(const Gesture& gesture) {
    if (isStop(gesture)) {
        reset();
        accepted_ = gesture;
        return accepted_;
    }

    // Moving gestures always have a hand, so the finger count identifies them
    if (candidate_frames_ == 0 || gesture.fingers != candidate_.fingers) {
        candidate_frames_ = 0;
        candidate_ = gesture;
    }
    if (candidate_frames_ < confirmation_frames_) {
        ++candidate_frames_;
    }
    if (candidate_frames_ >= confirmation_frames_) {
        accepted_ = gesture;
    }
    return accepted_;
}

void GestureFilter::reset() {
    accepted_ = Gesture{};
    candidate_ = Gesture{};
    candidate_frames_ = 0;
}

void GestureFilter::setConfirmationFrames(const int confirmation_frames) {
    confirmation_frames_ = confirmation_frames;
}

}  // namespace gesture_teleop
