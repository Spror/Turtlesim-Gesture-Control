#pragma once

#include "gesture_detection/core/hand_landmark_model.hpp"

namespace gesture_detection::core {

// The number of raised fingers, 0 to 5; a thumb counts only next to another raised finger.
// Compares distances within the hand,
// so the hand may be turned any way and be at any distance from the camera.
int countRaisedFingers(const WorldLandmarks& landmarks);

}  // namespace gesture_detection::core
