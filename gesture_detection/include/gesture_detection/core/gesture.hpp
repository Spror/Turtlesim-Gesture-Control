#pragma once

namespace gesture_detection::core {

// Gesture recognised in a frame. The numeric value is the number of raised fingers.
enum class Gesture {
    No_gesture = 0,
    One = 1,
    Two = 2,
    Three = 3,
    Four = 4,
    Five = 5
};

}  // namespace gesture_detection::core
