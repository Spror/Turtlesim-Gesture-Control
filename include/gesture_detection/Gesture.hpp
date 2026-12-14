#pragma once

// Gesture recognised in a frame. The numeric value is the number of raised
// fingers and is what the gesture_detection node publishes on `gesture_topic`.
enum class Gesture {
    No_gesture = 0,
    One = 1,
    Two = 2,
    Three = 3,
    Four = 4,
    Five = 5
};
