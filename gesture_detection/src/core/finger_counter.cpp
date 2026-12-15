#include "gesture_detection/core/finger_counter.hpp"

#include <array>
#include <cstddef>
#include <opencv2/core.hpp>

namespace gesture_detection::core {

namespace {

constexpr std::size_t kWrist = 0;
constexpr std::size_t kThumbBase = 2;
constexpr std::size_t kThumbTip = 4;
constexpr std::size_t kPinkyBase = 17;

struct Finger {
    std::size_t middle_joint;
    std::size_t tip;
};
constexpr std::array<Finger, 4> kFingers = {{{6, 8}, {10, 12}, {14, 16}, {18, 20}}};

// Both chosen on labelled photos (HaGRID dataset), between the values of raised and folded fingers
constexpr double kMinFingerRatio = 1.1;
constexpr double kMinThumbRatio = 1.2;

}  // namespace

int countRaisedFingers(const WorldLandmarks& landmarks) {
    const auto distance = [&landmarks](const std::size_t a, const std::size_t b) {
        return cv::norm(landmarks[a] - landmarks[b]);
    };

    int count = 0;
    // A folded finger brings its tip back towards the wrist
    for (const auto& finger : kFingers) {
        if (distance(finger.tip, kWrist) >
            kMinFingerRatio * distance(finger.middle_joint, kWrist)) {
            ++count;
        }
    }
    // A folded thumb lies across the palm, towards the pinky. A thumb alone is not counted:
    // it often sticks out of a fist, which must stay a stop gesture.
    if (count > 0 &&
        distance(kThumbTip, kPinkyBase) > kMinThumbRatio * distance(kThumbBase, kPinkyBase)) {
        ++count;
    }
    return count;
}

}  // namespace gesture_detection::core
