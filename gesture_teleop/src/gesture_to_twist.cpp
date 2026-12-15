#include "gesture_teleop/gesture_to_twist.hpp"

namespace gesture_teleop {

geometry_msgs::msg::Twist toTwist(const gesture_interfaces::msg::Gesture& gesture,
                                  const double linearSpeed,
                                  const double angularSpeed) {
    geometry_msgs::msg::Twist twist;  // all zeros = stop
    if (!gesture.hand_detected) {
        return twist;
    }

    switch (gesture.fingers) {
        case 1:
            twist.linear.x = linearSpeed;
            break;
        case 2:
            twist.angular.z = angularSpeed;
            break;
        case 3:
            twist.angular.z = -angularSpeed;
            break;
        case 4:
            twist.linear.x = -linearSpeed;
            break;
        default:  // 0 (fist), 5 (open palm) or out of range
            break;
    }
    return twist;
}

}  // namespace gesture_teleop
