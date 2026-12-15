#include "gesture_teleop/gesture_to_twist.hpp"

namespace gesture_teleop {

geometry_msgs::msg::Twist toTwist(const gesture_interfaces::msg::Gesture& gesture,
                                  const double linear_speed,
                                  const double angular_speed) {
    geometry_msgs::msg::Twist twist;  // all zeros = stop
    if (!gesture.hand_detected) {
        return twist;
    }

    switch (gesture.fingers) {
        case 1:
            twist.linear.x = linear_speed;
            break;
        case 2:
            twist.angular.z = angular_speed;
            break;
        case 3:
            twist.angular.z = -angular_speed;
            break;
        case 4:
            twist.linear.x = -linear_speed;
            break;
        default:  // 0 (fist), 5 (open palm) or out of range
            break;
    }
    return twist;
}

bool isStop(const gesture_interfaces::msg::Gesture& gesture) {
    return toTwist(gesture, 1.0, 1.0) == geometry_msgs::msg::Twist{};
}

}  // namespace gesture_teleop
