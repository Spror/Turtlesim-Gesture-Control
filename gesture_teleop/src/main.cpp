#include <exception>
#include <memory>
#include "gesture_teleop/gesture_to_twist_node.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<gesture_teleop::GestureToTwistNode>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("gesture_to_twist"), "%s", e.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}
