#include <exception>
#include "gesture_detection/GestureToTwist.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<GestureToTwist>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("gesture_to_twist"), "%s", e.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}
