#include <gtest/gtest.h>
#include <sys/wait.h>
#include <array>
#include <cstdio>
#include <memory>
#include <string>

// Path to the node executable, injected by CMake
#ifndef GESTURE_DETECTION_EXECUTABLE
#error "GESTURE_DETECTION_EXECUTABLE must be defined"
#endif

namespace {

struct RunResult {
    int exit_code;
    std::string output;
};

// Runs the node with the given ROS arguments and captures stdout + stderr.
RunResult runNode(const std::string& ros_args) {
    const std::string cmd = std::string("timeout 20 '") + GESTURE_DETECTION_EXECUTABLE +
                            "' --ros-args " + ros_args + " 2>&1";
    std::unique_ptr<FILE, int (*)(FILE*)> pipe(popen(cmd.c_str(), "r"), pclose);
    if (!pipe) {
        return {-1, "popen failed"};
    }

    std::string output;
    std::array<char, 256> buffer{};
    while (fgets(buffer.data(), static_cast<int>(buffer.size()), pipe.get()) != nullptr) {
        output += buffer.data();
    }
    const int status = pclose(pipe.release());
    return {WIFEXITED(status) ? WEXITSTATUS(status) : -1, output};
}

}  // namespace

TEST(MainExecutable, InvalidParameterExitsWithErrorAndMessage) {
    const auto result = runNode("-p lower_bound:='[0, 0]' -p show_debug_windows:=false");
    EXPECT_EQ(result.exit_code, 1) << result.output;
    EXPECT_NE(result.output.find("[FATAL]"), std::string::npos) << result.output;
    EXPECT_NE(result.output.find("Invalid 'lower_bound' parameter"), std::string::npos)
        << result.output;
}

TEST(MainExecutable, MissingCameraExitsWithErrorAndMessage) {
    const auto result = runNode("-p camera_index:=99 -p show_debug_windows:=false");
    EXPECT_EQ(result.exit_code, 1) << result.output;
    EXPECT_NE(result.output.find("Camera opening failure"), std::string::npos) << result.output;
}
