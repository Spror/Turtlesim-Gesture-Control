cmake_minimum_required(VERSION 3.16)
project(gesture_detection LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

# Lets clangd / clang-tidy see the real compile flags
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# colcon build --cmake-args -DENABLE_COVERAGE=ON  (then: colcon test, gcovr)
option(ENABLE_COVERAGE "Instrument the code for gcov coverage reports" OFF)
if(ENABLE_COVERAGE)
  add_compile_options(--coverage -O0 -g)
  add_link_options(--coverage)
endif()

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio)

# ---------------------------------------------------------------------------
# Library: all detection logic, so it can be unit-tested and reused
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}_lib
  src/CameraControl.cpp
  src/HandDetector.cpp
  src/PointUtils.cpp
  src/ConvexityDefectsDetection.cpp
  src/GestureDetection.cpp
)

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME}_lib PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${OpenCV_LIBS}
)

target_compile_options(${PROJECT_NAME}_lib PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

# ---------------------------------------------------------------------------
# Node executable
# ---------------------------------------------------------------------------
add_executable(${PROJECT_NAME}_node src/main.cpp)
target_link_libraries(${PROJECT_NAME}_node PRIVATE ${PROJECT_NAME}_lib)
target_compile_options(${PROJECT_NAME}_node PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)
# Keep the existing `ros2 run gesture_detection gesture_detection` command
set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME ${PROJECT_NAME})

# ---------------------------------------------------------------------------
# Gesture -> geometry_msgs/Twist bridge (no OpenCV dependency)
# ---------------------------------------------------------------------------
add_library(gesture_to_twist_lib src/GestureToTwist.cpp)
target_include_directories(gesture_to_twist_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(gesture_to_twist_lib PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
)
target_compile_options(gesture_to_twist_lib PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

add_executable(gesture_to_twist src/gesture_to_twist_main.cpp)
target_link_libraries(gesture_to_twist PRIVATE gesture_to_twist_lib)
target_compile_options(gesture_to_twist PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}_lib gesture_to_twist_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS ${PROJECT_NAME}_node gesture_to_twist
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp std_msgs geometry_msgs OpenCV)

# ---------------------------------------------------------------------------
# Tests / linters
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Skip until license headers are added to every source file
  set(ament_cmake_copyright_FOUND TRUE)
  # Skip until the code is formatted to ROS style
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  # The package lives at the repo root, so an in-repo `colcon build` puts generated
  # .cmake files under build/ and install/; lint only our own CMakeLists.txt.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_lint_cmake)
  ament_lint_auto_find_test_dependencies()

  ament_lint_cmake(${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt)

  find_package(ament_cmake_gtest REQUIRED)

  foreach(test_name
      test_point_utils
      test_hand_detector
      test_convexity_defects
      test_camera_control)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME}_lib)
  endforeach()

  # Needs rclcpp::init(), so it brings its own main()
  ament_add_gtest(test_gesture_detection_node test/test_gesture_detection_node.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    TIMEOUT 120)
  target_link_libraries(test_gesture_detection_node ${PROJECT_NAME}_lib)

  ament_add_gtest(test_gesture_to_twist test/test_gesture_to_twist.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    TIMEOUT 120)
  target_link_libraries(test_gesture_to_twist gesture_to_twist_lib)

  # Runs the real executable to check main()'s error handling and exit codes
  ament_add_gtest(test_main_executable test/test_main_executable.cpp TIMEOUT 120)
  target_compile_definitions(test_main_executable PRIVATE
    GESTURE_DETECTION_EXECUTABLE="$<TARGET_FILE:${PROJECT_NAME}_node>")
  add_dependencies(test_main_executable ${PROJECT_NAME}_node)
endif()

ament_package()
