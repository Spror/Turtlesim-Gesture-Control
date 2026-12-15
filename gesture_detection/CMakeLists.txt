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
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(gesture_interfaces REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core dnn imgproc imgcodecs highgui videoio)

# Shared warning flags for every target of this package
add_library(${PROJECT_NAME}_warnings INTERFACE)
target_compile_options(${PROJECT_NAME}_warnings INTERFACE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

# ---------------------------------------------------------------------------
# Core library: detection algorithms, OpenCV only (no ROS)
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}_core
  src/core/camera_control.cpp
  src/core/color_bounds.cpp
  src/core/frame_grabber.cpp
  src/core/hand_detector.cpp
  src/core/point_utils.cpp
  src/core/region_of_interest.cpp
  src/core/convexity_defects_detector.cpp
  src/core/hand_region.cpp
  src/core/palm_detector.cpp
  src/core/hand_landmark_model.cpp
  src/core/finger_counter.cpp
  src/core/landmark_detector.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}_core
  PUBLIC ${OpenCV_LIBS} Threads::Threads
  PRIVATE $<BUILD_INTERFACE:${PROJECT_NAME}_warnings>
)

# ---------------------------------------------------------------------------
# ROS node library + executable
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}_ros src/gesture_detection_node.cpp)
target_link_libraries(${PROJECT_NAME}_ros
  PUBLIC
    ${PROJECT_NAME}_core
    rclcpp::rclcpp
    ${rcl_interfaces_TARGETS}
    ${gesture_interfaces_TARGETS}
  PRIVATE
    ament_index_cpp::ament_index_cpp
    $<BUILD_INTERFACE:${PROJECT_NAME}_warnings>
)

add_executable(${PROJECT_NAME}_node src/main.cpp)
target_link_libraries(${PROJECT_NAME}_node PRIVATE ${PROJECT_NAME}_ros ${PROJECT_NAME}_warnings)
# `ros2 run gesture_detection gesture_detection`
set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME ${PROJECT_NAME})

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_ros
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# `ros2 run gesture_detection camera_filter.py`
install(
  PROGRAMS scripts/camera_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config models
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.py" EXCLUDE
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(ament_index_cpp rclcpp rcl_interfaces gesture_interfaces OpenCV Threads)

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
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # Unit tests: core library only, no ROS
  foreach(test_name
      test_point_utils
      test_color_bounds
      test_region_of_interest
      test_hand_detector
      test_convexity_defects
      test_camera_control
      test_frame_grabber
      test_hand_region
      test_finger_counter
      test_landmark_detector)
    ament_add_gtest(${test_name} test/unit/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME}_core)
    target_include_directories(${test_name} PRIVATE test)
  endforeach()
  target_compile_definitions(test_landmark_detector PRIVATE
    MODEL_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/models"
    TEST_DATA_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/test/data")

  # Integration tests: the ROS node, needs rclcpp::init() so it brings its own main()
  ament_add_gtest(test_gesture_detection_node test/integration/test_gesture_detection_node.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    TIMEOUT 120)
  target_link_libraries(test_gesture_detection_node ${PROJECT_NAME}_ros)
  target_include_directories(test_gesture_detection_node PRIVATE test)

  # Runs the real executable to check main()'s error handling and exit codes
  ament_add_gtest(test_main_executable test/integration/test_main_executable.cpp TIMEOUT 120)
  target_compile_definitions(test_main_executable PRIVATE
    GESTURE_DETECTION_EXECUTABLE="$<TARGET_FILE:${PROJECT_NAME}_node>")
  add_dependencies(test_main_executable ${PROJECT_NAME}_node)
endif()

ament_package()
