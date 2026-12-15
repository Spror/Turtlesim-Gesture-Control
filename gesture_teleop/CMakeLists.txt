cmake_minimum_required(VERSION 3.16)
project(gesture_teleop LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gesture_interfaces REQUIRED)

add_library(${PROJECT_NAME}_warnings INTERFACE)
target_compile_options(${PROJECT_NAME}_warnings INTERFACE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>
)

# ---------------------------------------------------------------------------
# Library: gesture -> Twist mapping + node
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}_lib
  src/gesture_filter.cpp
  src/gesture_to_twist.cpp
  src/gesture_to_twist_node.cpp
)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}_lib
  PUBLIC
    rclcpp::rclcpp
    ${rcl_interfaces_TARGETS}
    ${geometry_msgs_TARGETS}
    ${gesture_interfaces_TARGETS}
  PRIVATE $<BUILD_INTERFACE:${PROJECT_NAME}_warnings>
)

add_executable(gesture_to_twist src/main.cpp)
target_link_libraries(gesture_to_twist PRIVATE ${PROJECT_NAME}_lib ${PROJECT_NAME}_warnings)

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS gesture_to_twist
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rcl_interfaces geometry_msgs gesture_interfaces)

# ---------------------------------------------------------------------------
# Tests / linters
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_gesture_to_twist test/test_gesture_to_twist.cpp)
  target_link_libraries(test_gesture_to_twist ${PROJECT_NAME}_lib)

  ament_add_gtest(test_gesture_filter test/test_gesture_filter.cpp)
  target_link_libraries(test_gesture_filter ${PROJECT_NAME}_lib)

  # Needs rclcpp::init(), so it brings its own main()
  ament_add_gtest(test_gesture_to_twist_node test/test_gesture_to_twist_node.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    TIMEOUT 120)
  target_link_libraries(test_gesture_to_twist_node ${PROJECT_NAME}_lib)
endif()

ament_package()
