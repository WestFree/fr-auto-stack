cmake_minimum_required(VERSION 3.16)
project(fr5_tool_do_bridge_test)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(fairino_msgs REQUIRED)

enable_testing()
add_executable(tool_do_bridge_test pulse_bridge.cpp)
target_compile_features(tool_do_bridge_test PRIVATE cxx_std_17)
target_include_directories(tool_do_bridge_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/..")
ament_target_dependencies(tool_do_bridge_test rclcpp fairino_msgs)
add_test(NAME tool_do_bridge COMMAND tool_do_bridge_test)
set_tests_properties(tool_do_bridge PROPERTIES TIMEOUT 10)
