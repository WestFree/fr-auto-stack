cmake_minimum_required(VERSION 3.8)
project(fr_auto_stack_scene)

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(ompl REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(srdfdom REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(urdf REQUIRED)

add_executable(bottle_scene src/bottle_scene.cpp)
target_compile_features(bottle_scene PUBLIC cxx_std_17)
target_include_directories(bottle_scene PUBLIC ${OMPL_INCLUDE_DIRS})
target_link_libraries(bottle_scene ompl::ompl)
ament_target_dependencies(
  bottle_scene moveit_core moveit_msgs ompl rclcpp sensor_msgs srdfdom
  trajectory_msgs urdf)
install(TARGETS bottle_scene DESTINATION lib/${PROJECT_NAME})

ament_package()
