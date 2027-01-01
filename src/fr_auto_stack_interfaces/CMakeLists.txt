cmake_minimum_required(VERSION 3.8)
project(fr_auto_stack_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DetectedObject.msg"
  "msg/DetectedObjectArray.msg"
  "msg/TrayDetection.msg"
  "msg/Placement.msg"
  "msg/PackingPlan.msg"
  "action/RunStackTask.action"
  DEPENDENCIES action_msgs geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 以下配置跳过版权声明检查
  # 当所有源文件都添加版权和许可证声明后，可注释掉该行
  set(ament_cmake_copyright_FOUND TRUE)
  # 以下配置跳过 cpplint 检查（该检查只在 Git 仓库中生效）
  # 当包位于 Git 仓库且所有源文件都添加版权和许可证声明后，可注释掉该行
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
