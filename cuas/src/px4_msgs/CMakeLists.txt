cmake_minimum_required(VERSION 3.8)
project(px4_msgs)

# Vendored subset of PX4/px4_msgs (main / 1.17.x) for uXRCE-DDS Offboard.
# Overlay with the full PX4/px4_msgs package of the matching firmware if you
# already build one in this workspace.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/OffboardControlMode.msg"
  "msg/TrajectorySetpoint.msg"
  "msg/VehicleAttitude.msg"
  "msg/VehicleCommand.msg"
  "msg/VehicleLocalPosition.msg"
  "msg/VehicleStatus.msg"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
