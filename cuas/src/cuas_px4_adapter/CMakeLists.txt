cmake_minimum_required(VERSION 3.16)
project(cuas_px4_adapter)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cuas_msgs REQUIRED)
find_package(cuas_core REQUIRED)
find_package(px4_msgs REQUIRED)

add_library(cuas_px4_adapter_lib
  src/offboard_sink.cpp
  src/canister_node.cpp
  src/offboard_map.cpp
  src/uxrce_adapter.cpp
  src/sitl_mock.cpp
)
target_include_directories(cuas_px4_adapter_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cuas_px4_adapter_lib rclcpp cuas_msgs px4_msgs)
target_link_libraries(cuas_px4_adapter_lib cuas_core::cuas_core)

add_executable(px4_offboard_sink src/offboard_sink_main.cpp)
target_link_libraries(px4_offboard_sink cuas_px4_adapter_lib)

add_executable(canister_node src/canister_main.cpp)
target_link_libraries(canister_node cuas_px4_adapter_lib)

add_executable(px4_uxrce_adapter src/uxrce_adapter_main.cpp)
target_link_libraries(px4_uxrce_adapter cuas_px4_adapter_lib)

add_executable(px4_sitl_mock src/sitl_mock_main.cpp)
target_link_libraries(px4_sitl_mock cuas_px4_adapter_lib)

install(TARGETS
  cuas_px4_adapter_lib
  px4_offboard_sink
  canister_node
  px4_uxrce_adapter
  px4_sitl_mock
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp cuas_msgs px4_msgs cuas_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_offboard_map test/test_offboard_map.cpp)
  target_link_libraries(test_offboard_map cuas_px4_adapter_lib)
  ament_target_dependencies(test_offboard_map rclcpp cuas_msgs px4_msgs)
  ament_add_gtest(test_offboard_sink test/test_offboard_sink.cpp TIMEOUT 30
    ENV ROS_DOMAIN_ID=83)
  target_link_libraries(test_offboard_sink cuas_px4_adapter_lib)
  ament_target_dependencies(test_offboard_sink rclcpp cuas_msgs)
  ament_add_gtest(test_canister_node test/test_canister_node.cpp TIMEOUT 30
    ENV ROS_DOMAIN_ID=84)
  target_link_libraries(test_canister_node cuas_px4_adapter_lib)
  ament_target_dependencies(test_canister_node rclcpp cuas_msgs)
endif()

ament_package()
