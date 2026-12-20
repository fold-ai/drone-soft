cmake_minimum_required(VERSION 3.16)
project(cuas_onboard)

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
find_package(Eigen3 REQUIRED)

add_library(cuas_onboard_lib src/onboard_node.cpp src/payload_proxy.cpp src/mcu_inhibit_node.cpp)
target_include_directories(cuas_onboard_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cuas_onboard_lib rclcpp cuas_msgs)
target_link_libraries(cuas_onboard_lib cuas_core::cuas_core Eigen3::Eigen)

add_executable(onboard_node src/onboard_main.cpp)
target_link_libraries(onboard_node cuas_onboard_lib)

add_executable(payload_proxy_node src/payload_proxy_main.cpp)
target_link_libraries(payload_proxy_node cuas_onboard_lib)

add_executable(mcu_inhibit_node src/mcu_inhibit_main.cpp)
target_link_libraries(mcu_inhibit_node cuas_onboard_lib)

install(TARGETS cuas_onboard_lib onboard_node payload_proxy_node mcu_inhibit_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp cuas_msgs cuas_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_service test/test_arm_service.cpp)
  target_link_libraries(test_arm_service cuas_onboard_lib)
  ament_target_dependencies(test_arm_service rclcpp cuas_msgs)
  ament_add_gtest(test_payload_proxy_mcu test/test_payload_proxy_mcu.cpp)
  target_link_libraries(test_payload_proxy_mcu cuas_onboard_lib)
  ament_target_dependencies(test_payload_proxy_mcu rclcpp cuas_msgs)
endif()

ament_package()
