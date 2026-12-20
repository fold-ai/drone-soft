cmake_minimum_required(VERSION 3.16)
project(cuas_radio)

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
find_package(cuas_onboard REQUIRED)

add_library(cuas_radio_lib src/radio_bridge_node.cpp)
target_include_directories(cuas_radio_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cuas_radio_lib rclcpp cuas_msgs cuas_onboard)
target_link_libraries(cuas_radio_lib cuas_core::cuas_core)

add_executable(radio_bridge_node src/radio_bridge_main.cpp)
target_link_libraries(radio_bridge_node cuas_radio_lib)

install(TARGETS cuas_radio_lib radio_bridge_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/sil_udp_emu.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_packed_track test/test_packed_track.cpp)
  target_link_libraries(test_packed_track cuas_core::cuas_core)
  target_include_directories(test_packed_track PRIVATE include)
  find_package(ament_cmake_pytest QUIET)
  if(ament_cmake_pytest_FOUND)
    ament_add_pytest_test(test_sil_udp_emu test/test_sil_udp_emu.py)
    ament_add_pytest_test(test_handoff_latency test/test_handoff_latency.py)
  endif()
endif()

ament_package()
