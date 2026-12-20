cmake_minimum_required(VERSION 3.16)
project(cuas_ground)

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

add_library(cuas_ground_ingest
  src/asterix.cpp
  src/json_plots.cpp
  src/radar_ingest.cpp
  src/sil_radar.cpp
)
target_include_directories(cuas_ground_ingest PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(cuas_ground_ingest PUBLIC cuas_core::cuas_core)

add_library(cuas_ground_logic
  src/designation_gate.cpp
  src/radar_source.cpp
  src/sil_asterix.cpp
  src/station.cpp
  src/imm_ekf.cpp
  src/tracker.cpp
  src/cop_api.cpp
)
target_include_directories(cuas_ground_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(cuas_ground_logic PUBLIC cuas_core::cuas_core cuas_ground_ingest)

add_library(cuas_ground_lib src/ground_node.cpp)
target_include_directories(cuas_ground_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cuas_ground_lib rclcpp cuas_msgs)
target_link_libraries(cuas_ground_lib cuas_ground_logic cuas_ground_ingest)

add_executable(ground_node src/ground_main.cpp)
target_link_libraries(ground_node cuas_ground_lib)

add_executable(sil_asterix_udp src/sil_asterix_udp_main.cpp)
target_link_libraries(sil_asterix_udp cuas_ground_logic)

install(TARGETS cuas_ground_ingest cuas_ground_logic cuas_ground_lib ground_node sil_asterix_udp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY layouts DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_designation_gate test/test_designation_gate.cpp)
  target_link_libraries(test_designation_gate cuas_ground_logic)
  ament_add_gtest(test_abort test/test_abort.cpp)
  target_link_libraries(test_abort cuas_ground_logic)
  ament_add_gtest(test_radar_ingest test/test_radar_ingest.cpp)
  target_link_libraries(test_radar_ingest cuas_ground_ingest)
  ament_add_gtest(test_imm_tracker test/test_imm_tracker.cpp)
  target_link_libraries(test_imm_tracker cuas_ground_logic)
  ament_add_gtest(test_cop_api test/test_cop_api.cpp)
  target_link_libraries(test_cop_api cuas_ground_logic)
endif()

ament_package()
