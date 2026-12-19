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

add_library(cuas_ground_lib src/ground_node.cpp)
target_include_directories(cuas_ground_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cuas_ground_lib rclcpp cuas_msgs)
target_link_libraries(cuas_ground_lib cuas_core::cuas_core)

add_executable(ground_node src/ground_main.cpp)
target_link_libraries(ground_node cuas_ground_lib)

install(TARGETS cuas_ground_lib ground_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_package()
