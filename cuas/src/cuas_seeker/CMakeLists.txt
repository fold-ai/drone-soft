cmake_minimum_required(VERSION 3.16)
project(cuas_seeker)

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
find_package(cuas_vision REQUIRED)
find_package(cuas_onboard REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_library(cuas_seeker_lib
  src/mock_seeker_node.cpp
  src/vision_node.cpp
  src/synthetic_camera_node.cpp
)
target_include_directories(cuas_seeker_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cuas_seeker_lib rclcpp cuas_msgs cuas_onboard sensor_msgs ament_index_cpp)
target_link_libraries(cuas_seeker_lib cuas_core::cuas_core cuas_vision::cuas_vision ${OpenCV_LIBS})

add_executable(mock_seeker_node src/mock_seeker_main.cpp)
target_link_libraries(mock_seeker_node cuas_seeker_lib)

add_executable(vision_node src/vision_main.cpp)
target_link_libraries(vision_node cuas_seeker_lib)

add_executable(synthetic_camera_node src/synthetic_camera_main.cpp)
target_link_libraries(synthetic_camera_node cuas_seeker_lib)

install(TARGETS cuas_seeker_lib mock_seeker_node vision_node synthetic_camera_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mock_seeker test/test_mock_seeker.cpp TIMEOUT 30
    ENV ROS_DOMAIN_ID=81)
  target_link_libraries(test_mock_seeker cuas_seeker_lib)
  ament_target_dependencies(test_mock_seeker rclcpp cuas_msgs)
  ament_add_gtest(test_virtual_camera test/test_virtual_camera.cpp TIMEOUT 30
    ENV ROS_DOMAIN_ID=82)
  target_link_libraries(test_virtual_camera cuas_seeker_lib)
  ament_target_dependencies(test_virtual_camera rclcpp cuas_msgs sensor_msgs)
endif()

ament_package()
