cmake_minimum_required(VERSION 3.16)
project(cuas_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake QUIET)
  if(launch_testing_ament_cmake_FOUND)
    add_launch_test(test/test_sil.py TARGET test_sil TIMEOUT 60)
  endif()
endif()

ament_package()
