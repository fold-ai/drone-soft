cmake_minimum_required(VERSION 3.16)
project(cuas_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(cuas_core
  src/kinematics.cpp
  src/arm_gate.cpp
  src/mode_machine.cpp
  src/fusion.cpp
  src/guidance.cpp
  src/geofence.cpp
  src/seeker_interface.cpp
  src/point_mass.cpp
  src/camera_model.cpp
  src/vision_assoc.cpp
  src/handover_gates.cpp
  src/fov_recapture.cpp
  src/bird_uas_discrim.cpp
  src/canister.cpp
  src/kalibr_camchain.cpp
  src/mcu_inhibit.cpp
  src/mcu_inhibit_socket.cpp
  src/handoff.cpp
)
target_include_directories(cuas_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(cuas_core PUBLIC Eigen3::Eigen)

install(TARGETS cuas_core
  EXPORT export_cuas_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_cuas_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_gate test/test_arm_gate.cpp)
  target_link_libraries(test_arm_gate cuas_core)
  ament_add_gtest(test_mode_machine test/test_mode_machine.cpp)
  target_link_libraries(test_mode_machine cuas_core)
  ament_add_gtest(test_guidance test/test_guidance.cpp)
  target_link_libraries(test_guidance cuas_core)
  ament_add_gtest(test_fusion test/test_fusion.cpp)
  target_link_libraries(test_fusion cuas_core)
  ament_add_gtest(test_sil_scenarios test/test_sil_scenarios.cpp)
  target_link_libraries(test_sil_scenarios cuas_core)
  ament_add_gtest(test_vision_assoc test/test_vision_assoc.cpp)
  target_link_libraries(test_vision_assoc cuas_core)
  ament_add_gtest(test_handover_gates test/test_handover_gates.cpp)
  target_link_libraries(test_handover_gates cuas_core)
  ament_add_gtest(test_lock_acceptance test/test_lock_acceptance.cpp)
  target_link_libraries(test_lock_acceptance cuas_core)
  ament_add_gtest(test_fov_recapture test/test_fov_recapture.cpp)
  target_link_libraries(test_fov_recapture cuas_core)
  ament_add_gtest(test_lock_proof test/test_lock_proof.cpp)
  target_link_libraries(test_lock_proof cuas_core)
  ament_add_gtest(test_bird_uas_discrim test/test_bird_uas_discrim.cpp)
  target_link_libraries(test_bird_uas_discrim cuas_core)
  ament_add_gtest(test_canister test/test_canister.cpp)
  target_link_libraries(test_canister cuas_core)
  ament_add_gtest(test_kalibr_camchain test/test_kalibr_camchain.cpp)
  target_link_libraries(test_kalibr_camchain cuas_core)
  target_compile_definitions(test_kalibr_camchain PRIVATE
    CUAS_CAMCHAIN_SIL_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/camchain-imucam-sil.yaml")
  ament_add_gtest(test_mcu_inhibit test/test_mcu_inhibit.cpp)
  target_link_libraries(test_mcu_inhibit cuas_core)
  ament_add_gtest(test_handoff test/test_handoff.cpp)
  target_link_libraries(test_handoff cuas_core)
endif()

ament_package()
