cmake_minimum_required(VERSION 3.16)
project(cuas_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config operator
  DESTINATION share/${PROJECT_NAME}
)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../ground_ui/index.html
  DESTINATION share/${PROJECT_NAME}/operator
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../ground_ui/dist
  DESTINATION share/${PROJECT_NAME}/operator
)
install(PROGRAMS
  scripts/operator_panel.py
  scripts/record_cop_mcap.py
  scripts/px4_sitl_x500.sh
  DESTINATION lib/${PROJECT_NAME}
)
# Importable as `cop_mcap` next to the recorder (no ament_cmake_python required).
install(FILES cuas_bringup/cop_mcap.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake QUIET)
  if(launch_testing_ament_cmake_FOUND)
    add_launch_test(test/test_sil.py TARGET test_sil TIMEOUT 60)
    add_launch_test(test/test_lock_proof.py TARGET test_lock_proof TIMEOUT 90)
    add_launch_test(test/test_lock_proof_bird.py TARGET test_lock_proof_bird TIMEOUT 90)
    add_launch_test(test/test_lock_proof_coast.py TARGET test_lock_proof_coast TIMEOUT 90)
    add_launch_test(test/test_radio_sil.py TARGET test_radio_sil TIMEOUT 90)
    add_launch_test(test/test_e2e.py TARGET test_e2e TIMEOUT 90)
    add_launch_test(test/test_container.py TARGET test_container TIMEOUT 90)
    add_launch_test(test/test_gz_l1.py TARGET test_gz_l1 TIMEOUT 90)
    add_launch_test(test/test_uxrce_loop.py TARGET test_uxrce_loop TIMEOUT 60)
  endif()
  find_package(ament_cmake_pytest QUIET)
  if(ament_cmake_pytest_FOUND)
    ament_add_pytest_test(test_lock_proof_pixels test/test_lock_proof_pixels.py)
    ament_add_pytest_test(test_operator_panel test/test_operator_panel.py)
    ament_add_pytest_test(test_cop_mcap test/test_cop_mcap.py)
  endif()
endif()

ament_package()
