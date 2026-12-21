cmake_minimum_required(VERSION 3.16)
project(cuas_host_test LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# This cloud image's clang++ cannot find libstdc++; use: export CC=gcc CXX=g++

find_package(GTest REQUIRED)
enable_testing()

set(CUAS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(CORE_SRC "${CUAS_ROOT}/src/cuas_core")
set(VISION_SRC "${CUAS_ROOT}/src/cuas_vision")
set(RADIO_INC "${CUAS_ROOT}/src/cuas_radio/include")
set(GROUND_SRC "${CUAS_ROOT}/src/cuas_ground")

add_executable(test_yolox_decode
  ${VISION_SRC}/src/yolox_decode.cpp
  test_yolox_decode_host.cpp
)
target_include_directories(test_yolox_decode PRIVATE ${VISION_SRC}/include)
target_link_libraries(test_yolox_decode PRIVATE GTest::gtest GTest::gtest_main)
add_test(NAME yolox_decode COMMAND test_yolox_decode)

find_package(Eigen3 QUIET)
if(Eigen3_FOUND)
  add_library(cuas_core_host
    ${CORE_SRC}/src/kinematics.cpp
    ${CORE_SRC}/src/arm_gate.cpp
    ${CORE_SRC}/src/mode_machine.cpp
    ${CORE_SRC}/src/fusion.cpp
    ${CORE_SRC}/src/guidance.cpp
    ${CORE_SRC}/src/geofence.cpp
    ${CORE_SRC}/src/seeker_interface.cpp
    ${CORE_SRC}/src/point_mass.cpp
    ${CORE_SRC}/src/camera_model.cpp
    ${CORE_SRC}/src/vision_assoc.cpp
    ${CORE_SRC}/src/handover_gates.cpp
    ${CORE_SRC}/src/fov_recapture.cpp
    ${CORE_SRC}/src/bird_uas_discrim.cpp
    ${CORE_SRC}/src/canister.cpp
    ${CORE_SRC}/src/kalibr_camchain.cpp
    ${CORE_SRC}/src/mcu_inhibit.cpp
    ${CORE_SRC}/src/mcu_inhibit_socket.cpp
    ${CORE_SRC}/src/handoff.cpp
  )
  target_include_directories(cuas_core_host PUBLIC ${CORE_SRC}/include)
  target_link_libraries(cuas_core_host PUBLIC Eigen3::Eigen)

  foreach(t arm_gate mode_machine guidance fusion sil_scenarios vision_assoc handover_gates lock_acceptance fov_recapture lock_proof bird_uas_discrim canister kalibr_camchain mcu_inhibit handoff)
    add_executable(test_${t} ${CORE_SRC}/test/test_${t}.cpp)
    target_link_libraries(test_${t} PRIVATE cuas_core_host GTest::gtest GTest::gtest_main)
    add_test(NAME ${t} COMMAND test_${t})
  endforeach()
  target_compile_definitions(test_kalibr_camchain PRIVATE
    CUAS_CAMCHAIN_SIL_YAML="${CORE_SRC}/config/camchain-imucam-sil.yaml")

  add_executable(test_packed_track ${CUAS_ROOT}/src/cuas_radio/test/test_packed_track.cpp)
  target_link_libraries(test_packed_track PRIVATE cuas_core_host GTest::gtest GTest::gtest_main)
  target_include_directories(test_packed_track PRIVATE ${RADIO_INC})
  add_test(NAME packed_track COMMAND test_packed_track)

  add_executable(test_flight_sil ${CORE_SRC}/test/test_flight_sil.cpp)
  target_link_libraries(test_flight_sil PRIVATE cuas_core_host GTest::gtest GTest::gtest_main)
  target_include_directories(test_flight_sil PRIVATE ${RADIO_INC})
  add_test(NAME flight_sil COMMAND test_flight_sil)

  add_library(cuas_ground_ingest_host
    ${GROUND_SRC}/src/asterix.cpp
    ${GROUND_SRC}/src/json_plots.cpp
    ${GROUND_SRC}/src/radar_ingest.cpp
    ${GROUND_SRC}/src/sil_radar.cpp
  )
  target_include_directories(cuas_ground_ingest_host PUBLIC ${GROUND_SRC}/include)
  target_link_libraries(cuas_ground_ingest_host PUBLIC cuas_core_host)

  add_executable(test_radar_ingest ${GROUND_SRC}/test/test_radar_ingest.cpp)
  target_link_libraries(test_radar_ingest PRIVATE cuas_ground_ingest_host GTest::gtest GTest::gtest_main)
  add_test(NAME radar_ingest COMMAND test_radar_ingest)

  add_library(cuas_ground_host
    ${GROUND_SRC}/src/designation_gate.cpp
    ${GROUND_SRC}/src/radar_source.cpp
    ${GROUND_SRC}/src/sil_asterix.cpp
    ${GROUND_SRC}/src/station.cpp
    ${GROUND_SRC}/src/imm_ekf.cpp
    ${GROUND_SRC}/src/tracker.cpp
    ${GROUND_SRC}/src/cop_api.cpp
  )
  target_include_directories(cuas_ground_host PUBLIC ${GROUND_SRC}/include)
  target_link_libraries(cuas_ground_host PUBLIC cuas_core_host cuas_ground_ingest_host)

  add_executable(test_designation_gate ${GROUND_SRC}/test/test_designation_gate.cpp)
  target_link_libraries(test_designation_gate PRIVATE cuas_ground_host GTest::gtest GTest::gtest_main)
  add_test(NAME designation_gate COMMAND test_designation_gate)

  add_executable(test_abort ${GROUND_SRC}/test/test_abort.cpp)
  target_link_libraries(test_abort PRIVATE cuas_ground_host GTest::gtest GTest::gtest_main)
  add_test(NAME abort COMMAND test_abort)

  add_executable(test_imm_tracker ${GROUND_SRC}/test/test_imm_tracker.cpp)
  target_link_libraries(test_imm_tracker PRIVATE cuas_ground_host GTest::gtest GTest::gtest_main)
  add_test(NAME imm_tracker COMMAND test_imm_tracker)

  add_executable(test_cop_api ${GROUND_SRC}/test/test_cop_api.cpp)
  target_link_libraries(test_cop_api PRIVATE cuas_ground_host GTest::gtest GTest::gtest_main)
  add_test(NAME cop_api COMMAND test_cop_api)
endif()

find_package(OpenCV QUIET COMPONENTS core imgproc dnn videoio)
if(OpenCV_FOUND AND TARGET cuas_core_host)
  add_library(cuas_vision_host
    ${VISION_SRC}/src/blob_detector.cpp
    ${VISION_SRC}/src/onnx_yolo_detector.cpp
    ${VISION_SRC}/src/ort_yolox_detector.cpp
    ${VISION_SRC}/src/tensorrt_detector.cpp
    ${VISION_SRC}/src/yolox_decode.cpp
    ${VISION_SRC}/src/frame_source.cpp
    ${VISION_SRC}/src/ocsort.cpp
    ${VISION_SRC}/src/pipeline.cpp
  )
  target_include_directories(cuas_vision_host PUBLIC ${VISION_SRC}/include)
  target_link_libraries(cuas_vision_host PUBLIC cuas_core_host ${OpenCV_LIBS})
  list(APPEND CMAKE_MODULE_PATH "${VISION_SRC}/cmake")
  find_package(OnnxRuntime QUIET)
  if(OnnxRuntime_FOUND)
    target_compile_definitions(cuas_vision_host PRIVATE CUAS_HAS_ONNXRUNTIME)
    target_include_directories(cuas_vision_host PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(cuas_vision_host PRIVATE OnnxRuntime::OnnxRuntime)
  endif()

  add_executable(test_vision_pipeline ${VISION_SRC}/test/test_vision_pipeline.cpp)
  target_link_libraries(test_vision_pipeline PRIVATE cuas_vision_host GTest::gtest GTest::gtest_main)
  add_test(NAME vision_pipeline COMMAND test_vision_pipeline)

  add_executable(test_e2e_chain ${VISION_SRC}/test/test_e2e_chain.cpp)
  target_link_libraries(test_e2e_chain PRIVATE cuas_vision_host GTest::gtest GTest::gtest_main)
  add_test(NAME e2e_chain COMMAND test_e2e_chain)

  add_executable(test_yolox_decode_full ${VISION_SRC}/test/test_yolox_decode.cpp)
  target_link_libraries(test_yolox_decode_full PRIVATE cuas_vision_host GTest::gtest GTest::gtest_main)
  add_test(NAME yolox_decode_full COMMAND test_yolox_decode_full)

  add_executable(test_lock_proof_vision ${VISION_SRC}/test/test_lock_proof_vision.cpp)
  target_link_libraries(test_lock_proof_vision PRIVATE cuas_vision_host GTest::gtest GTest::gtest_main)
  add_test(NAME lock_proof_vision COMMAND test_lock_proof_vision)
endif()

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  add_test(NAME tensorrt_builder_refuse
    COMMAND ${Python3_EXECUTABLE} ${CUAS_ROOT}/tools/test_build_tensorrt_engine_refuse.py)
  add_test(NAME build_yolox_engine_refuse
    COMMAND ${Python3_EXECUTABLE} ${CUAS_ROOT}/tools/host_test/test_build_yolox_engine.py)
  add_test(NAME export_yolox_onnx
    COMMAND ${Python3_EXECUTABLE} ${CUAS_ROOT}/tools/host_test/test_export_yolox_onnx.py)
  add_test(NAME sil_yolox_ort
    COMMAND ${Python3_EXECUTABLE} ${CUAS_ROOT}/tools/host_test/test_sil_yolox_ort.py)
  add_test(NAME operator_panel
    COMMAND ${Python3_EXECUTABLE} ${CUAS_ROOT}/src/cuas_bringup/test/test_operator_panel.py)
  add_test(NAME lock_proof_pixels
    COMMAND ${Python3_EXECUTABLE} -m pytest
            ${CUAS_ROOT}/src/cuas_bringup/test/test_lock_proof_pixels.py -q)
  add_test(NAME kalibr_camchain_yaml
    COMMAND ${Python3_EXECUTABLE} -m pytest
            ${CUAS_ROOT}/tools/host_test/test_kalibr_camchain.py -q)
  add_test(NAME sil_udp_emu
    COMMAND ${Python3_EXECUTABLE} -m pytest
            ${CUAS_ROOT}/src/cuas_radio/test/test_sil_udp_emu.py -q)
  add_test(NAME handoff_latency
    COMMAND ${Python3_EXECUTABLE} -m pytest
            ${CUAS_ROOT}/src/cuas_radio/test/test_handoff_latency.py -q)
endif()
