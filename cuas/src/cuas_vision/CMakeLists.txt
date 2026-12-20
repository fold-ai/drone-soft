cmake_minimum_required(VERSION 3.16)
project(cuas_vision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cuas_core REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn videoio)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(TensorRT QUIET)
find_package(OnnxRuntime QUIET)
find_path(CUDA_INCLUDE_DIR cuda_runtime_api.h
  HINTS /usr/local/cuda/include /usr/include /usr/include/cuda)
find_library(CUDART_LIBRARY cudart
  HINTS /usr/local/cuda/lib64 /usr/lib/aarch64-linux-gnu /usr/lib/x86_64-linux-gnu)

add_library(cuas_vision
  src/blob_detector.cpp
  src/onnx_yolo_detector.cpp
  src/ort_yolox_detector.cpp
  src/tensorrt_detector.cpp
  src/yolox_decode.cpp
  src/frame_source.cpp
  src/ocsort.cpp
  src/pipeline.cpp
)
target_include_directories(cuas_vision PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(cuas_vision PUBLIC cuas_core::cuas_core ${OpenCV_LIBS})

if(TensorRT_FOUND AND CUDA_INCLUDE_DIR AND CUDART_LIBRARY)
  message(STATUS "cuas_vision: TensorRT YOLOX FP16 path ENABLED")
  target_compile_definitions(cuas_vision PRIVATE CUAS_HAS_TENSORRT)
  target_include_directories(cuas_vision PRIVATE ${TENSORRT_INCLUDE_DIR} ${CUDA_INCLUDE_DIR})
  target_link_libraries(cuas_vision PRIVATE TensorRT::NvInfer ${CUDART_LIBRARY})
else()
  message(STATUS "cuas_vision: TensorRT not found; YOLOX engine path compiles as a stub")
endif()

if(OnnxRuntime_FOUND)
  message(STATUS "cuas_vision: onnxruntime YOLOX SIL path ENABLED")
  target_compile_definitions(cuas_vision PRIVATE CUAS_HAS_ONNXRUNTIME)
  target_include_directories(cuas_vision PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
  target_link_libraries(cuas_vision PRIVATE OnnxRuntime::OnnxRuntime)
else()
  message(STATUS "cuas_vision: onnxruntime not found; SIL ORT path compiles as a stub")
endif()

install(TARGETS cuas_vision
  EXPORT export_cuas_vision
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_cuas_vision HAS_LIBRARY_TARGET)
ament_export_dependencies(cuas_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vision_pipeline test/test_vision_pipeline.cpp)
  target_link_libraries(test_vision_pipeline cuas_vision)
  ament_add_gtest(test_e2e_chain test/test_e2e_chain.cpp)
  target_link_libraries(test_e2e_chain cuas_vision)
  ament_add_gtest(test_yolox_decode test/test_yolox_decode.cpp)
  target_link_libraries(test_yolox_decode cuas_vision)
  ament_add_gtest(test_lock_proof_vision test/test_lock_proof_vision.cpp)
  target_link_libraries(test_lock_proof_vision cuas_vision)
endif()

ament_package()
