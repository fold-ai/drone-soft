# Optional CPU onnxruntime for x86 SIL (TensorRT stays Orin-only).
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
  HINTS
    ENV CUAS_ONNXRUNTIME_ROOT
    /usr/include
    /usr/local/include
    /opt/onnxruntime/include
  PATH_SUFFIXES onnxruntime include
)
find_library(ONNXRUNTIME_LIBRARY onnxruntime
  HINTS
    ENV CUAS_ONNXRUNTIME_ROOT
    /usr/lib
    /usr/lib/x86_64-linux-gnu
    /usr/local/lib
    /opt/onnxruntime/lib
  PATH_SUFFIXES lib lib64
)
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(OnnxRuntime DEFAULT_MSG ONNXRUNTIME_INCLUDE_DIR ONNXRUNTIME_LIBRARY)
if(OnnxRuntime_FOUND AND NOT TARGET OnnxRuntime::OnnxRuntime)
  add_library(OnnxRuntime::OnnxRuntime UNKNOWN IMPORTED)
  set_target_properties(OnnxRuntime::OnnxRuntime PROPERTIES
    IMPORTED_LOCATION "${ONNXRUNTIME_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${ONNXRUNTIME_INCLUDE_DIR}")
endif()
