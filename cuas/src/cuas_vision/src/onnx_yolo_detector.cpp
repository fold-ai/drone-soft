#include "cuas_vision/detector.hpp"
#include "cuas_vision/yolox_preprocess.hpp"

#include <algorithm>
#include <filesystem>

namespace cuas_vision {
namespace {

std::string normalize_backend(const std::string& backend) {
  if (backend.empty() || backend == "auto") {
    return "auto";
  }
  if (backend == "yolox_tensorrt" || backend == "tensorrt") {
    return "tensorrt";
  }
  if (backend == "yolox_ort" || backend == "onnxruntime" || backend == "ort") {
    return "ort";
  }
  if (backend == "yolox_onnx" || backend == "onnx") {
    return "onnx";
  }
  if (backend == "opencv_blob" || backend == "blob") {
    return "blob";
  }
  return backend;
}

}  // namespace

OnnxYoloDetector::OnnxYoloDetector(const std::string& model_path, YoloxConfig cfg) : cfg_(cfg) {
  if (model_path.empty() || !std::filesystem::exists(model_path)) {
    return;
  }
  try {
    net_ = cv::dnn::readNetFromONNX(model_path);
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    ok_ = true;
  } catch (const cv::Exception&) {
    ok_ = false;
  }
}

std::vector<cuas::ImageDetection> OnnxYoloDetector::detect(const cv::Mat& bgr) {
  if (!ok_ || bgr.empty()) {
    return {};
  }
  const Letterbox lb = make_letterbox(bgr.cols, bgr.rows, cfg_.imgsz, cfg_.letterbox_style);
  const cv::Mat canvas = letterbox_bgr(bgr, lb, cfg_.pad_value);
  cv::Mat blob;
  // swapRB: BGR→RGB. Default scale matches vision/detect detector.cpp (/255).
  cv::dnn::blobFromImage(canvas, blob, cfg_.input_scale, cv::Size(cfg_.imgsz, cfg_.imgsz),
                         cv::Scalar(), true, false);
  net_.setInput(blob);
  cv::Mat pred = net_.forward();
  if (pred.empty() || pred.dims < 2) {
    return {};
  }
  std::vector<int> dims(pred.dims);
  for (int i = 0; i < pred.dims; ++i) {
    dims[static_cast<size_t>(i)] = pred.size[i];
  }
  const cv::Mat flat = pred.isContinuous() ? pred : pred.clone();
  const YoloxTensor tensor =
      yolox_tensor_from_shape(flat.ptr<float>(), dims.data(), static_cast<int>(dims.size()));
  return yolox_boxes_to_dets(decode_yolox(tensor, lb, cfg_));
}

std::unique_ptr<Detector> create_detector(const std::string& backend, const std::string& model_path,
                                          const YoloxConfig& cfg) {
  const std::string b = normalize_backend(backend);
  if (b == "tensorrt" || b == "auto") {
    if (auto trt = make_tensorrt_detector(model_path, cfg)) {
      return trt;
    }
    if (b == "tensorrt" && !model_path.empty()) {
      // Explicit TensorRT request but no engine / no JetPack: do not silently AGPL-fallback.
      return nullptr;
    }
  }
  if (b == "ort" || b == "auto") {
    if (auto ort = make_ort_detector(model_path, cfg)) {
      return ort;
    }
    if (b == "ort") {
      // Explicit onnxruntime SIL but no session (missing ONNX / stub / Ultralytics name).
      return nullptr;
    }
  }
  if (b == "onnx" || b == "auto") {
    auto yolo = std::make_unique<OnnxYoloDetector>(model_path, cfg);
    if (yolo->ok()) {
      return yolo;
    }
    if (b == "onnx") {
      return yolo;
    }
  }
  return std::make_unique<BlobUasDetector>();
}

}  // namespace cuas_vision
