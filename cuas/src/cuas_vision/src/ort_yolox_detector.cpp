// CPU onnxruntime SIL for Megvii YOLOX-S when TensorRT is absent (x86 Orin stub).
// Not Ultralytics. Not yolov8n.pt. NMS stays in yolox_decode.cpp.
#include "cuas_vision/detector.hpp"
#include "cuas_vision/yolox_preprocess.hpp"

#include <array>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#ifdef CUAS_HAS_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace cuas_vision {
#ifdef CUAS_HAS_ONNXRUNTIME
namespace {

bool name_looks_ultralytics(const std::string& path) {
  std::string lower = path;
  for (char& c : lower) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  const char* banned[] = {"yolov8", "yolo11", "yolo26", "yolo12", "ultralytics", "smoke_e2"};
  for (const char* tok : banned) {
    if (lower.find(tok) != std::string::npos) {
      return true;
    }
  }
  return false;
}

class OrtYoloxDetector final : public Detector {
 public:
  OrtYoloxDetector(const std::string& model_path, YoloxConfig cfg) : cfg_(cfg) {
    if (model_path.empty() || name_looks_ultralytics(model_path)) {
      return;
    }
    try {
      env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "cuas_yolox_ort");
      Ort::SessionOptions opts;
      opts.SetIntraOpNumThreads(1);
      opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_BASIC);
      session_ = std::make_unique<Ort::Session>(*env_, model_path.c_str(), opts);
      Ort::AllocatorWithDefaultOptions alloc;
      {
        auto in = session_->GetInputNameAllocated(0, alloc);
        input_name_ = in.get();
      }
      {
        auto out = session_->GetOutputNameAllocated(0, alloc);
        output_name_ = out.get();
      }
      const auto in_shape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
      if (in_shape.size() >= 4 && in_shape.back() > 0) {
        cfg_.imgsz = static_cast<int>(in_shape.back());
      }
      ok_ = true;
    } catch (const Ort::Exception& ex) {
      std::fprintf(stderr, "cuas onnxruntime: %s\n", ex.what());
      ok_ = false;
    }
  }

  std::vector<cuas::ImageDetection> detect(const cv::Mat& bgr) override {
    if (!ok_ || !session_ || bgr.empty()) {
      return {};
    }
    const Letterbox lb = make_letterbox(bgr.cols, bgr.rows, cfg_.imgsz, cfg_.letterbox_style);
    const cv::Mat canvas = letterbox_bgr(bgr, lb, cfg_.pad_value);
    std::vector<float> nchw;
    canvas_bgr_to_nchw_rgb(canvas, cfg_.input_scale, &nchw);
    const std::array<int64_t, 4> dims = {1, 3, cfg_.imgsz, cfg_.imgsz};
    if (nchw.size() != static_cast<size_t>(dims[1] * dims[2] * dims[3])) {
      return {};
    }
    Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input = Ort::Value::CreateTensor<float>(mem, nchw.data(), nchw.size(), dims.data(),
                                                       dims.size());
    const char* in_names[] = {input_name_.c_str()};
    const char* out_names[] = {output_name_.c_str()};
    auto outputs = session_->Run(Ort::RunOptions{nullptr}, in_names, &input, 1, out_names, 1);
    if (outputs.empty() || !outputs[0].IsTensor()) {
      return {};
    }
    const auto info = outputs[0].GetTensorTypeAndShapeInfo();
    const auto shape = info.GetShape();
    std::vector<int> dims_i;
    dims_i.reserve(shape.size());
    for (int64_t d : shape) {
      dims_i.push_back(static_cast<int>(d));
    }
    const float* data = outputs[0].GetTensorData<float>();
    const YoloxTensor tensor =
        yolox_tensor_from_shape(data, dims_i.data(), static_cast<int>(dims_i.size()));
    return yolox_boxes_to_dets(decode_yolox(tensor, lb, cfg_));
  }

  std::string backend() const override { return "yolox_ort"; }
  bool ok() const override { return ok_; }

 private:
  YoloxConfig cfg_{};
  std::unique_ptr<Ort::Env> env_;
  std::unique_ptr<Ort::Session> session_;
  std::string input_name_;
  std::string output_name_;
  bool ok_ = false;
};

}  // namespace

std::unique_ptr<Detector> make_ort_detector(const std::string& onnx_path, const YoloxConfig& cfg) {
  if (onnx_path.empty()) {
    return nullptr;
  }
  auto d = std::make_unique<OrtYoloxDetector>(onnx_path, cfg);
  if (!d->ok()) {
    return nullptr;
  }
  return d;
}

#else

std::unique_ptr<Detector> make_ort_detector(const std::string&, const YoloxConfig&) { return nullptr; }

#endif

}  // namespace cuas_vision
