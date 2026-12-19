// Runtime pattern from drone-soft vision/detect/src/trt_engine.cpp (deserialize,
// TRT 8 enqueueV2 / TRT 10 enqueueV3). Preprocess is detector.cpp letterbox+NMS
// in yolox_decode / yolox_preprocess — not Ultralytics, not yolov8n.pt.
#include "cuas_vision/detector.hpp"
#include "cuas_vision/yolox_preprocess.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#ifdef CUAS_HAS_TENSORRT
#include <NvInfer.h>
#include <NvInferVersion.h>
#include <cuda_runtime_api.h>
#endif

namespace cuas_vision {
#ifdef CUAS_HAS_TENSORRT
namespace {

inline uint16_t float_to_fp16(float f) {
  uint32_t x = 0;
  std::memcpy(&x, &f, sizeof(x));
  const uint32_t sign = (x >> 16) & 0x8000u;
  const int32_t exp = static_cast<int32_t>((x >> 23) & 0xFFu) - 127 + 15;
  const uint32_t mant = x & 0x7FFFFFu;
  if (exp <= 0) {
    return static_cast<uint16_t>(sign);
  }
  if (exp >= 31) {
    return static_cast<uint16_t>(sign | 0x7C00u);
  }
  return static_cast<uint16_t>(sign | (static_cast<uint32_t>(exp) << 10) | (mant >> 13));
}

inline float fp16_to_float(uint16_t h) {
  const uint32_t sign = (static_cast<uint32_t>(h) & 0x8000u) << 16;
  const uint32_t exp = (h >> 10) & 0x1Fu;
  const uint32_t mant = h & 0x3FFu;
  uint32_t x = 0;
  if (exp == 0) {
    x = sign;
  } else if (exp == 31) {
    x = sign | 0x7F800000u | (mant << 13);
  } else {
    x = sign | ((exp + 127 - 15) << 23) | (mant << 13);
  }
  float f = 0.f;
  std::memcpy(&f, &x, sizeof(f));
  return f;
}

size_t volume(const nvinfer1::Dims& dims) {
  size_t result = 1;
  for (int i = 0; i < dims.nbDims; ++i) {
    if (dims.d[i] <= 0) {
      return 0;
    }
    result *= static_cast<size_t>(dims.d[i]);
  }
  return result;
}

class TrtLogger final : public nvinfer1::ILogger {
  void log(Severity severity, const char* msg) noexcept override {
    if (severity <= Severity::kWARNING && msg) {
      std::fprintf(stderr, "cuas TensorRT: %s\n", msg);
    }
  }
};

#if NV_TENSORRT_MAJOR < 10
struct TrtDestroy {
  template <class T>
  void operator()(T* p) const {
    if (p) {
      p->destroy();
    }
  }
};
#endif

class TensorRtYoloxDetector final : public Detector {
 public:
  TensorRtYoloxDetector(const std::string& engine_path, YoloxConfig cfg) : cfg_(cfg) {
    std::ifstream file(engine_path, std::ios::binary);
    if (!file) {
      return;
    }
    const std::vector<char> bytes((std::istreambuf_iterator<char>(file)), {});
    if (bytes.size() < 1024) {
      return;
    }
    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (!runtime_) {
      return;
    }
    engine_.reset(runtime_->deserializeCudaEngine(bytes.data(), bytes.size()));
    if (!engine_) {
      return;
    }
    context_.reset(engine_->createExecutionContext());
    if (!context_) {
      return;
    }
    if (!bind_io()) {
      return;
    }
    if (cudaStreamCreate(&stream_) != cudaSuccess) {
      return;
    }
    ok_ = true;
  }

  ~TensorRtYoloxDetector() override {
    if (input_dev_) {
      cudaFree(input_dev_);
    }
    if (output_dev_) {
      cudaFree(output_dev_);
    }
    if (stream_) {
      cudaStreamDestroy(stream_);
    }
  }

  std::vector<cuas::ImageDetection> detect(const cv::Mat& bgr) override {
    if (!ok_ || bgr.empty() || !context_) {
      return {};
    }
    const Letterbox lb = make_letterbox(bgr.cols, bgr.rows, cfg_.imgsz, cfg_.letterbox_style);
    const cv::Mat canvas = letterbox_bgr(bgr, lb, cfg_.pad_value);
    std::vector<float> nchw;
    canvas_bgr_to_nchw_rgb(canvas, cfg_.input_scale, &nchw);
    if (nchw.size() != input_count_) {
      return {};
    }
    if (!copy_input(nchw) || !enqueue() || !copy_output()) {
      return {};
    }
    const YoloxTensor tensor = yolox_tensor_from_shape(host_out_.data(), output_dims_.data(),
                                                       static_cast<int>(output_dims_.size()));
    return yolox_boxes_to_dets(decode_yolox(tensor, lb, cfg_));
  }

  std::string backend() const override { return "yolox_tensorrt"; }
  bool ok() const override { return ok_; }

 private:
  bool bind_io() {
#if NV_TENSORRT_MAJOR >= 10
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
      const char* name = engine_->getIOTensorName(i);
      if (!name) {
        return false;
      }
      const auto dims = engine_->getTensorShape(name);
      const auto dt = engine_->getTensorDataType(name);
      if (volume(dims) == 0) {
        return false;
      }
      if (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT && input_name_.empty()) {
        input_name_ = name;
        input_count_ = volume(dims);
        input_half_ = dt == nvinfer1::DataType::kHALF;
        input_bytes_ = input_count_ * (input_half_ ? sizeof(uint16_t) : sizeof(float));
        if (dims.nbDims >= 2) {
          cfg_.imgsz = static_cast<int>(dims.d[dims.nbDims - 1]);
        }
      } else if (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kOUTPUT &&
                 output_name_.empty()) {
        output_name_ = name;
        output_count_ = volume(dims);
        output_half_ = dt == nvinfer1::DataType::kHALF;
        output_bytes_ = output_count_ * (output_half_ ? sizeof(uint16_t) : sizeof(float));
        output_dims_.assign(dims.d, dims.d + dims.nbDims);
      }
    }
    if (input_name_.empty() || output_name_.empty()) {
      return false;
    }
    if (cudaMalloc(&input_dev_, input_bytes_) != cudaSuccess ||
        cudaMalloc(&output_dev_, output_bytes_) != cudaSuccess) {
      return false;
    }
    return context_->setTensorAddress(input_name_.c_str(), input_dev_) &&
           context_->setTensorAddress(output_name_.c_str(), output_dev_);
#else
    bindings_.assign(static_cast<size_t>(engine_->getNbBindings()), nullptr);
    for (int i = 0; i < engine_->getNbBindings(); ++i) {
      const auto dims = engine_->getBindingDimensions(i);
      const auto dt = engine_->getBindingDataType(i);
      if (volume(dims) == 0) {
        return false;
      }
      if (engine_->bindingIsInput(i) && input_index_ < 0) {
        input_index_ = i;
        input_count_ = volume(dims);
        input_half_ = dt == nvinfer1::DataType::kHALF;
        input_bytes_ = input_count_ * (input_half_ ? sizeof(uint16_t) : sizeof(float));
        if (dims.nbDims >= 2) {
          cfg_.imgsz = static_cast<int>(dims.d[dims.nbDims - 1]);
        }
      } else if (!engine_->bindingIsInput(i) && output_index_ < 0) {
        output_index_ = i;
        output_count_ = volume(dims);
        output_half_ = dt == nvinfer1::DataType::kHALF;
        output_bytes_ = output_count_ * (output_half_ ? sizeof(uint16_t) : sizeof(float));
        output_dims_.assign(dims.d, dims.d + dims.nbDims);
      }
    }
    if (input_index_ < 0 || output_index_ < 0) {
      return false;
    }
    if (cudaMalloc(&input_dev_, input_bytes_) != cudaSuccess ||
        cudaMalloc(&output_dev_, output_bytes_) != cudaSuccess) {
      return false;
    }
    bindings_[static_cast<size_t>(input_index_)] = input_dev_;
    bindings_[static_cast<size_t>(output_index_)] = output_dev_;
    return true;
#endif
  }

  bool copy_input(const std::vector<float>& nchw) {
    if (input_half_) {
      half_in_.resize(nchw.size());
      for (size_t i = 0; i < nchw.size(); ++i) {
        half_in_[i] = float_to_fp16(nchw[i]);
      }
      return cudaMemcpyAsync(input_dev_, half_in_.data(), input_bytes_, cudaMemcpyHostToDevice,
                             stream_) == cudaSuccess;
    }
    return cudaMemcpyAsync(input_dev_, nchw.data(), input_bytes_, cudaMemcpyHostToDevice, stream_) ==
           cudaSuccess;
  }

  bool enqueue() {
#if NV_TENSORRT_MAJOR >= 10
    return context_->enqueueV3(stream_);
#else
    return context_->enqueueV2(bindings_.data(), stream_, nullptr);
#endif
  }

  bool copy_output() {
    host_out_.resize(output_count_);
    if (output_half_) {
      half_out_.resize(output_count_);
      if (cudaMemcpyAsync(half_out_.data(), output_dev_, output_bytes_, cudaMemcpyDeviceToHost,
                          stream_) != cudaSuccess) {
        return false;
      }
      if (cudaStreamSynchronize(stream_) != cudaSuccess) {
        return false;
      }
      for (size_t i = 0; i < output_count_; ++i) {
        host_out_[i] = fp16_to_float(half_out_[i]);
      }
      return true;
    }
    if (cudaMemcpyAsync(host_out_.data(), output_dev_, output_bytes_, cudaMemcpyDeviceToHost,
                        stream_) != cudaSuccess) {
      return false;
    }
    return cudaStreamSynchronize(stream_) == cudaSuccess;
  }

  YoloxConfig cfg_;
  TrtLogger logger_;
#if NV_TENSORRT_MAJOR >= 10
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
#else
  std::unique_ptr<nvinfer1::IRuntime, TrtDestroy> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine, TrtDestroy> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext, TrtDestroy> context_;
#endif
  cudaStream_t stream_{nullptr};
  void* input_dev_{nullptr};
  void* output_dev_{nullptr};
  std::string input_name_;
  std::string output_name_;
  int input_index_{-1};
  int output_index_{-1};
  std::vector<void*> bindings_;
  size_t input_count_{0};
  size_t output_count_{0};
  size_t input_bytes_{0};
  size_t output_bytes_{0};
  bool input_half_{false};
  bool output_half_{false};
  std::vector<int> output_dims_;
  std::vector<float> host_out_;
  std::vector<uint16_t> half_in_;
  std::vector<uint16_t> half_out_;
  bool ok_{false};
};

}  // namespace

std::unique_ptr<Detector> make_tensorrt_detector(const std::string& engine_path, const YoloxConfig& cfg) {
  if (engine_path.empty()) {
    return nullptr;
  }
  auto d = std::make_unique<TensorRtYoloxDetector>(engine_path, cfg);
  if (!d->ok()) {
    return nullptr;
  }
  return d;
}

#else

std::unique_ptr<Detector> make_tensorrt_detector(const std::string&, const YoloxConfig&) { return nullptr; }

#endif

}  // namespace cuas_vision
