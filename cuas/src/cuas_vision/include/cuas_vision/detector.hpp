#pragma once

#include "cuas_core/camera_model.hpp"
#include "cuas_vision/yolox_decode.hpp"

#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <string>
#include <vector>

namespace cuas_vision {

class Detector {
 public:
  virtual ~Detector() = default;
  virtual std::vector<cuas::ImageDetection> detect(const cv::Mat& bgr) = 0;
  virtual std::string backend() const = 0;
  virtual bool ok() const { return true; }
};

/// CPU / Pi / SIL: dark-on-sky blob detector for small UAS silhouettes.
class BlobUasDetector : public Detector {
 public:
  explicit BlobUasDetector(int min_area_px = 6);
  std::vector<cuas::ImageDetection> detect(const cv::Mat& bgr) override;
  std::string backend() const override { return "opencv_blob"; }

 private:
  int min_area_px_;
};

/// YOLOX (Apache-2.0, Megvii) via OpenCV DNN. Not Ultralytics.
/// Kept as a secondary CPU path; prefer onnxruntime SIL (`yolox_ort`) on x86.
class OnnxYoloDetector : public Detector {
 public:
  explicit OnnxYoloDetector(const std::string& model_path, YoloxConfig cfg = {});
  std::vector<cuas::ImageDetection> detect(const cv::Mat& bgr) override;
  std::string backend() const override { return "yolox_onnx"; }
  bool ok() const override { return ok_; }

 private:
  bool ok_ = false;
  YoloxConfig cfg_{};
  cv::dnn::Net net_;
};

std::unique_ptr<Detector> make_tensorrt_detector(const std::string& engine_path,
                                                 const YoloxConfig& cfg = {});

/// CPU onnxruntime SIL. TensorRT is Orin-only; this is the x86 path.
std::unique_ptr<Detector> make_ort_detector(const std::string& onnx_path,
                                            const YoloxConfig& cfg = {});

std::unique_ptr<Detector> create_detector(const std::string& backend, const std::string& model_path,
                                          const YoloxConfig& cfg = {});

}  // namespace cuas_vision
