#pragma once

#include "cuas_core/camera_model.hpp"
#include "cuas_core/types.hpp"

#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <optional>
#include <string>

namespace cuas_vision {

class FrameSource {
 public:
  virtual ~FrameSource() = default;
  virtual bool grab(cv::Mat& bgr, double& t_s) = 0;
  virtual std::string kind() const = 0;
};

class FileReplaySource : public FrameSource {
 public:
  explicit FileReplaySource(const std::string& path);
  bool grab(cv::Mat& bgr, double& t_s) override;
  std::string kind() const override { return "file"; }
  bool ok() const { return cap_.isOpened(); }

 private:
  cv::VideoCapture cap_;
  double t_s_ = 0.0;
};

class V4l2Source : public FrameSource {
 public:
  explicit V4l2Source(int device, int width, int height);
  bool grab(cv::Mat& bgr, double& t_s) override;
  std::string kind() const override { return "v4l2"; }
  bool ok() const { return cap_.isOpened(); }

 private:
  cv::VideoCapture cap_;
};

class GstSource : public FrameSource {
 public:
  explicit GstSource(const std::string& pipeline);
  bool grab(cv::Mat& bgr, double& t_s) override;
  std::string kind() const override { return "gst"; }
  bool ok() const { return cap_.isOpened(); }

 private:
  cv::VideoCapture cap_;
};

/// SIL projector: pinhole render of a small UAS against sky. No kinematics mock for lock.
class SyntheticScene {
 public:
  explicit SyntheticScene(cuas::CameraModel cam, double wingspan_m = 0.35);
  cv::Mat render(const cuas::Ownship& own, const cuas::KinematicState& tgt, bool visible) const;
  const cuas::CameraModel& camera() const { return cam_; }

 private:
  cuas::CameraModel cam_;
  double wingspan_m_;
};

class SyntheticSource : public FrameSource {
 public:
  explicit SyntheticSource(cuas::CameraModel cam, double wingspan_m = 0.35);
  void set_state(const cuas::Ownship& own, const std::optional<cuas::KinematicState>& tgt, bool visible);
  bool grab(cv::Mat& bgr, double& t_s) override;
  std::string kind() const override { return "synthetic"; }
  SyntheticScene& scene() { return scene_; }

 private:
  SyntheticScene scene_;
  cuas::Ownship own_{};
  std::optional<cuas::KinematicState> tgt_;
  bool visible_ = true;
  double t_s_ = 0.0;
};

std::unique_ptr<FrameSource> create_frame_source(const std::string& kind, const std::string& path,
                                                 const std::string& gst_pipeline, int device,
                                                 const cuas::CameraModel& cam);

}  // namespace cuas_vision
