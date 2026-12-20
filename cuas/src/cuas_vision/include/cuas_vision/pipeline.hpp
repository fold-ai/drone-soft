#pragma once

#include "cuas_core/bird_uas_discrim.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_core/lock_acceptance.hpp"
#include "cuas_core/vision_assoc.hpp"
#include "cuas_vision/detector.hpp"
#include "cuas_vision/ocsort.hpp"

#include <memory>
#include <string>

namespace cuas_vision {

struct PipelineConfig {
  cuas::CameraModel cam;
  cuas::HandoverConfig handover;
  cuas::HandoverGates gates;
  /// Ported from drone-soft tracking/class_map LockAcceptance (UAS/bird/person IDs).
  cuas::LockAcceptance lock;
  double wingspan_m = 1.50;
  bool dnn_idle_in_midcourse = true;
};

class VisionPipeline {
 public:
  VisionPipeline(std::unique_ptr<Detector> det, PipelineConfig cfg);

  /// Cue range must be fused uplink range. Do not invent monocular fire range.
  /// allow_lock is fail-closed: false while canister is still in the tube.
  cuas::SeekerMeasurement process(const cv::Mat& bgr, double t_s, const cuas::PredLos& cue,
                                  bool run_detector = true, bool allow_lock = true);

  std::string backend() const { return det_ ? det_->backend() : "none"; }
  void reset();

 private:
  std::unique_ptr<Detector> det_;
  PipelineConfig cfg_;
  OcSort tracker_;
  cuas::MnConfirm confirm_;
  cuas::BirdUasDiscrim discrim_;
  double last_az_ = 0, last_el_ = 0, last_t_ = -1.0;
  bool have_last_ = false;
  double last_meas_t_ = -1.0;
  cuas::SeekerMeasurement last_good_{};
  double last_yaw_ = 0.0;
  bool have_yaw_ = false;
};

}  // namespace cuas_vision
