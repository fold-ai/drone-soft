// Vision-pipeline lock proof: scripted boxes at 1 m / 2–3 m UAS vs bird size/class.

#include "cuas_core/camera_model.hpp"
#include "cuas_vision/frame_source.hpp"
#include "cuas_vision/pipeline.hpp"

#include <gtest/gtest.h>
#include <memory>
#include <opencv2/core.hpp>

using namespace cuas;
using namespace cuas_vision;

namespace {

class ScriptedDetector : public Detector {
 public:
  std::vector<ImageDetection> next;
  std::vector<ImageDetection> detect(const cv::Mat&) override { return next; }
  std::string backend() const override { return "scripted"; }
};

PipelineConfig proof_cfg(const CameraModel& cam) {
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover = handover_from_gates(cfg.gates);
  cfg.handover.min_range_m = 25.0;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.sigma_px = 8.0;
  cfg.handover.los_gate_rad = 0.08;
  return cfg;
}

ImageDetection box_on_cue(const CameraModel& cam, double size_m, double range_m, uint8_t cls) {
  ImageDetection d;
  if (!cam.project(0.0, 0.0, d.u, d.v)) {
    d.u = cam.cx;
    d.v = cam.cy;
  }
  const double span = apparent_span_px(cam, size_m, range_m);
  d.w = span;
  d.h = span;
  d.score = 0.95;
  d.class_id = cls;
  d.class_score = 0.95;
  return d;
}

PredLos cue_at(double range_m) {
  PredLos cue;
  cue.valid = true;
  cue.track_id = 42;
  cue.az_rad = 0.0;
  cue.el_rad = 0.0;
  cue.yaw_rad = 0.0;
  cue.range_m = range_m;
  cue.closing_mps = 15.0;
  return cue;
}

bool pipeline_locks(double size_m, double range_m, Classification cls) {
  const auto cam = CameraModel::from_fov(1280, 960, 1.745, 1.22);
  auto det = std::make_unique<ScriptedDetector>();
  auto* raw = det.get();
  VisionPipeline pipe(std::move(det), proof_cfg(cam));
  raw->next = {box_on_cue(cam, size_m, range_m, static_cast<uint8_t>(cls))};
  cv::Mat img(cam.height, cam.width, CV_8UC3, cv::Scalar(200, 200, 200));
  const auto cue = cue_at(range_m);
  bool locked = false;
  for (int i = 0; i < 8; ++i) {
    const auto m = pipe.process(img, 0.025 * i, cue, true);
    if (m.locked) {
      locked = true;
      EXPECT_TRUE(m.associated);
      EXPECT_EQ(m.associated_track_id, 42u);
      EXPECT_FALSE(m.range_valid);
      EXPECT_NEAR(m.range_m, range_m, 1e-9);
    }
  }
  return locked;
}

}  // namespace

TEST(LockProofVision, OneMeterAndTwoToThreeMeterUasLock) {
  EXPECT_TRUE(pipeline_locks(1.0, 60.0, Classification::Uas));
  EXPECT_TRUE(pipeline_locks(2.5, 80.0, Classification::Uas));
  EXPECT_TRUE(pipeline_locks(3.0, 80.0, Classification::Uas));
}

TEST(LockProofVision, BirdSizedAndBirdClassDoNotLock) {
  EXPECT_FALSE(pipeline_locks(0.25, 60.0, Classification::Uas));
  EXPECT_FALSE(pipeline_locks(2.5, 60.0, Classification::Bird));
}

TEST(LockProofVision, SyntheticOneMeterBlobLocks) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);  // pixels-on-target at 50 m
  PipelineConfig cfg = proof_cfg(cam);
  cfg.lock.min_conf = 0.15f;
  cfg.lock.min_box_area_px = 16.f;
  cfg.lock.min_box_side_px = 4.f;
  cfg.lock.lock_quality_min = 0.15f;
  cfg.handover.min_quality = 0.15;
  cfg.gates.q_lock_min = 0.15;
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(4), cfg);
  SyntheticScene scene(cam, 1.0);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {50, 0, -20};
  PredLos cue = predict_los(own, tgt, 42);
  bool locked = false;
  for (int i = 0; i < 12; ++i) {
    if (pipe.process(scene.render(own, tgt, true), 0.025 * i, cue, true).locked) {
      locked = true;
      break;
    }
  }
  EXPECT_TRUE(locked);
}

TEST(LockProofVision, SyntheticBirdSizedBlobDoesNotLock) {
  const auto cam = CameraModel::from_fov(640, 480, 1.745, 1.22);
  PipelineConfig cfg = proof_cfg(cam);  // production geometry gates
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(1), cfg);
  SyntheticScene scene(cam, 0.25);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {60, 0, -20};
  PredLos cue = predict_los(own, tgt, 7);
  bool ever = false;
  for (int i = 0; i < 10; ++i) {
    ever = ever || pipe.process(scene.render(own, tgt, true), 0.025 * i, cue, true).locked;
  }
  EXPECT_FALSE(ever);
}
