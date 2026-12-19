#include "cuas_vision/pipeline.hpp"
#include "cuas_vision/frame_source.hpp"
#include "cuas_vision/ocsort.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using namespace cuas;
using namespace cuas_vision;

namespace {
void sil_lock_gates(PipelineConfig* cfg) {
  cfg->lock.min_conf = 0.15f;
  cfg->lock.min_box_area_px = 4.f;
  cfg->lock.min_box_side_px = 2.f;
  cfg->lock.lock_quality_min = 0.15f;
  cfg->lock.associate_conf_min = 0.10f;
}
}  // namespace

TEST(OcSort, TracksMovingBox) {
  OcSort tr;
  ImageDetection d;
  d.u = 100;
  d.v = 120;
  d.w = 12;
  d.h = 10;
  d.score = 0.9;
  auto a = tr.update({d});
  ASSERT_EQ(a.size(), 1u);
  d.u = 108;
  auto b = tr.update({d});
  ASSERT_FALSE(b.empty());
  EXPECT_EQ(b.front().id, a.front().id);
}

TEST(VisionPipeline, SyntheticHandoverAndLoss) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_range_m = 25.0;
  cfg.handover.min_quality = 0.2;
  cfg.handover.los_gate_rad = 0.08;
  cfg.handover.sigma_px = 16.0;
  cfg.gates.track_confirm_m = 3;
  cfg.gates.track_confirm_n = 5;
  cfg.gates.q_lock_min = 0.2;
  sil_lock_gates(&cfg);
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(4), cfg);
  SyntheticScene scene(cam, 0.40);

  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  own.yaw_rad = 0.0;
  KinematicState tgt;
  tgt.p = {80, 0, -20};

  PredLos cue = predict_los(own, tgt, 42);
  ASSERT_TRUE(cue.valid);

  bool locked = false;
  for (int i = 0; i < 12; ++i) {
    const auto img = scene.render(own, tgt, true);
    const auto m = pipe.process(img, 0.025 * i, cue, true);
    if (m.locked) {
      locked = true;
      EXPECT_TRUE(m.associated);
      EXPECT_NEAR(m.range_m, cue.range_m, 1e-6);  // uplink range, not bbox
      break;
    }
  }
  EXPECT_TRUE(locked);

  pipe.reset();
  int misses = 0;
  for (int i = 0; i < 8; ++i) {
    const auto img = scene.render(own, tgt, false);
    const auto m = pipe.process(img, 1.0 + 0.025 * i, cue, true);
    if (!m.locked) {
      ++misses;
    }
  }
  EXPECT_GE(misses, 5);
}

TEST(VisionPipeline, TenKmCueDoesNotLock) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_quality = 0.1;
  sil_lock_gates(&cfg);
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(4), cfg);
  SyntheticScene scene(cam, 0.40);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {10000, 0, -80};
  const auto cue = predict_los(own, tgt, 7);
  const auto img = scene.render(own, tgt, true);
  bool ever = false;
  for (int i = 0; i < 8; ++i) {
    ever = ever || pipe.process(img, 0.025 * i, cue, true).locked;
  }
  EXPECT_FALSE(ever);
}

TEST(VisionPipeline, CoastHoldsAssociatedThenDrops) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_range_m = 25.0;
  cfg.handover.min_quality = 0.2;
  cfg.handover.los_gate_rad = 0.08;
  cfg.handover.sigma_px = 16.0;
  cfg.gates.q_lock_min = 0.2;
  sil_lock_gates(&cfg);
  cfg.lock.t_coast_s = 0.5f;
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(4), cfg);
  SyntheticScene scene(cam, 0.40);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {80, 0, -20};
  PredLos cue = predict_los(own, tgt, 42);

  bool locked = false;
  for (int i = 0; i < 12; ++i) {
    if (pipe.process(scene.render(own, tgt, true), 0.025 * i, cue, true).locked) {
      locked = true;
      break;
    }
  }
  ASSERT_TRUE(locked);

  const auto empty = scene.render(own, tgt, false);
  const auto coast = pipe.process(empty, 0.40, cue, true);
  EXPECT_TRUE(coast.associated);
  EXPECT_FALSE(coast.locked);

  const auto dropped = pipe.process(empty, 0.40 + 0.51, cue, true);
  EXPECT_FALSE(dropped.associated);
  EXPECT_FALSE(dropped.locked);
}

TEST(VisionPipeline, ProductionGatesRejectTinyBlob) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_range_m = 25.0;
  cfg.handover.min_quality = 0.2;
  cfg.handover.los_gate_rad = 0.2;
  cfg.handover.sigma_px = 32.0;
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(1), cfg);
  cv::Mat img(480, 640, CV_8UC3, cv::Scalar(220, 220, 220));
  cv::rectangle(img, {318, 238, 4, 4}, cv::Scalar(10, 10, 10), cv::FILLED);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {80, 0, -20};
  PredLos cue = predict_los(own, tgt, 9);
  bool ever = false;
  for (int i = 0; i < 8; ++i) {
    ever = ever || pipe.process(img, 0.025 * i, cue, true).locked;
  }
  EXPECT_FALSE(ever);
}
