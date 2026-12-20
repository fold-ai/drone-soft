#include "cuas_vision/pipeline.hpp"
#include "cuas_vision/detector.hpp"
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
  cfg->lock.enforce_size_class = false;
  // Blob SIL may be 0.4–1.0 m. Production discrim is 1–3 m Group 1/2.
  cfg->gates.target_size_m_min = 0.15;
  cfg->gates.target_size_m_max = 8.0;
  cfg->gates.target_size_m_default = 0.40;
  cfg->gates.aspect_max = 8.0;
  cfg->gates.smoothness_min = 0.20;
  cfg->gates.kinematics_min = 0.20;
  cfg->gates.discrim_fused_min = 0.20;
}

class FakeDetector final : public Detector {
 public:
  std::vector<ImageDetection> next;
  std::vector<ImageDetection> detect(const cv::Mat&) override { return next; }
  std::string backend() const override { return "fake"; }
};
}  // namespace

TEST(BlobUasDetector, ElongatedIsBirdSquareIsUas) {
  BlobUasDetector det(8);
  cv::Mat sky(480, 640, CV_8UC3, cv::Scalar(210, 200, 190));
  cv::rectangle(sky, {300, 220, 22, 20}, cv::Scalar(25, 25, 28), cv::FILLED);
  auto uas = det.detect(sky);
  ASSERT_FALSE(uas.empty());
  EXPECT_EQ(uas.front().class_id, static_cast<uint8_t>(Classification::Uas));

  cv::Mat sky2(480, 640, CV_8UC3, cv::Scalar(210, 200, 190));
  cv::ellipse(sky2, {320, 240}, {28, 2}, 12.0, 0.0, 360.0, cv::Scalar(40, 52, 65), cv::FILLED);
  auto bird = det.detect(sky2);
  ASSERT_FALSE(bird.empty());
  EXPECT_EQ(bird.front().class_id, static_cast<uint8_t>(Classification::Bird));
}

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

TEST(VisionPipeline, TubeFovBlocksLockUntilAirborne) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_range_m = 25.0;
  cfg.handover.min_quality = 0.2;
  sil_lock_gates(&cfg);
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(8), cfg);
  SyntheticScene scene(cam, 1.5);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {80, 0, -20};
  const auto cue = predict_los(own, tgt, 42);
  ASSERT_TRUE(cue.valid);

  SyntheticActors tube;
  tube.drone_wingspan_m = 1.5;
  tube.tube_occluded = true;
  bool locked_in_tube = false;
  for (int i = 0; i < 12; ++i) {
    locked_in_tube =
        locked_in_tube || pipe.process(scene.render(own, tgt, tube), 0.025 * i, cue, true).locked;
    locked_in_tube = locked_in_tube || pipe.process(scene.render(own, tgt, true), 0.025 * i, cue,
                                                    true, false)
                                          .locked;
  }
  EXPECT_FALSE(locked_in_tube);

  bool locked_airborne = false;
  for (int i = 0; i < 12; ++i) {
    if (pipe.process(scene.render(own, tgt, true), 1.0 + 0.025 * i, cue, true, true).locked) {
      locked_airborne = true;
      break;
    }
  }
  EXPECT_TRUE(locked_airborne);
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
  EXPECT_TRUE(coast.in_fov);
  EXPECT_TRUE(coast.locked);  // brief miss, predicted LOS still in FOV

  const auto dropped = pipe.process(empty, 0.40 + 0.51, cue, true);
  EXPECT_FALSE(dropped.associated);
  EXPECT_FALSE(dropped.locked);
}

TEST(VisionPipeline, OneToThreeMeterDroneLocksBirdDoesNot) {
  const auto cam = CameraModel::from_fov(640, 480, 1.745, 1.22);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 80.0;
  cfg.handover.min_range_m = 1.0;
  cfg.handover.min_quality = 0.2;
  cfg.handover.los_gate_rad = 0.12;
  cfg.handover.sigma_px = 16.0;
  cfg.gates.target_size_m_default = 2.0;
  cfg.gates.q_lock_min = 0.2;
  sil_lock_gates(&cfg);
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(8), cfg);
  SyntheticScene scene(cam, 2.0);
  SyntheticActors actors;
  actors.drone_wingspan_m = 2.0;
  actors.drone_visible = true;
  actors.bird_enabled = true;
  actors.bird_wingspan_m = 0.90;
  actors.bird_az_offset_rad = 0.42;

  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -5};
  KinematicState tgt;
  tgt.p = {28, 0.3, -7};
  PredLos cue = predict_los(own, tgt, 42);
  ASSERT_TRUE(cue.valid);
  EXPECT_GT(cue.range_m, 1.0);
  EXPECT_LT(cue.range_m, 40.0);

  bool locked = false;
  Classification locked_class = Classification::Unknown;
  for (int i = 0; i < 16; ++i) {
    const auto m = pipe.process(scene.render(own, tgt, actors), 0.025 * i, cue, true);
    if (m.locked) {
      locked = true;
      locked_class = m.classification;
      EXPECT_NE(m.classification, Classification::Bird);
      break;
    }
    EXPECT_FALSE(m.locked && m.classification == Classification::Bird);
  }
  EXPECT_TRUE(locked);
  EXPECT_EQ(locked_class, Classification::Uas);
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

TEST(OcSort, YawCompensateShiftsLeft) {
  OcSort tr;
  ImageDetection d;
  d.u = 320;
  d.v = 240;
  d.w = 20;
  d.h = 16;
  d.score = 0.9;
  tr.update({d});
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  tr.compensate_yaw(0.1, cam);
  ASSERT_FALSE(tr.tracks().empty());
  EXPECT_LT(tr.tracks().front().box.u, 320.0);
}

TEST(VisionPipeline, BirdRejectsLock) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_range_m = 25.0;
  cfg.handover.min_quality = 0.2;
  sil_lock_gates(&cfg);
  auto fake = std::make_unique<FakeDetector>();
  FakeDetector* raw = fake.get();
  VisionPipeline pipe(std::move(fake), cfg);
  ImageDetection bird;
  cam.project(0.0, 0.0, bird.u, bird.v);
  bird.w = 24;
  bird.h = 18;
  bird.score = 0.99;
  bird.class_id = static_cast<uint8_t>(Classification::Bird);
  raw->next = {bird};
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {80, 0, -20};
  const auto cue = predict_los(own, tgt, 3);
  cv::Mat img(480, 640, CV_8UC3, cv::Scalar(200, 200, 200));
  bool locked = false;
  cuas::Classification last = Classification::Unknown;
  for (int i = 0; i < 10; ++i) {
    const auto m = pipe.process(img, 0.025 * i, cue, true);
    locked = locked || m.locked;
    last = m.classification;
  }
  EXPECT_FALSE(locked);
  EXPECT_EQ(last, Classification::Bird);
}

TEST(VisionPipeline, OneMeterAndThreeMeterLockBirdSizeDoesNot) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  auto run = [&](double size_m) {
    PipelineConfig cfg;
    cfg.cam = cam;
    cfg.handover.r_seeker_m = 400.0;
    cfg.handover.min_range_m = 25.0;
    cfg.handover.min_quality = 0.2;
    cfg.handover.los_gate_rad = 0.08;
    cfg.handover.sigma_px = 16.0;
    cfg.gates.q_lock_min = 0.2;
    sil_lock_gates(&cfg);
    cfg.lock.enforce_size_class = true;
    auto fake = std::make_unique<FakeDetector>();
    FakeDetector* raw = fake.get();
    VisionPipeline pipe(std::move(fake), cfg);
    Ownship own;
    own.valid = true;
    own.state.p = {0, 0, -20};
    KinematicState tgt;
    tgt.p = {80, 0, -20};
    const auto cue = predict_los(own, tgt, 11);
    ImageDetection d;
    cam.project(0.0, 0.0, d.u, d.v);
    d.w = d.h = cam.fx * size_m / std::max(cue.range_m, 1.0);
    d.score = 0.95;
    d.class_id = static_cast<uint8_t>(Classification::Uas);
    raw->next = {d};
    cv::Mat img(480, 640, CV_8UC3, cv::Scalar(200, 200, 200));
    bool locked = false;
    for (int i = 0; i < 14; ++i) {
      locked = locked || pipe.process(img, 0.025 * i, cue, true).locked;
    }
    return locked;
  };
  EXPECT_TRUE(run(1.0));
  EXPECT_TRUE(run(3.0));
  EXPECT_FALSE(run(0.25));
}

TEST(VisionPipeline, HeadingChangeHoldsLock) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_range_m = 25.0;
  cfg.handover.min_quality = 0.2;
  cfg.handover.los_gate_rad = 0.10;
  cfg.handover.sigma_px = 20.0;
  sil_lock_gates(&cfg);
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(4), cfg);
  SyntheticScene scene(cam, 1.0);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {80, 0, -20};
  bool locked = false;
  double t = 0;
  for (int i = 0; i < 12; ++i) {
    const auto cue = predict_los(own, tgt, 5);
    if (pipe.process(scene.render(own, tgt, true), t, cue, true).locked) {
      locked = true;
    }
    t += 0.025;
  }
  ASSERT_TRUE(locked);
  int held = 0;
  for (int i = 0; i < 8; ++i) {
    own.yaw_rad = 0.12;
    const auto cue = predict_los(own, tgt, 5);
    const auto m = pipe.process(scene.render(own, tgt, true), t, cue, true);
    if (m.locked || m.associated) {
      ++held;
    }
    t += 0.025;
  }
  EXPECT_GE(held, 6);
}

TEST(VisionPipeline, FovExitThenYawBackReacquire) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  PipelineConfig cfg;
  cfg.cam = cam;
  cfg.handover.r_seeker_m = 400.0;
  cfg.handover.min_range_m = 25.0;
  cfg.handover.min_quality = 0.2;
  cfg.handover.los_gate_rad = 0.10;
  cfg.handover.sigma_px = 20.0;
  sil_lock_gates(&cfg);
  VisionPipeline pipe(std::make_unique<BlobUasDetector>(4), cfg);
  SyntheticScene scene(cam, 1.0);
  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {80, 0, -20};
  double t = 0;
  bool locked = false;
  for (int i = 0; i < 12; ++i) {
    const auto cue = predict_los(own, tgt, 8);
    locked = locked || pipe.process(scene.render(own, tgt, true), t, cue, true).locked;
    t += 0.025;
  }
  ASSERT_TRUE(locked);

  own.yaw_rad = 0.80;
  const auto cue_off = predict_los(own, tgt, 8);
  auto off = pipe.process(scene.render(own, tgt, true), t, cue_off, true);
  EXPECT_FALSE(off.in_fov);
  EXPECT_LT(off.yaw_err_rad, -0.3);
  t += 0.6;
  off = pipe.process(scene.render(own, tgt, true), t, cue_off, true);
  EXPECT_FALSE(off.locked);

  own.yaw_rad = 0.0;
  bool back = false;
  for (int i = 0; i < 14; ++i) {
    t += 0.025;
    const auto cue = predict_los(own, tgt, 8);
    back = back || pipe.process(scene.render(own, tgt, true), t, cue, true).locked;
  }
  EXPECT_TRUE(back);
}

TEST(VisionPipeline, TwoMeterClassHeadLocksJerkyAndBirdScoreDoNot) {
  const auto cam = CameraModel::from_fov(640, 480, 0.35, 0.26);
  auto make_cfg = [&]() {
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
    cfg.gates.target_size_m_min = 1.0;
    cfg.gates.target_size_m_max = 3.0;
    cfg.gates.target_size_m_default = 2.0;
    cfg.lock.min_conf = 0.15f;
    cfg.lock.min_box_area_px = 4.f;
    cfg.lock.min_box_side_px = 2.f;
    cfg.lock.lock_quality_min = 0.15f;
    cfg.lock.associate_conf_min = 0.10f;
    return cfg;
  };

  Ownship own;
  own.valid = true;
  own.state.p = {0, 0, -20};
  KinematicState tgt;
  tgt.p = {80, 0, -20};
  tgt.v = {-8, 0, 0};
  const auto cue = predict_los(own, tgt, 21);
  const double span = cam.fx * 2.0 / std::max(cue.range_m, 1.0);
  cv::Mat img(cam.height, cam.width, CV_8UC3, cv::Scalar(200, 200, 200));

  auto fake = std::make_unique<FakeDetector>();
  FakeDetector* raw = fake.get();
  VisionPipeline pipe(std::move(fake), make_cfg());
  ImageDetection d;
  cam.project(0.0, 0.0, d.u, d.v);
  d.w = d.h = span;
  d.score = 0.95;
  d.class_id = static_cast<uint8_t>(Classification::Uas);
  d.class_score = 0.95;
  d.p_uas = 0.90;
  d.p_bird = 0.08;
  raw->next = {d};
  bool locked = false;
  for (int i = 0; i < 10; ++i) {
    locked = locked || pipe.process(img, 0.025 * i, cue, true).locked;
  }
  EXPECT_TRUE(locked);

  pipe.reset();
  d.p_uas = 0.55;
  d.p_bird = 0.40;  // Anti-UAV/Halmstad class head: bird mass above 0.30
  raw->next = {d};
  bool bird_score = false;
  for (int i = 0; i < 12; ++i) {
    bird_score = bird_score || pipe.process(img, 1.0 + 0.025 * i, cue, true).locked;
  }
  EXPECT_FALSE(bird_score);

  pipe.reset();
  d.p_uas = 0.90;
  d.p_bird = 0.08;
  bool jerky = false;
  for (int i = 0; i < 12; ++i) {
    ImageDetection j = d;
    j.u += (i % 2 == 0) ? 18.0 : -18.0;
    j.v += (i % 2 == 0) ? -18.0 : 18.0;
    raw->next = {j};
    jerky = jerky || pipe.process(img, 2.0 + 0.025 * i, cue, true).locked;
  }
  EXPECT_FALSE(jerky);

  pipe.reset();
  d.w = cam.fx * 3.0 / std::max(cue.range_m, 1.0);
  d.h = d.w / 7.0;  // gliding-bird aspect
  raw->next = {d};
  bool elongated = false;
  for (int i = 0; i < 12; ++i) {
    elongated = elongated || pipe.process(img, 3.0 + 0.025 * i, cue, true).locked;
  }
  EXPECT_FALSE(elongated);
}
