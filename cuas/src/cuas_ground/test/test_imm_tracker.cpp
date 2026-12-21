#include "cuas_ground/asterix.hpp"
#include "cuas_ground/imm_ekf.hpp"
#include "cuas_ground/json_plots.hpp"
#include "cuas_ground/radar_ingest.hpp"
#include "cuas_ground/sil_asterix.hpp"
#include "cuas_ground/sil_radar.hpp"
#include "cuas_ground/station.hpp"
#include "cuas_ground/tracker.hpp"

#include "cuas_core/handoff.hpp"
#include "cuas_core/kinematics.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <string>
#include <vector>

using namespace cuas;
using namespace cuas_ground;

TEST(ImmEkf, TracksConstantVelocity) {
  ImmEkf f;
  Vec3 p{80.0, 2.0, -20.0};
  Vec3 v{-12.0, 0.4, 0.0};
  f.init(p, v, 0.0, 2.0);
  for (int i = 1; i <= 20; ++i) {
    const double t = 0.1 * i;
    const Vec3 z = p + v * t;
    ASSERT_TRUE(f.update_p(z, 1.5, t));
  }
  const auto o = f.output();
  ASSERT_TRUE(o.valid);
  EXPECT_NEAR(o.state.v.x(), -12.0, 2.5);
  EXPECT_NEAR(o.state.p.x(), 80.0 + v.x() * 2.0, 4.0);
  EXPECT_GT(o.mu[0] + o.mu[1] + o.mu[2], 0.99);
}

TEST(ImmEkf, DartRaisesCaProbability) {
  ImmEkf f;
  Vec3 p{40.0, 0.0, -15.0};
  Vec3 v{2.0, 0.0, 0.0};
  f.init(p, v, 0.0, 1.5);
  for (int i = 1; i <= 8; ++i) {
    const double t = 0.1 * i;
    f.update_p(p + v * t, 1.0, t);
  }
  const double mu_ca_cruise = f.output().mu[1];
  Vec3 a{8.0, 0.0, 0.0};
  for (int i = 9; i <= 18; ++i) {
    const double t = 0.1 * i;
    const double tc = t - 0.8;
    const Vec3 z = p + v * t + 0.5 * a * tc * tc;
    f.update_p(z, 1.0, t);
  }
  EXPECT_GT(f.output().mu[1], mu_ca_cruise);
}

TEST(Classify, PersonBirdUas) {
  KinematicState person;
  person.p = {30.0, -10.0, -1.0};
  person.v = {0.4, 0.1, 0.0};
  EXPECT_EQ(classify_kinematics(person, 6.f, Classification::Unknown), Classification::Person);

  KinematicState hover;
  hover.p = {50.0, 0.0, -18.0};
  hover.v = {0.2, 0.1, 0.0};
  EXPECT_EQ(classify_kinematics(hover, 18.f, Classification::Unknown), Classification::Uas);

  KinematicState bird;
  bird.p = {40.0, 12.0, -8.0};
  bird.v = {8.0, 2.0, 0.5};
  EXPECT_EQ(classify_kinematics(bird, 8.f, Classification::Unknown), Classification::Bird);

  KinematicState hinted;
  hinted.p = {10.0, 0.0, -1.0};
  hinted.v = {0.1, 0.0, 0.0};
  EXPECT_EQ(classify_kinematics(hinted, 6.f, Classification::Uas), Classification::Uas);
}

TEST(Tracker, PlotToTrackAndDropStale) {
  GroundTracker tr;
  RadarPlot p;
  p.track_id = 42;
  p.t_valid_s = 1.0;
  p.p_ned = {80.0, 2.0, -20.0};
  p.cartesian_valid = true;
  p.v_ned = {-12.0, 0.0, 0.0};
  p.velocity_valid = true;
  p.classification = Classification::Uas;
  p.sigma_m = 2.0;
  p.plot_seq = 3;
  tr.ingest_radar(p, 1.04);
  ASSERT_NE(tr.find(42), nullptr);
  EXPECT_EQ(tr.find(42)->classification, Classification::Uas);
  EXPECT_EQ(tr.find(42)->plot_seq, 3u);

  RadarPlot stale = p;
  stale.t_valid_s = 1.0;
  stale.plot_seq = 9;
  tr.ingest_radar(stale, 1.0 + 0.6);  // > 500 ms
  EXPECT_EQ(tr.find(42)->plot_seq, 3u);  // stale ignored
}

TEST(Tracker, AssociateAnonymousPlots) {
  TrackerConfig cfg;
  cfg.confirm_hits = 1;
  GroundTracker tr(cfg);
  RadarPlot a;
  a.t_valid_s = 1.0;
  a.p_ned = {20.0, 0.0, -10.0};
  a.cartesian_valid = true;
  a.classification = Classification::Uas;
  tr.ingest_radar(a, 1.02);
  ASSERT_EQ(tr.tracks().size(), 1u);
  const uint64_t id = tr.tracks()[0].track_id;
  RadarPlot b = a;
  b.t_valid_s = 1.1;
  b.p_ned = {19.0, 0.1, -10.0};
  tr.ingest_radar(b, 1.12);
  EXPECT_EQ(tr.tracks().size(), 1u);
  EXPECT_EQ(tr.tracks()[0].track_id, id);
}

TEST(Tracker, CoastThenDrop) {
  TrackerConfig cfg;
  cfg.coast_s = 0.4;
  cfg.drop_s = 0.8;
  cfg.confirm_hits = 1;
  GroundTracker tr(cfg);
  RadarPlot p;
  p.track_id = 5;
  p.t_valid_s = 1.0;
  p.p_ned = {10.0, 0.0, -6.0};
  p.cartesian_valid = true;
  p.classification = Classification::Uas;
  tr.ingest_radar(p, 1.02);
  tr.tick(1.5);
  ASSERT_NE(tr.find(5), nullptr);
  EXPECT_EQ(tr.find(5)->quality, TrackQuality::Coasting);
  tr.tick(2.0);
  EXPECT_EQ(tr.find(5), nullptr);
}

TEST(Tracker, RecordedJsonAndCat062) {
  const std::string recorded = R"({"plots":[
    {"track_id":42,"t_valid_s":1.00,"n":80,"e":2,"d":-20,"vn":-12,"ve":0,"vd":0,"class":"uas","sigma_m":2,"snr_db":18},
    {"track_id":7,"t_valid_s":1.00,"n":60,"e":40,"d":-15,"vn":2,"ve":8,"vd":0,"class":"bird","sigma_m":2.5,"snr_db":8},
    {"track_id":42,"t_valid_s":1.10,"n":78.8,"e":2.0,"d":-20,"vn":-12,"ve":0,"vd":0,"class":"uas","sigma_m":2,"snr_db":18},
    {"track_id":7,"t_valid_s":1.10,"n":60.2,"e":40.8,"d":-15,"vn":2,"ve":8,"vd":0,"class":"bird","sigma_m":2.5,"snr_db":8}
  ]})";
  std::vector<RadarPlot> plots;
  ASSERT_TRUE(parse_json_plots(recorded, &plots));
  GroundTracker tr;
  for (const auto& p : plots) {
    tr.ingest_radar(p, p.t_valid_s + 0.04);
  }
  ASSERT_NE(tr.find(42), nullptr);
  ASSERT_NE(tr.find(7), nullptr);
  EXPECT_EQ(tr.find(42)->classification, Classification::Uas);
  EXPECT_EQ(tr.find(7)->classification, Classification::Bird);

  SilRadar sil;
  KinematicState uas;
  uas.p = {120.0, -3.0, -25.0};
  uas.v = {-8.0, 0.2, 0.0};
  auto plot = sil.inject_uas(uas, 8.0, 4);
  const auto bytes = encode_cat062(plot);
  std::vector<RadarPlot> decoded;
  ASSERT_TRUE(decode_asterix(bytes, &decoded));
  GroundTracker tr2;
  tr2.ingest_radar(decoded[0], 8.04);
  ASSERT_NE(tr2.find(42), nullptr);
  EXPECT_NEAR(tr2.find(42)->t_valid_s, 8.0, 1.0 / 128.0 + 1e-6);
}

TEST(Tracker, SilRadarUasVsBirdVsPerson) {
  SilRadar sil;
  KinematicState uas;
  uas.p = {80.0, 0.0, -18.0};
  uas.v = {-12.0, 0.0, 0.0};
  KinematicState bird;
  bird.p = {40.0, 15.0, -8.0};
  bird.v = {4.0, 1.0, 0.0};
  KinematicState person;
  person.p = {12.0, -4.0, -1.0};
  person.v = {0.5, 0.0, 0.0};

  GroundTracker tr;
  for (int i = 0; i < 6; ++i) {
    const double t = 1.0 + 0.1 * i;
    uas = cv_predict(uas, 0.1);
    bird = cv_predict(bird, 0.1);
    person = cv_predict(person, 0.1);
    tr.ingest_radar(sil.inject_uas(uas, t, static_cast<uint32_t>(i + 1)), t + 0.03);
    tr.ingest_radar(sil.inject_bird(bird, t, static_cast<uint32_t>(i + 1)), t + 0.03);
    tr.ingest_radar(sil.inject_person(person, t, static_cast<uint32_t>(i + 1)), t + 0.03);
  }
  ASSERT_NE(tr.find(42), nullptr);
  ASSERT_NE(tr.find(99), nullptr);
  ASSERT_NE(tr.find(77), nullptr);
  EXPECT_EQ(tr.find(42)->classification, Classification::Uas);
  EXPECT_EQ(tr.find(99)->classification, Classification::Bird);
  EXPECT_EQ(tr.find(77)->classification, Classification::Person);
}

TEST(Tracker, OosmLatePlotWithinBufferIsApplied) {
  TrackerConfig cfg;
  cfg.confirm_hits = 1;
  cfg.enable_oosm = true;
  cfg.oosm_horizon_s = 0.40;
  cfg.stale_horizon_s = 0.50;
  GroundTracker tr(cfg);
  RadarPlot p;
  p.track_id = 42;
  p.t_valid_s = 1.20;
  p.p_ned = {80.0, 0.0, -18.0};
  p.cartesian_valid = true;
  p.classification = Classification::Uas;
  p.plot_seq = 2;
  tr.ingest_radar(p, 1.24);
  ASSERT_EQ(tr.find(42)->plot_seq, 2u);

  RadarPlot late = p;
  late.t_valid_s = 0.90;
  late.p_ned = {83.6, 0.2, -18.0};
  late.plot_seq = 1;
  tr.ingest_radar(late, 1.26);  // receive lag 0.36 < 0.50; filter lag 0.30 < 0.40
  EXPECT_EQ(tr.find(42)->plot_seq, 1u);

  RadarPlot too_old = p;
  too_old.t_valid_s = 0.70;
  too_old.plot_seq = 9;
  tr.ingest_radar(too_old, 1.28);  // receive lag 0.58 > 0.50 stale
  EXPECT_EQ(tr.find(42)->plot_seq, 1u);
}

TEST(Tracker, OosmLatePlotDoesNotYankCurrentEpoch) {
  TrackerConfig cfg;
  cfg.confirm_hits = 1;
  cfg.enable_oosm = true;
  cfg.oosm_horizon_s = 0.40;
  GroundTracker tr(cfg);
  RadarPlot p;
  p.track_id = 42;
  p.t_valid_s = 1.20;
  p.p_ned = {80.0, 0.0, -18.0};
  p.cartesian_valid = true;
  p.v_ned = {-12.0, 0.0, 0.0};
  p.velocity_valid = true;
  p.classification = Classification::Uas;
  p.sigma_m = 1.0;
  p.plot_seq = 2;
  tr.ingest_radar(p, 1.24);
  const double x_now = tr.find(42)->state.p.x();

  RadarPlot late = p;
  late.t_valid_s = 0.90;
  late.p_ned = {83.6, 0.0, -18.0};
  late.v_ned = {-12.0, 0.0, 0.0};
  late.plot_seq = 1;
  tr.ingest_radar(late, 1.26);
  EXPECT_EQ(tr.find(42)->plot_seq, 1u);
  EXPECT_NEAR(tr.find(42)->t_valid_s, 1.20, 1e-9);
  // Retrodict-update-predict: stay near the current epoch (~80), not the late plot as-now (~83.6).
  EXPECT_NEAR(tr.find(42)->state.p.x(), x_now, 6.0);
}

TEST(Tracker, UniqueAssociationOnePlotPerTrack) {
  TrackerConfig cfg;
  cfg.confirm_hits = 1;
  GroundTracker tr(cfg);
  RadarPlot a;
  a.t_valid_s = 1.0;
  a.p_ned = {20.0, 0.0, -10.0};
  a.cartesian_valid = true;
  a.classification = Classification::Uas;
  tr.ingest_radar(a, 1.02);
  ASSERT_EQ(tr.tracks().size(), 1u);
  RadarPlot b;
  b.t_valid_s = 1.0;
  b.p_ned = {21.0, 0.2, -10.0};
  b.cartesian_valid = true;
  b.classification = Classification::Uas;
  RadarPlot c;
  c.t_valid_s = 1.0;
  c.p_ned = {80.0, 40.0, -12.0};
  c.cartesian_valid = true;
  c.classification = Classification::Uas;
  tr.ingest_station_batch({station_from_radar(b), station_from_radar(c)}, 1.04);
  EXPECT_EQ(tr.tracks().size(), 2u);
}

TEST(Tracker, OosmDisabledDropsOutOfSequence) {
  TrackerConfig cfg;
  cfg.confirm_hits = 1;
  cfg.enable_oosm = false;
  GroundTracker tr(cfg);
  RadarPlot p;
  p.track_id = 5;
  p.t_valid_s = 2.0;
  p.p_ned = {10.0, 0.0, -4.0};
  p.cartesian_valid = true;
  p.plot_seq = 4;
  tr.ingest_radar(p, 2.04);
  RadarPlot late = p;
  late.t_valid_s = 1.80;
  late.plot_seq = 3;
  tr.ingest_radar(late, 2.10);
  EXPECT_EQ(tr.find(5)->plot_seq, 4u);
}

TEST(SilUdp, Cat062LoopbackUasAndBird) {
  SilUdpRadarSource::Config cfg;
  cfg.bind_port = 0;
  cfg.wire = SilWire::Cat062;
  cfg.inject_bird = true;
  cfg.inject_person = true;
  cfg.uas_sigma_m = 2.0;
  cfg.seed = 7;
  SilUdpRadarSource src(cfg);
  ASSERT_TRUE(src.ok());
  ASSERT_GT(src.bound_port(), 0);

  auto plots = src.poll(10.0);
  ASSERT_GE(plots.size(), 2u);
  bool saw_uas = false;
  bool saw_bird = false;
  for (const auto& p : plots) {
    if (p.track_id == SyntheticRadar::kDroneId) {
      saw_uas = true;
      EXPECT_EQ(p.class_hint, Classification::Uas);
    }
    if (p.track_id == SyntheticRadar::kBirdId) {
      saw_bird = true;
      EXPECT_EQ(p.class_hint, Classification::Bird);
    }
  }
  EXPECT_TRUE(saw_uas);
  EXPECT_TRUE(saw_bird);

  GroundTracker tr;
  tr.ingest_station_batch(plots, 10.04);
  ASSERT_NE(tr.find(42), nullptr);
  ASSERT_NE(tr.find(7), nullptr);
  EXPECT_EQ(tr.find(42)->classification, Classification::Uas);
  EXPECT_EQ(tr.find(7)->classification, Classification::Bird);
  RadarPlot bird;
  bird.track_id = 7;
  bird.t_valid_s = tr.find(7)->t_valid_s;
  bird.p_ned = tr.find(7)->state.p;
  bird.cartesian_valid = true;
  bird.classification = Classification::Bird;
  const auto bu = plot_to_track(bird, bird.t_valid_s + 0.04);
  ASSERT_TRUE(bu.has_value());
  EXPECT_FALSE(bu->engage_authorized);
}

TEST(SilUdp, JsonWirePreservesPersonClass) {
  SilUdpRadarSource::Config cfg;
  cfg.bind_port = 0;
  cfg.wire = SilWire::Json;
  cfg.inject_bird = false;
  cfg.inject_person = true;
  SilUdpRadarSource src(cfg);
  ASSERT_TRUE(src.ok());
  auto plots = src.poll(3.0);
  bool saw_person = false;
  bool saw_bird = false;
  for (const auto& p : plots) {
    if (p.track_id == SyntheticRadar::kPersonId) {
      saw_person = true;
      EXPECT_EQ(p.class_hint, Classification::Person);
    }
    if (p.track_id == SyntheticRadar::kBirdId) {
      saw_bird = true;
    }
  }
  EXPECT_TRUE(saw_person);
  EXPECT_FALSE(saw_bird);
}

TEST(Station, TrackerFeedsCopTracks) {
  GroundStation st;
  SyntheticRadar radar;
  st.ingest_plots(radar.poll(1.0), 1.0);
  EXPECT_EQ(st.snapshot().radar_track_count, 3u);
  ASSERT_NE(st.track(42), nullptr);
  EXPECT_EQ(st.track(42)->operator_class, Classification::Uas);
  EXPECT_EQ(st.track(7)->operator_class, Classification::Bird);
  EXPECT_EQ(st.track(99)->operator_class, Classification::Person);
}

TEST(Handoff, TrackerThenDelayedUdpExtrapolates) {
  TrackerConfig cfg;
  cfg.confirm_hits = 1;
  GroundTracker tr(cfg);
  const Vec3 p0{80.0, 0.0, -18.0};
  const Vec3 v{-12.0, 0.0, 0.0};
  for (int i = 0; i < 8; ++i) {
    const double t = 1.0 + 0.1 * i;
    RadarPlot p;
    p.track_id = 42;
    p.t_valid_s = t;
    p.p_ned = p0 + v * (t - 1.0);
    p.cartesian_valid = true;
    p.v_ned = v;
    p.velocity_valid = true;
    p.classification = Classification::Uas;
    p.sigma_m = 0.25;
    p.plot_seq = static_cast<uint32_t>(i + 1);
    tr.ingest_radar(p, t + 0.04);  // ingest lag, not stale
  }
  const double t_send = 1.70;
  tr.tick(t_send);
  const auto* ft = tr.find(42);
  ASSERT_NE(ft, nullptr);

  HandoffSource src;
  src.track_id = 42;
  src.seq = 9;
  src.t_plot_s = ft->t_valid_s;
  src.t_state_s = t_send;
  src.state = ft->state;
  src.covariance = ft->covariance;
  src.classification = Classification::Uas;
  const auto u = make_handoff_uplink(src, t_send, t_send);
  ASSERT_TRUE(u.has_value());
  EXPECT_NEAR(u->t_valid_s, t_send, 1e-9);
  EXPECT_EQ(u->uplink_latency_ns, 0u);

  const double delay = 0.030;  // Silvus 10 km class
  HandoffRx rx;
  ASSERT_TRUE(rx.ingest(*u, t_send + delay));
  const auto pred = rx.state_at(t_send + delay);
  ASSERT_TRUE(pred.has_value());
  const double truth_x = p0.x() + v.x() * ((t_send + delay) - 1.0);
  EXPECT_NEAR(pred->p.x(), truth_x, 1.5);
  EXPECT_LT(std::abs(pred->p.x() - truth_x), std::abs(u->state.p.x() - truth_x));
}
