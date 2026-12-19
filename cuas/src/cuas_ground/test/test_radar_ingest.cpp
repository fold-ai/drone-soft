#include "cuas_ground/asterix.hpp"
#include "cuas_ground/json_plots.hpp"
#include "cuas_ground/radar_ingest.hpp"
#include "cuas_ground/sil_radar.hpp"

#include "cuas_core/kinematics.hpp"

#include <cmath>
#include <cstdint>
#include <gtest/gtest.h>
#include <string>
#include <vector>

using cuas_ground::RadarPlot;
using cuas_ground::SilRadar;
using cuas_ground::SilRadarConfig;

TEST(JsonPlots, CartesianUasRoundTrip) {
  const std::string js =
      R"({"track_id":42,"seq":7,"t_valid_s":10.5,"n":80.0,"e":2.0,"d":-20.0,)"
      R"("vn":-12.0,"ve":0.1,"vd":0.0,"snr_db":18.0,"sigma_m":2.0,"class":"uas"})";
  std::vector<RadarPlot> plots;
  ASSERT_TRUE(cuas_ground::parse_json_plots(js, &plots));
  ASSERT_EQ(plots.size(), 1u);
  EXPECT_EQ(plots[0].track_id, 42u);
  EXPECT_EQ(plots[0].plot_seq, 7u);
  EXPECT_NEAR(plots[0].t_valid_s, 10.5, 1e-9);
  EXPECT_NEAR(plots[0].p_ned.x(), 80.0, 1e-9);
  EXPECT_NEAR(plots[0].p_ned.z(), -20.0, 1e-9);
  EXPECT_EQ(plots[0].classification, cuas::Classification::Uas);

  const auto again = cuas_ground::encode_json_plot(plots[0]);
  std::vector<RadarPlot> back;
  ASSERT_TRUE(cuas_ground::parse_json_plots(again, &back));
  EXPECT_EQ(back[0].classification, cuas::Classification::Uas);
  EXPECT_NEAR(back[0].p_ned.x(), 80.0, 1e-5);
}

TEST(JsonPlots, ArrayUasAndBird) {
  const std::string js = R"({"plots":[
    {"track_id":42,"t_valid_s":1.0,"n":50,"e":0,"d":-15,"class":"uas","sigma_m":1.5},
    {"track_id":99,"t_valid_s":1.0,"n":40,"e":12,"d":-8,"class":"bird","sigma_m":2.5}
  ]})";
  std::vector<RadarPlot> plots;
  ASSERT_TRUE(cuas_ground::parse_json_plots(js, &plots));
  ASSERT_EQ(plots.size(), 2u);
  EXPECT_EQ(plots[0].classification, cuas::Classification::Uas);
  EXPECT_EQ(plots[1].classification, cuas::Classification::Bird);
  EXPECT_NE(plots[0].track_id, plots[1].track_id);
}

TEST(JsonPlots, PolarConvertsToNed) {
  RadarPlot p;
  p.track_id = 1;
  p.t_valid_s = 2.0;
  p.polar_valid = true;
  p.range_m = 100.0;
  p.az_rad = 0.0;
  p.el_rad = 0.0;
  ASSERT_TRUE(cuas_ground::resolve_position(&p));
  EXPECT_NEAR(p.p_ned.x(), 100.0, 1e-9);
  EXPECT_NEAR(p.p_ned.y(), 0.0, 1e-9);
}

TEST(JsonPlots, RejectsGarbage) {
  std::vector<RadarPlot> plots;
  EXPECT_FALSE(cuas_ground::parse_json_plots("not json", &plots));
  EXPECT_FALSE(cuas_ground::parse_json_plots("", &plots));
}

TEST(PlotToTrack, UsesSensorTimeNotReceiveTime) {
  RadarPlot p;
  p.track_id = 42;
  p.plot_seq = 3;
  p.t_valid_s = 10.00;
  p.p_ned = {80.0, 2.0, -20.0};
  p.cartesian_valid = true;
  p.v_ned = {-12.0, 0.0, 0.0};
  p.velocity_valid = true;
  p.classification = cuas::Classification::Uas;
  p.sigma_m = 2.0;
  p.snr_db = 18.f;

  const auto u = cuas_ground::plot_to_track(p, 10.04);
  ASSERT_TRUE(u.has_value());
  EXPECT_NEAR(u->t_valid_s, 10.00, 1e-12);  // never "latest as now"
  EXPECT_NEAR(u->age_since_plot_s, 0.04f, 1e-5);
  EXPECT_EQ(u->classification, cuas::Classification::Uas);
  EXPECT_TRUE(u->engage_authorized);
  EXPECT_NEAR(u->covariance(0, 0), 4.0, 1e-9);
}

TEST(PlotToTrack, DropsStalePast500ms) {
  RadarPlot p;
  p.track_id = 42;
  p.t_valid_s = 1.0;
  p.p_ned = {10.0, 0.0, -5.0};
  p.cartesian_valid = true;
  p.classification = cuas::Classification::Uas;
  EXPECT_FALSE(cuas_ground::plot_to_track(p, 1.0 + 0.51).has_value());
  EXPECT_TRUE(cuas_ground::plot_to_track(p, 1.0 + 0.10).has_value());
}

TEST(PlotToTrack, BirdNotEngageAuthorized) {
  RadarPlot p;
  p.track_id = 99;
  p.t_valid_s = 1.0;
  p.p_ned = {40.0, 8.0, -6.0};
  p.cartesian_valid = true;
  p.classification = cuas::Classification::Bird;
  const auto u = cuas_ground::plot_to_track(p, 1.02);
  ASSERT_TRUE(u.has_value());
  EXPECT_EQ(u->classification, cuas::Classification::Bird);
  EXPECT_FALSE(u->engage_authorized);
}

TEST(PlotToTrack, RejectsZeroTrackId) {
  RadarPlot p;
  p.t_valid_s = 1.0;
  p.p_ned = {1, 0, -1};
  p.cartesian_valid = true;
  EXPECT_FALSE(cuas_ground::plot_to_track(p, 1.0).has_value());
}

TEST(AsterixCat062, CartesianRoundTrip) {
  RadarPlot p;
  p.track_id = 42;
  p.t_valid_s = 12.0;
  p.p_ned = {80.0, 2.0, -20.0};
  p.cartesian_valid = true;
  p.v_ned = {-12.0, 0.5, 0.2};
  p.velocity_valid = true;
  p.classification = cuas::Classification::Uas;
  p.sac = 1;
  p.sic = 2;

  const auto bytes = cuas_ground::encode_cat062(p);
  ASSERT_GE(bytes.size(), 4u);
  EXPECT_EQ(bytes[0], 62);
  std::vector<RadarPlot> out;
  ASSERT_TRUE(cuas_ground::decode_asterix(bytes, &out));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].track_id, 42u);
  EXPECT_EQ(out[0].asterix_cat, 62);
  EXPECT_NEAR(out[0].t_valid_s, 12.0, 1.0 / 128.0 + 1e-9);
  EXPECT_NEAR(out[0].p_ned.x(), 80.0, 0.5);  // LSB 0.5 m
  EXPECT_NEAR(out[0].p_ned.y(), 2.0, 0.5);
  EXPECT_NEAR(out[0].p_ned.z(), -20.0, 2.0);  // geometric alt LSB 6.25 ft
  EXPECT_NEAR(out[0].v_ned.x(), -12.0, 0.3);
}

TEST(AsterixCat048, PolarRoundTrip) {
  RadarPlot p;
  p.track_id = 7;
  p.t_valid_s = 5.0;
  p.polar_valid = true;
  p.range_m = 1000.0;
  p.az_rad = 0.2;
  p.el_rad = 0.1;
  p.doppler_valid = true;
  p.range_rate_mps = -15.0;
  p.p_ned = cuas::los_from_az_el(p.az_rad, p.el_rad) * p.range_m;
  p.cartesian_valid = true;

  const auto bytes = cuas_ground::encode_cat048(p);
  EXPECT_EQ(bytes[0], 48);
  std::vector<RadarPlot> out;
  ASSERT_TRUE(cuas_ground::decode_asterix(bytes, &out));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].track_id, 7u);
  EXPECT_EQ(out[0].asterix_cat, 48);
  EXPECT_NEAR(out[0].range_m, 1000.0, 8.0);  // RHO LSB ~7.2 m
  EXPECT_NEAR(out[0].az_rad, 0.2, 2e-4);
  EXPECT_TRUE(out[0].doppler_valid);
}

TEST(Asterix, RejectsTruncatedAndUnknownCat) {
  std::vector<RadarPlot> out;
  const uint8_t trunc[] = {62, 0, 20, 0x80};
  EXPECT_FALSE(cuas_ground::decode_asterix(trunc, sizeof(trunc), &out));
  const uint8_t bad_cat[] = {1, 0, 4, 0};
  EXPECT_FALSE(cuas_ground::decode_asterix(bad_cat, sizeof(bad_cat), &out));
}

TEST(IngestBytes, AutoDetectJsonAndAsterix) {
  const std::string js = R"({"track_id":5,"t_valid_s":1,"n":10,"e":0,"d":-2,"class":"uas"})";
  std::vector<RadarPlot> plots;
  ASSERT_TRUE(cuas_ground::ingest_bytes(js, &plots));
  EXPECT_EQ(plots[0].track_id, 5u);

  RadarPlot p;
  p.track_id = 9;
  p.t_valid_s = 3.0;
  p.p_ned = {30.0, 1.0, -8.0};
  p.cartesian_valid = true;
  plots.clear();
  ASSERT_TRUE(cuas_ground::ingest_bytes(cuas_ground::encode_cat062(p).data(),
                                       cuas_ground::encode_cat062(p).size(), &plots));
  EXPECT_EQ(plots[0].track_id, 9u);
}

TEST(SilRadar, UasSigmaIsOneToThreeMetres) {
  EXPECT_NEAR(cuas_ground::clamp_uas_sigma_m(0.2), 1.0, 1e-12);
  EXPECT_NEAR(cuas_ground::clamp_uas_sigma_m(9.0), 3.0, 1e-12);
  EXPECT_NEAR(cuas_ground::clamp_uas_sigma_m(2.0), 2.0, 1e-12);

  SilRadarConfig cfg;
  cfg.uas_sigma_m = 2.0;
  cfg.seed = 42;
  SilRadar sil(cfg);
  cuas::KinematicState truth;
  truth.p = {80.0, 2.0, -20.0};
  truth.v = {-12.0, 0.0, 0.0};

  double acc = 0.0;
  const int n = 400;
  for (int i = 0; i < n; ++i) {
    const auto plot = sil.inject_uas(truth, 1.0, static_cast<uint32_t>(i + 1));
    EXPECT_EQ(plot.classification, cuas::Classification::Uas);
    EXPECT_EQ(plot.track_id, 42u);
    acc += (plot.p_ned - truth.p).squaredNorm();
    const auto u = cuas_ground::plot_to_track(plot, 1.04);
    ASSERT_TRUE(u.has_value());
    EXPECT_NEAR(u->t_valid_s, 1.0, 1e-12);
    EXPECT_TRUE(u->engage_authorized);
  }
  const double rms = std::sqrt(acc / (3.0 * n));  // per-axis RMS
  EXPECT_GT(rms, 0.5);
  EXPECT_LT(rms, 3.5);
  EXPECT_NEAR(rms, 2.0, 0.6);
}

TEST(SilRadar, BirdTrackDistinctFromUas) {
  SilRadar sil;
  cuas::KinematicState uas;
  uas.p = {80.0, 0.0, -18.0};
  uas.v = {-12.0, 0.0, 0.0};
  cuas::KinematicState bird;
  bird.p = {40.0, 15.0, -8.0};
  bird.v = {4.0, 1.0, 0.0};

  const auto up = sil.inject_uas(uas, 2.0, 1);
  const auto bp = sil.inject_bird(bird, 2.0, 1);
  EXPECT_EQ(up.classification, cuas::Classification::Uas);
  EXPECT_EQ(bp.classification, cuas::Classification::Bird);
  EXPECT_NE(up.track_id, bp.track_id);

  const auto ut = cuas_ground::plot_to_track(up, 2.04);
  const auto bt = cuas_ground::plot_to_track(bp, 2.04);
  ASSERT_TRUE(ut && bt);
  EXPECT_TRUE(ut->engage_authorized);
  EXPECT_FALSE(bt->engage_authorized);

  // Bird must not overwrite the UAS engage track.
  EXPECT_EQ(ut->track_id, 42u);
  EXPECT_EQ(bt->track_id, 99u);
}

TEST(SilRadar, JsonThenTrackPreservesBirdClass) {
  SilRadar sil;
  cuas::KinematicState bird;
  bird.p = {25.0, 8.0, -6.0};
  const auto plot = sil.inject_bird(bird, 4.0, 11);
  const auto js = cuas_ground::encode_json_plot(plot);
  std::vector<RadarPlot> parsed;
  ASSERT_TRUE(cuas_ground::parse_json_plots(js, &parsed));
  const auto u = cuas_ground::plot_to_track(parsed[0], 4.05);
  ASSERT_TRUE(u.has_value());
  EXPECT_EQ(u->classification, cuas::Classification::Bird);
  EXPECT_FALSE(u->engage_authorized);
}

TEST(SilRadar, Cat062ThenTrackKeepsTvalid) {
  SilRadarConfig cfg;
  cfg.uas_sigma_m = 1.0;
  SilRadar sil(cfg);
  cuas::KinematicState truth;
  truth.p = {120.0, -3.0, -25.0};
  truth.v = {-8.0, 0.2, 0.0};
  auto plot = sil.inject_uas(truth, 8.0, 4);
  const auto bytes = cuas_ground::encode_cat062(plot);
  std::vector<RadarPlot> decoded;
  ASSERT_TRUE(cuas_ground::decode_asterix(bytes, &decoded));
  const auto u = cuas_ground::plot_to_track(decoded[0], 8.04);
  ASSERT_TRUE(u.has_value());
  EXPECT_NEAR(u->t_valid_s, 8.0, 1.0 / 128.0 + 1e-9);
  EXPECT_NEAR(u->state.p.x(), truth.p.x(), 4.0);  // 1 m SIL + CAT 062 LSB
}
