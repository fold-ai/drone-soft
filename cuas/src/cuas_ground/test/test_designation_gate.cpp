#include "cuas_ground/asterix.hpp"
#include "cuas_ground/designation_gate.hpp"
#include "cuas_ground/radar_plot.hpp"
#include "cuas_ground/radar_source.hpp"
#include "cuas_ground/station.hpp"

#include <gtest/gtest.h>

using namespace cuas;
using namespace cuas_ground;

static DesignateRequest good_drone(double t = 10.0) {
  DesignateRequest r;
  r.track_id = 42;
  r.classification = Classification::Uas;
  r.engage_authorized = true;
  r.last_state.p = {80.0, 2.0, -20.0};
  r.last_state.v = {-12.0, 0.0, 0.0};
  r.covariance = Mat6::Identity();
  r.t_now_s = t;
  r.track_known = true;
  return r;
}

TEST(DesignationGate, AcceptsDroneWithEngage) {
  const auto d = evaluate_designate(good_drone());
  EXPECT_TRUE(d.accepted);
  EXPECT_TRUE(uplink_allowed(d.designation));
}

TEST(DesignationGate, RejectsZeroId) {
  auto r = good_drone();
  r.track_id = 0;
  EXPECT_FALSE(evaluate_designate(r).accepted);
}

TEST(DesignationGate, RejectsUnknownClassUntilOperatorSetsDrone) {
  auto r = good_drone();
  r.classification = Classification::Unknown;
  const auto d = evaluate_designate(r);
  EXPECT_FALSE(d.accepted);
  EXPECT_FALSE(d.raise_inhibit_people);
}

TEST(DesignationGate, BirdIsNoFireTrackKept) {
  auto r = good_drone();
  r.track_id = 7;
  r.classification = Classification::Bird;
  const auto d = evaluate_designate(r);
  EXPECT_FALSE(d.accepted);
  EXPECT_NE(d.reason.find("bird"), std::string::npos);
  EXPECT_FALSE(d.raise_inhibit_people);
}

TEST(DesignationGate, PersonRaisesInhibitAndBlocksDesignate) {
  auto r = good_drone();
  r.track_id = 99;
  r.classification = Classification::Person;
  const auto d = evaluate_designate(r);
  EXPECT_FALSE(d.accepted);
  EXPECT_TRUE(d.raise_inhibit_people);
}

TEST(DesignationGate, RequiresEngageAuthorized) {
  auto r = good_drone();
  r.engage_authorized = false;
  EXPECT_FALSE(evaluate_designate(r).accepted);
}

TEST(DesignationGate, RejectsCoastingTrack) {
  auto r = good_drone();
  r.quality = TrackQuality::Coasting;
  EXPECT_FALSE(evaluate_designate(r).accepted);
}

TEST(DesignationGate, NoUplinkWithoutDesignation) {
  GroundStation st;
  SyntheticRadar radar;
  st.ingest_plots(radar.poll(1.0), 1.0);
  EXPECT_FALSE(st.make_uplink(1.0).has_value());
  EXPECT_FALSE(st.request_arm(42).accepted);
}

TEST(DesignationGate, UplinkOnlyAfterDesignate) {
  GroundStation st;
  SyntheticRadar radar;
  st.ingest_plots(radar.poll(1.0), 1.0);
  const auto d = st.designate(42, Classification::Uas, true, 1.0);
  ASSERT_TRUE(d.accepted);
  const auto u = st.make_uplink(1.05);
  ASSERT_TRUE(u.has_value());
  EXPECT_EQ(u->track_id, 42u);
  EXPECT_EQ(u->classification, Classification::Uas);
  EXPECT_TRUE(u->engage_authorized);
  // Filter predicted to publish epoch; t_valid is that epoch, not a guessed TOA.
  EXPECT_NEAR(u->t_valid_s, 1.05, 1e-3);
  EXPECT_NEAR(u->t_sent_s, 1.05, 1e-9);
  EXPECT_EQ(u->t_receive_s, 0.0);
  EXPECT_EQ(u->uplink_latency_ns, 0u);
  EXPECT_GT(u->age_since_plot_s, 0.04f);  // plot was t_now-0.04 at ingest
}

TEST(SyntheticRadar, HonorsE2eCloseInStartPose) {
  SyntheticRadar::Config cfg;
  cfg.drone_n = 28.0;
  cfg.drone_e = 0.3;
  cfg.drone_d = -7.0;
  cfg.drone_vn = -3.0;
  cfg.bird_n = 22.0;
  cfg.bird_e = 12.0;
  cfg.bird_d = -6.0;
  SyntheticRadar radar(cfg);
  const auto drone = radar.truth(SyntheticRadar::kDroneId);
  EXPECT_NEAR(drone.state.p.x(), 28.0, 1e-9);
  EXPECT_NEAR(drone.state.p.y(), 0.3, 1e-9);
  EXPECT_NEAR(drone.state.p.z(), -7.0, 1e-9);
  EXPECT_NEAR(drone.state.v.x(), -3.0, 1e-9);
  EXPECT_EQ(drone.class_hint, Classification::Uas);
  const auto bird = radar.truth(SyntheticRadar::kBirdId);
  EXPECT_NEAR(bird.state.p.x(), 22.0, 1e-9);
  EXPECT_EQ(bird.class_hint, Classification::Bird);
  EXPECT_EQ(radar.poll(1.0).size(), 3u);
}

TEST(DesignationGate, TwentyHertzSeqMonotonic) {
  GroundStation st;
  SyntheticRadar radar;
  double t = 1.0;
  st.ingest_plots(radar.poll(t), t);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, t).accepted);
  uint32_t last = 0;
  for (int i = 0; i < 20; ++i) {
    t += 0.05;
    st.ingest_plots(radar.poll(t), t);
    const auto u = st.make_uplink(t);
    ASSERT_TRUE(u.has_value());
    EXPECT_GT(u->seq, last);
    last = u->seq;
  }
  EXPECT_EQ(last, 20u);
}

TEST(DesignationGate, CannotDesignateBirdFromStation) {
  GroundStation st;
  SyntheticRadar radar;
  st.ingest_plots(radar.poll(1.0), 1.0);
  const auto d = st.designate(7, Classification::Bird, true, 1.0);
  EXPECT_FALSE(d.accepted);
  EXPECT_FALSE(st.make_uplink(1.0).has_value());
}

TEST(DesignationGate, CannotDesignatePersonFromStation) {
  GroundStation st;
  SyntheticRadar radar;
  st.ingest_plots(radar.poll(1.0), 1.0);
  const auto d = st.designate(99, Classification::Person, true, 1.0);
  EXPECT_FALSE(d.accepted);
  EXPECT_TRUE(st.hitl().inhibit_people);
}

TEST(DesignationGate, OperatorMustClassifyDrone) {
  EXPECT_EQ(operator_verdict(Classification::Uas), OperatorVerdict::EngageOk);
  EXPECT_EQ(operator_verdict(Classification::Bird), OperatorVerdict::TrackNoFire);
  EXPECT_EQ(operator_verdict(Classification::Person), OperatorVerdict::InhibitPeople);
  EXPECT_STREQ(operator_class_name(Classification::Uas), "drone");
}

TEST(DesignationGate, ArmRejectedUntilDesignation) {
  GroundStation st;
  SyntheticRadar radar;
  st.ingest_plots(radar.poll(1.0), 1.0);
  EXPECT_FALSE(st.request_arm(42).accepted);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_site_clear(true);
  EXPECT_TRUE(st.request_arm(42).accepted);
}

TEST(DesignationGate, Asterix048DoesNotInventPlots) {
  AsterixDecoder dec;
  uint8_t cat048[8] = {kAsterixCat048, 0, 8, 0, 0, 0, 0, 0};
  const auto plots = dec.decode(cat048, sizeof(cat048));
  EXPECT_TRUE(plots.empty());
  EXPECT_FALSE(dec.last_error().empty());
}

TEST(DesignationGate, Asterix062DecoderFeedsStationPlot) {
  RadarPlot p;
  p.track_id = 42;
  p.t_valid_s = 3.0;
  p.p_ned = {40.0, 1.0, -12.0};
  p.cartesian_valid = true;
  p.v_ned = {-5.0, 0.0, 0.0};
  p.velocity_valid = true;
  p.classification = Classification::Uas;
  const auto bytes = encode_cat062(p);
  AsterixDecoder dec;
  const auto out = dec.decode(bytes.data(), bytes.size());
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].track_id, 42u);
  EXPECT_NEAR(out[0].state.p.x(), 40.0, 1.0);
}

TEST(DesignationGate, LabAsterixInjectsPlot) {
  StationPlot in;
  in.track_id = 42;
  in.t_valid_s = 3.0;
  in.state.p = {10.0, 1.0, -5.0};
  in.state.v = {-4.0, 0.0, 0.0};
  in.class_hint = Classification::Uas;
  in.snr_db = 15.f;
  const auto packed = pack_lab_plot(in);
  AsterixDecoder dec;
  const auto out = dec.decode(reinterpret_cast<const uint8_t*>(&packed), sizeof(packed));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].track_id, 42u);
  EXPECT_EQ(out[0].class_hint, Classification::Uas);
}

TEST(DesignationGate, ClassificationFilterNames) {
  Classification c;
  ASSERT_TRUE(parse_operator_class("drone", &c));
  EXPECT_EQ(c, Classification::Uas);
  ASSERT_TRUE(parse_operator_class("bird", &c));
  EXPECT_EQ(c, Classification::Bird);
  ASSERT_TRUE(parse_operator_class("person", &c));
  EXPECT_EQ(c, Classification::Person);
}

TEST(SilRadioDropout, MuteThenRestore) {
  EXPECT_FALSE(SyntheticRadar::sil_radio_dropout(5.9, 6.0, 6.8));
  EXPECT_TRUE(SyntheticRadar::sil_radio_dropout(6.0, 6.0, 6.8));
  EXPECT_TRUE(SyntheticRadar::sil_radio_dropout(6.4, 6.0, 6.8));
  EXPECT_FALSE(SyntheticRadar::sil_radio_dropout(6.8, 6.0, 6.8));
  EXPECT_FALSE(SyntheticRadar::sil_radio_dropout(7.0, 6.0, 6.8));
  EXPECT_FALSE(SyntheticRadar::sil_radio_dropout(1.0, 0.0, 0.0));
  EXPECT_TRUE(SyntheticRadar::sil_radio_dropout(10.0, 6.0, 0.0));  // no restore
}

TEST(SilRadioDropout, StopsUplinkPacketsWhileMuted) {
  GroundStation st;
  SyntheticRadar radar;
  st.ingest_plots(radar.poll(1.0), 1.0);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  ASSERT_TRUE(st.make_uplink(1.0).has_value());
  radar.set_dropout(42, true);
  const auto dropped = radar.poll(1.2);
  bool saw_drone = false;
  for (const auto& p : dropped) {
    saw_drone |= p.track_id == 42;
  }
  EXPECT_FALSE(saw_drone);
}
