#include "cuas_ground/cop_api.hpp"
#include "cuas_ground/radar_source.hpp"
#include "cuas_ground/station.hpp"

#include <gtest/gtest.h>

using namespace cuas;
using namespace cuas_ground;

static void seed(GroundStation* st, double t = 1.0) {
  SyntheticRadar radar;
  st->ingest_plots(radar.poll(t), t);
}

TEST(FireGate, RequiresDesignationDeadmanArmLock) {
  GroundStation st;
  seed(&st);
  CopLive live;
  live.seeker_locked = true;
  live.seeker_track_id = 42;

  auto d = evaluate_fire(st, live);
  EXPECT_FALSE(d.accepted);
  EXPECT_NE(d.reason.find("Designation"), std::string::npos);

  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  d = evaluate_fire(st, live);
  EXPECT_FALSE(d.accepted);
  EXPECT_NE(d.reason.find("dead-man"), std::string::npos);

  st.set_deadman(true, 1.0);
  st.tick(1.05);
  d = evaluate_fire(st, live);
  EXPECT_FALSE(d.accepted);
  EXPECT_NE(d.reason.find("arm"), std::string::npos);

  ASSERT_TRUE(st.request_arm(42).accepted);
  live.seeker_locked = false;
  d = evaluate_fire(st, live);
  EXPECT_FALSE(d.accepted);
  EXPECT_NE(d.reason.find("lock"), std::string::npos);

  live.seeker_locked = true;
  d = evaluate_fire(st, live);
  EXPECT_TRUE(d.accepted);
}

TEST(FireGate, BirdAndPersonNeverFire) {
  GroundStation st;
  seed(&st);
  CopLive live;
  live.seeker_locked = true;
  EXPECT_FALSE(st.designate(7, Classification::Bird, true, 1.0).accepted);
  EXPECT_FALSE(st.designate(99, Classification::Person, true, 1.0).accepted);
  EXPECT_TRUE(st.hitl().inhibit_people);
  st.set_inhibit_latch(false);

  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_deadman(true, 1.0);
  st.request_arm(42);
  live.seeker_track_id = 42;
  EXPECT_TRUE(evaluate_fire(st, live).accepted);
  st.set_operator_class(42, Classification::Bird);
  EXPECT_FALSE(evaluate_fire(st, live).accepted);
}

TEST(FireGate, LiveRadarBirdNeverFire) {
  GroundStation st;
  seed(&st);
  CopLive live;
  live.seeker_locked = true;
  live.seeker_track_id = 42;
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_deadman(true, 1.0);
  st.tick(1.05);
  ASSERT_TRUE(st.request_arm(42).accepted);
  EXPECT_TRUE(evaluate_fire(st, live).accepted);

  StationPlot bird = st.track(42)->plot;
  bird.class_hint = Classification::Bird;
  bird.t_valid_s = 1.20;
  bird.state.p = {78.0, 2.0, -20.0};
  st.ingest_plots({bird}, 1.22);
  const auto d = evaluate_fire(st, live);
  EXPECT_FALSE(d.accepted);
  EXPECT_NE(d.reason.find("bird"), std::string::npos);
}

TEST(FireGate, CoastingTrackNeverFire) {
  GroundStation st;
  seed(&st);
  CopLive live;
  live.seeker_locked = true;
  live.seeker_track_id = 42;
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_deadman(true, 1.0);
  st.tick(1.05);
  ASSERT_TRUE(st.request_arm(42).accepted);
  st.set_deadman(true, 2.8);
  st.tick(2.8);
  ASSERT_NE(st.track(42), nullptr);
  EXPECT_TRUE(st.track(42)->plot.quality == TrackQuality::Coasting ||
              st.track(42)->plot.quality == TrackQuality::Lost);
  const auto d = evaluate_fire(st, live);
  EXPECT_FALSE(d.accepted);
  EXPECT_TRUE(d.reason.find("coast") != std::string::npos ||
              d.reason.find("lost") != std::string::npos);
}

TEST(CopApi, StatusJsonHasTracksOwnshipLegalBanner) {
  GroundStation st;
  seed(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_deadman(true, 1.0);
  CopLive live;
  live.air_mode_name = "MIDCOURSE";
  live.air_mode = 2;
  live.ownship_valid = true;
  live.own_n = 10;
  live.own_e = 1;
  live.own_d = -40;
  const auto js = encode_cop_json(st, live);
  EXPECT_NE(js.find("\"legal_banner\":\"NET/INERT — no EMP/HPM\""), std::string::npos);
  EXPECT_NE(js.find("\"air_mode\":\"MIDCOURSE\""), std::string::npos);
  EXPECT_NE(js.find("\"track_id\":42"), std::string::npos);
  EXPECT_NE(js.find("EAGLE-1"), std::string::npos);
  EXPECT_NE(js.find("SCOUT-1"), std::string::npos);
  EXPECT_NE(js.find("\"class\":\"drone\""), std::string::npos);
  EXPECT_NE(js.find("\"class\":\"bird\""), std::string::npos);
  EXPECT_NE(js.find("\"ownship\":{\"valid\":true"), std::string::npos);
  EXPECT_EQ(js.find("EMP coil"), std::string::npos);
  EXPECT_EQ(js.find("HPM waveform"), std::string::npos);
  EXPECT_NE(js.find("\"canister\":{\"phase\":\"STOWED\""), std::string::npos);
  EXPECT_NE(js.find("\"intercept_point\":"), std::string::npos);
  EXPECT_NE(js.find("\"feasible\":"), std::string::npos);
  EXPECT_NE(js.find("\"fire_reason\":"), std::string::npos);
  EXPECT_NE(js.find("\"intercept\":{\"phase\":\"midcourse\""), std::string::npos);
  EXPECT_NE(js.find("\"guidance\":\"radar-pn\""), std::string::npos);
}

TEST(CopApi, InterceptPhaseHandoverThenKillUntilReset) {
  GroundStation st;
  seed(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_deadman(true, 1.0);
  st.tick(1.05);
  ASSERT_TRUE(st.request_arm(42).accepted);
  CopLive live;
  live.air_mode_name = "TERMINAL";
  live.air_mode = static_cast<uint8_t>(Mode::Terminal);
  live.seeker_locked = true;
  live.seeker_track_id = 42;
  live.fire_ok = false;
  auto js = encode_cop_json(st, live);
  EXPECT_NE(js.find("\"phase\":\"handover\""), std::string::npos);
  EXPECT_NE(js.find("\"guidance\":\"seeker-los\""), std::string::npos);

  live.air_mode_name = "ENGAGE_WINDOW";
  live.air_mode = static_cast<uint8_t>(Mode::EngageWindow);
  live.fire_ok = true;
  js = encode_cop_json(st, live);
  EXPECT_NE(js.find("\"phase\":\"kill\""), std::string::npos);

  st.note_fire();
  EXPECT_TRUE(st.snapshot().kill_latched);
  live.air_mode_name = "IDLE";
  live.air_mode = 0;
  js = encode_cop_json(st, live);
  EXPECT_NE(js.find("\"phase\":\"kill\""), std::string::npos);

  CopRequest req;
  req.method = "POST";
  req.path = "/api/reset";
  req.body = "{}";
  const auto r = dispatch_cop(st, &live, req);
  EXPECT_EQ(r.code, 200);
  EXPECT_FALSE(st.snapshot().kill_latched);
  js = encode_cop_json(st, live);
  EXPECT_NE(js.find("\"phase\":\"idle\""), std::string::npos);
  EXPECT_NE(js.find("\"guidance\":\"none\""), std::string::npos);
}

TEST(CopApi, HttpDispatchFireAndAbort) {
  GroundStation st;
  seed(&st);
  CopLive live;
  CopRequest req;
  req.method = "POST";
  req.path = "/api/designate";
  req.body = R"({"track_id":42,"classification":"drone","engage_authorized":true})";
  auto r = dispatch_cop(st, &live, req);
  EXPECT_EQ(r.code, 200);

  req.path = "/api/fire";
  req.body = "{}";
  r = dispatch_cop(st, &live, req);
  EXPECT_EQ(r.code, 400);
  EXPECT_NE(r.body.find("dead-man"), std::string::npos);

  req.path = "/api/deadman";
  req.body = R"({"held":true})";
  r = dispatch_cop(st, &live, req);
  EXPECT_EQ(r.code, 200);
  st.tick(1.05);
  ASSERT_TRUE(st.request_arm(42).accepted);
  live.seeker_locked = true;
  live.seeker_track_id = 42;

  req.path = "/api/fire";
  req.body = "{}";
  r = dispatch_cop(st, &live, req);
  EXPECT_EQ(r.code, 200);
  EXPECT_NE(r.body.find("net/inert"), std::string::npos);
  std::string note;
  EXPECT_EQ(st.take_pending_command(&note), static_cast<uint8_t>(HitlCommand::Fire));

  req.path = "/api/abort";
  r = dispatch_cop(st, &live, req);
  EXPECT_EQ(r.code, 200);
  EXPECT_TRUE(st.hitl().abort_latched);
}

TEST(CopApi, ResetClearsDesignationArmAbort) {
  GroundStation st;
  seed(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_deadman(true, 1.0);
  st.tick(1.05);
  ASSERT_TRUE(st.request_arm(42).accepted);
  st.abort("test abort");
  EXPECT_TRUE(st.hitl().abort_latched);
  EXPECT_TRUE(st.snapshot().designated);

  CopRequest req;
  req.method = "POST";
  req.path = "/api/reset";
  req.body = "{}";
  CopLive live;
  const auto r = dispatch_cop(st, &live, req);
  EXPECT_EQ(r.code, 200);
  EXPECT_FALSE(st.snapshot().designated);
  EXPECT_FALSE(st.hitl().abort_latched);
  EXPECT_FALSE(st.hitl().arm_requested);
  EXPECT_FALSE(st.hitl().rtb_latched);
  EXPECT_FALSE(st.hitl().kill_latched);
  std::string note;
  EXPECT_EQ(st.take_pending_command(&note), static_cast<uint8_t>(HitlCommand::Reset));
}

TEST(CopApi, RtbCommandIsEight) {
  GroundStation st;
  seed(&st);
  st.rtb("RTB");
  EXPECT_TRUE(st.hitl().rtb_latched);
  EXPECT_TRUE(st.hitl().abort_latched);
  EXPECT_FALSE(st.make_uplink(1.0).has_value());
  std::string note;
  EXPECT_EQ(st.take_pending_command(&note), static_cast<uint8_t>(HitlCommand::Rtb));
}

TEST(CopApi, WsAcceptKeyRfc6455) {
  // RFC 6455 example: key dGhlIHNhbXBsZSBub25jZQ== → s3pPLMBiTxaQ9kYGzzhZRbK+xOo=
  EXPECT_EQ(ws_accept_key("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
  const auto frame = ws_text_frame("{\"ok\":true}");
  EXPECT_EQ(static_cast<unsigned char>(frame[0]), 0x81);
}

TEST(CopApi, ParseGetStatus) {
  CopRequest req;
  ASSERT_TRUE(parse_http_request("GET /api/status HTTP/1.1\r\nHost: x\r\n\r\n", &req));
  EXPECT_EQ(req.method, "GET");
  EXPECT_EQ(req.path, "/api/status");
}
