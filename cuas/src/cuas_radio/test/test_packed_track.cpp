#include "cuas_radio/packed_command.hpp"
#include "cuas_radio/packed_track.hpp"

#include <cstdint>
#include <gtest/gtest.h>

TEST(PackedTrack, RoundTrip) {
  cuas::TrackUpdate u;
  u.track_id = 42;
  u.seq = 7;
  u.t_valid_s = 10.5;
  u.t_sent_s = 10.54;
  u.state.p = {1000.0, -3.0, -80.0};
  u.state.v = {-40.0, 1.0, 0.0};
  u.state.accel_valid = true;
  u.state.a = {0.0, 0.2, 0.0};
  u.covariance = cuas::Mat6::Identity() * 4.0;
  u.quality = cuas::TrackQuality::Confirmed;
  u.classification = cuas::Classification::Uas;
  u.snr_db = 18.f;
  u.age_since_plot_s = 0.04f;
  u.time_sync_quality = 3;

  const auto p = cuas_radio::pack(u);
  EXPECT_EQ(p.magic, cuas_radio::kMagic);
  EXPECT_LE(sizeof(p), 512u);  // one datagram, no IP fragmentation
  cuas::TrackUpdate out;
  ASSERT_TRUE(cuas_radio::unpack(p, &out));
  EXPECT_EQ(out.track_id, 42u);
  EXPECT_EQ(out.seq, 7u);
  EXPECT_NEAR(out.t_valid_s, 10.5, 1e-6);
  EXPECT_NEAR(out.state.p.x(), 1000.0, 0.02);
  EXPECT_NEAR(out.state.v.x(), -40.0, 0.02);
  EXPECT_EQ(out.classification, cuas::Classification::Uas);
}

TEST(PackedTrack, RejectsBadMagic) {
  cuas::TrackUpdate u;
  auto p = cuas_radio::pack(u);
  p.magic = 0;
  cuas::TrackUpdate out;
  EXPECT_FALSE(cuas_radio::unpack(p, &out));
}

TEST(PackedTrack, RejectsWrongVersion) {
  cuas::TrackUpdate u;
  auto p = cuas_radio::pack(u);
  p.version = 99;
  cuas::TrackUpdate out;
  EXPECT_FALSE(cuas_radio::unpack(p, &out));
}

TEST(PackedTrack, RejectsTruncatedDatagram) {
  cuas::TrackUpdate u;
  const auto p = cuas_radio::pack(u);
  cuas::TrackUpdate out;
  EXPECT_FALSE(cuas_radio::unpack_bytes(reinterpret_cast<const uint8_t*>(&p), 8, &out));
  EXPECT_TRUE(cuas_radio::unpack_bytes(reinterpret_cast<const uint8_t*>(&p), sizeof(p), &out));
}

TEST(PackedTrack, DatagramFitsOneUdpPayload) {
  EXPECT_LE(sizeof(cuas_radio::PackedTrackUpdate), 512u);
  EXPECT_EQ(sizeof(cuas_radio::PackedTrackUpdate), cuas_radio::kPackedTrackBytes);
  EXPECT_EQ(cuas_radio::kPackedTrackBytes, 108u);  // sil_udp_emu / test_handoff_latency.py twin
}

TEST(PackedTrack, LatestWinsSeq) {
  EXPECT_TRUE(cuas_radio::latest_wins(7, 8));
  EXPECT_FALSE(cuas_radio::latest_wins(8, 8));
  EXPECT_FALSE(cuas_radio::latest_wins(8, 7));
  EXPECT_TRUE(cuas_radio::latest_wins(UINT32_MAX, 0));  // wrap
}

TEST(PackedTrack, EngageAuthorizedFlag) {
  cuas::TrackUpdate u;
  u.engage_authorized = true;
  u.classification = cuas::Classification::Uas;
  const auto p = cuas_radio::pack(u);
  EXPECT_NE(p.flags & cuas_radio::kFlagEngageAuthorized, 0);
  cuas::TrackUpdate out;
  ASSERT_TRUE(cuas_radio::unpack(p, &out));
  EXPECT_TRUE(out.engage_authorized);
}

TEST(PackedCommand, RtbRoundTrip) {
  cuas_radio::PackedOperatorCommand p;
  p.command = 8;
  p.track_id = 42;
  uint8_t cmd = 0;
  uint64_t id = 0;
  ASSERT_TRUE(cuas_radio::unpack_op(p, &cmd, &id));
  EXPECT_EQ(cmd, 8);
  EXPECT_EQ(id, 42u);
}

TEST(PackedCommand, AbortRoundTrip) {
  cuas_radio::PackedOperatorCommand p;
  p.command = 3;
  p.track_id = 42;
  uint8_t cmd = 0;
  uint64_t id = 0;
  ASSERT_TRUE(cuas_radio::unpack_op(p, &cmd, &id));
  EXPECT_EQ(cmd, 3);
  EXPECT_EQ(id, 42u);
  EXPECT_LE(sizeof(p), 512u);
}

TEST(PackedCommand, DownlinkFitsDatagram) {
  cuas_radio::PackedDownlink d;
  d.mode = 4;
  d.locked = 1;
  d.lock_quality = 0.8f;
  EXPECT_TRUE(cuas_radio::unpack_downlink(d));
  EXPECT_LE(sizeof(d), 512u);
}

TEST(PackedTrack, BirdClassRoundTripPreservesTvalid) {
  cuas::TrackUpdate u;
  u.track_id = 9;
  u.seq = 3;
  u.t_valid_s = 1.25;
  u.classification = cuas::Classification::Bird;
  const auto p = cuas_radio::pack(u);
  cuas::TrackUpdate out;
  ASSERT_TRUE(cuas_radio::unpack(p, &out));
  EXPECT_EQ(out.classification, cuas::Classification::Bird);
  EXPECT_NEAR(out.t_valid_s, 1.25, 1e-6);  // predict from t_valid, never "latest as now"
}
