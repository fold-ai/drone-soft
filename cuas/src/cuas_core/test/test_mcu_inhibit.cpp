#include "cuas_core/mcu_inhibit.hpp"
#include "cuas_core/mcu_inhibit_socket.hpp"

#include <chrono>
#include <gtest/gtest.h>
#include <thread>

using namespace cuas;

static McuInhibitInput fresh_clear(double t) {
  McuInhibitInput in;
  in.t_s = t;
  in.sample_valid = true;
  in.last_sample_t_s = t;
  in.inhibit_people = false;
  in.inhibit_ground = false;
  in.abort = false;
  in.site_clear = true;
  return in;
}

TEST(McuInhibit, PowerOnFailClosed) {
  const auto o = evaluate_mcu_inhibit(McuInhibitInput{});
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::PowerOn));
  EXPECT_TRUE(o.stale);
}

TEST(McuInhibit, AllClearEnables) {
  const auto o = evaluate_mcu_inhibit(fresh_clear(1.0));
  EXPECT_TRUE(o.enable);
  EXPECT_EQ(o.reason_bits, static_cast<uint8_t>(McuInhibitReason::Ok));
}

TEST(McuInhibit, PeopleFailClosed) {
  auto in = fresh_clear(1.0);
  in.inhibit_people = true;
  const auto o = evaluate_mcu_inhibit(in);
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::People));
}

TEST(McuInhibit, GroundFailClosed) {
  auto in = fresh_clear(1.0);
  in.inhibit_ground = true;
  const auto o = evaluate_mcu_inhibit(in);
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::Ground));
}

TEST(McuInhibit, AbortFailClosed) {
  auto in = fresh_clear(1.0);
  in.abort = true;
  const auto o = evaluate_mcu_inhibit(in);
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::Abort));
}

TEST(McuInhibit, OccupancyUnknownFailClosed) {
  auto in = fresh_clear(1.0);
  in.site_clear = false;
  const auto o = evaluate_mcu_inhibit(in);
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::OccupancyUnknown));
}

TEST(McuInhibit, StaleWatchdogFailClosed) {
  auto in = fresh_clear(1.0);
  in.t_s = 1.0 + 0.11;
  const auto o = evaluate_mcu_inhibit(in);
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::Stale));
}

TEST(McuInhibit, WatchdogEdgeFailClosed) {
  auto in = fresh_clear(1.0);
  in.t_s = 1.0 + 0.10;
  const auto o = evaluate_mcu_inhibit(in);
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::Stale));
}

TEST(McuInhibit, InsideWatchdogEnables) {
  auto in = fresh_clear(1.0);
  in.t_s = 1.0 + 0.05;
  EXPECT_TRUE(evaluate_mcu_inhibit(in).enable);
}

TEST(PayloadAnd, DefaultsFailClosed) {
  const auto o = evaluate_payload_and(PayloadAndInput{});
  EXPECT_FALSE(o.allow_arm);
  EXPECT_FALSE(o.allow_fire);
  EXPECT_FALSE(o.mcu_gate);
}

TEST(PayloadAnd, SoftwareTrueMcuFalseNoFire) {
  PayloadAndInput in;
  in.arm = true;
  in.fire = true;
  in.mcu_enable = false;
  const auto o = evaluate_payload_and(in);
  EXPECT_TRUE(o.flight_gate);
  EXPECT_TRUE(o.effector_gate);
  EXPECT_FALSE(o.mcu_gate);
  EXPECT_FALSE(o.allow_fire);
}

TEST(PayloadAnd, McuTrueSoftwarePeopleNoFire) {
  PayloadAndInput in;
  in.arm = true;
  in.fire = true;
  in.mcu_enable = true;
  in.inhibit_people = true;
  const auto o = evaluate_payload_and(in);
  EXPECT_FALSE(o.effector_gate);
  EXPECT_FALSE(o.allow_fire);
}

TEST(PayloadAnd, McuTrueSoftwareGroundNoFire) {
  PayloadAndInput in;
  in.arm = true;
  in.fire = true;
  in.mcu_enable = true;
  in.inhibit_ground = true;
  EXPECT_FALSE(evaluate_payload_and(in).allow_fire);
}

TEST(PayloadAnd, AbortOverridesMcu) {
  PayloadAndInput in;
  in.arm = true;
  in.fire = true;
  in.mcu_enable = true;
  in.abort = true;
  EXPECT_FALSE(evaluate_payload_and(in).allow_fire);
}

TEST(PayloadAnd, BothGatesAllowFire) {
  PayloadAndInput in;
  in.arm = true;
  in.fire = true;
  in.mcu_enable = true;
  const auto o = evaluate_payload_and(in);
  EXPECT_TRUE(o.allow_arm);
  EXPECT_TRUE(o.allow_fire);
}

TEST(PayloadAnd, CrowdInhibitFailClosed) {
  PayloadAndInput in;
  in.arm = true;
  in.fire = true;
  in.mcu_enable = true;
  in.inhibit_crowd = true;
  EXPECT_FALSE(evaluate_payload_and(in).allow_fire);
}

TEST(PackedMcu, RoundTrip) {
  McuInhibitOutput o;
  o.enable = true;
  o.inhibit_people = false;
  o.inhibit_ground = false;
  o.abort = false;
  o.reason_bits = 0;
  const auto p = pack_mcu_status(7, o);
  PackedMcuStatus out{};
  ASSERT_TRUE(unpack_mcu_status(p, &out));
  EXPECT_EQ(out.seq, 7u);
  EXPECT_EQ(out.enable, 1);
}

TEST(PackedMcu, BadMagicFailClosed) {
  auto p = pack_mcu_status(1, McuInhibitOutput{});
  p.magic = 0;
  PackedMcuStatus out{};
  EXPECT_FALSE(unpack_mcu_status(p, &out));
}

TEST(PackedMcu, BadChecksumFailClosed) {
  auto p = pack_mcu_status(1, McuInhibitOutput{});
  p.checksum ^= 0xff;
  PackedMcuStatus out{};
  EXPECT_FALSE(unpack_mcu_status(p, &out));
}

TEST(PackedMcu, TruncatedFailClosed) {
  const auto p = pack_mcu_status(1, McuInhibitOutput{});
  PackedMcuStatus out{};
  EXPECT_FALSE(unpack_mcu_status(reinterpret_cast<const uint8_t*>(&p), 4, &out));
}

TEST(McuSocket, EnableThenPeopleThenDisconnectFailClosed) {
  const auto path = unique_mcu_socket_path();
  McuInhibitSocketServer server;
  ASSERT_TRUE(server.listen(path));

  McuInhibitSocketClient client;
  ASSERT_TRUE(client.connect(path));
  server.accept_pending();
  ASSERT_TRUE(server.client_connected());

  auto clear = evaluate_mcu_inhibit(fresh_clear(1.0));
  ASSERT_TRUE(clear.enable);
  ASSERT_TRUE(server.send_status(pack_mcu_status(1, clear)));
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  auto got = client.poll(1.0, 0.10);
  EXPECT_TRUE(got.enable);

  auto people_in = fresh_clear(1.01);
  people_in.inhibit_people = true;
  const auto people = evaluate_mcu_inhibit(people_in);
  ASSERT_FALSE(people.enable);
  ASSERT_TRUE(server.send_status(pack_mcu_status(2, people)));
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  got = client.poll(1.01, 0.10);
  EXPECT_FALSE(got.enable);
  EXPECT_TRUE(mcu_reason_set(got.reason_bits, McuInhibitReason::People));

  server.close();
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  got = client.poll(1.02, 0.10);
  EXPECT_FALSE(got.enable);
  EXPECT_TRUE(mcu_reason_set(got.reason_bits, McuInhibitReason::Disconnected) || !client.connected());
}

TEST(McuSocket, MissingServerFailClosed) {
  McuInhibitSocketClient client;
  EXPECT_FALSE(client.connect(unique_mcu_socket_path()));
  const auto o = client.poll(1.0, 0.10);
  EXPECT_FALSE(o.enable);
  EXPECT_TRUE(mcu_reason_set(o.reason_bits, McuInhibitReason::Disconnected));
}

TEST(McuSocket, StaleFrameFailClosed) {
  const auto path = unique_mcu_socket_path();
  McuInhibitSocketServer server;
  ASSERT_TRUE(server.listen(path));
  McuInhibitSocketClient client;
  ASSERT_TRUE(client.connect(path));
  ASSERT_TRUE(server.send_status(pack_mcu_status(1, evaluate_mcu_inhibit(fresh_clear(1.0)))));
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  EXPECT_TRUE(client.poll(1.0, 0.10).enable);
  const auto stale = client.poll(1.0 + 0.20, 0.10);
  EXPECT_FALSE(stale.enable);
  EXPECT_TRUE(mcu_reason_set(stale.reason_bits, McuInhibitReason::Stale));
}

TEST(McuSocket, CorruptFrameFailClosed) {
  const auto path = unique_mcu_socket_path();
  McuInhibitSocketServer server;
  ASSERT_TRUE(server.listen(path));
  McuInhibitSocketClient client;
  ASSERT_TRUE(client.connect(path));
  auto bad = pack_mcu_status(1, evaluate_mcu_inhibit(fresh_clear(1.0)));
  bad.checksum ^= 0x5a;
  ASSERT_TRUE(server.send_status(bad));
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  const auto o = client.poll(1.0, 0.10);
  EXPECT_FALSE(o.enable);
}
