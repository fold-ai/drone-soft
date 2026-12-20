#include "cuas_core/handoff.hpp"

#include "cuas_core/fusion.hpp"
#include "cuas_core/kinematics.hpp"

#include <cmath>
#include <cstdint>
#include <gtest/gtest.h>

using namespace cuas;

namespace {

HandoffSource cv_source(double t_state, const Vec3& p, const Vec3& v) {
  HandoffSource s;
  s.track_id = 42;
  s.seq = 1;
  s.t_plot_s = t_state;
  s.t_state_s = t_state;
  s.state.p = p;
  s.state.v = v;
  s.covariance = Mat6::Identity();
  s.classification = Classification::Uas;
  s.time_sync_quality = 3;
  return s;
}

}  // namespace

TEST(Handoff, PublishEpochNotGuessedToa) {
  auto src = cv_source(1.00, {80.0, 0.0, -16.0}, {-20.0, 0.0, 0.0});
  const double t_send = 1.05;
  const auto u = make_handoff_uplink(src, t_send, t_send);
  ASSERT_TRUE(u.has_value());
  EXPECT_NEAR(u->t_valid_s, t_send, 1e-12);  // publish epoch
  EXPECT_NEAR(u->t_sent_s, t_send, 1e-12);
  EXPECT_EQ(u->t_receive_s, 0.0);  // air fills
  EXPECT_EQ(u->uplink_latency_ns, 0u);
  EXPECT_NEAR(u->state.p.x(), 79.0, 1e-9);  // 50 ms of CV, not 80 ms guessed TOA
  EXPECT_NEAR(u->age_since_plot_s, 0.05f, 1e-5);
}

TEST(Handoff, DoesNotPredictToEstimatedToa) {
  auto src = cv_source(1.00, {0.0, 0.0, -10.0}, {10.0, 0.0, 0.0});
  const double t_send = 1.00;
  const double guessed_toa = 1.03;  // 30 ms Silvus-class — must not be t_valid
  const auto u = make_handoff_uplink(src, t_send, t_send);
  ASSERT_TRUE(u.has_value());
  EXPECT_NEAR(u->t_valid_s, t_send, 1e-12);
  EXPECT_NE(u->t_valid_s, guessed_toa);
  EXPECT_NEAR(u->state.p.x(), 0.0, 1e-12);
}

TEST(Handoff, RxExtrapolatesToInterceptorClock) {
  auto src = cv_source(10.00, {0.0, 0.0, -20.0}, {20.0, 0.0, 0.0});
  const auto packed = make_handoff_uplink(src, 10.00, 10.00);
  ASSERT_TRUE(packed.has_value());

  HandoffRx rx;
  ASSERT_TRUE(rx.ingest(*packed, 10.03));  // 30 ms hop
  EXPECT_NEAR(rx.last().uplink_latency_ns / 1e6, 30.0, 0.5);
  const auto now = rx.state_at(10.03);
  ASSERT_TRUE(now.has_value());
  EXPECT_NEAR(now->p.x(), 0.60, 1e-9);  // 20 m/s * 30 ms
  // Treating the datagram as "now" would leave x=0 (3 m of along-track error).
  EXPECT_NEAR(packed->state.p.x(), 0.0, 1e-12);
}

TEST(Handoff, DropsStaleState) {
  auto src = cv_source(1.00, {0, 0, -8}, {5, 0, 0});
  const auto u = make_handoff_uplink(src, 1.00, 1.00);
  ASSERT_TRUE(u.has_value());
  HandoffRx rx;
  EXPECT_FALSE(rx.ingest(*u, 1.00 + 0.60));  // > 500 ms
  EXPECT_EQ(rx.last_drop(), HandoffDrop::Stale);
  EXPECT_FALSE(rx.have());
}

TEST(Handoff, DropsZeroTimeSync) {
  auto src = cv_source(1.00, {0, 0, -8}, {0, 0, 0});
  src.time_sync_quality = 0;
  EXPECT_FALSE(make_handoff_uplink(src, 1.00, 1.00).has_value());
  src.time_sync_quality = 3;
  auto u = make_handoff_uplink(src, 1.00, 1.00);
  ASSERT_TRUE(u.has_value());
  u->time_sync_quality = 0;
  HandoffRx rx;
  EXPECT_FALSE(rx.ingest(*u, 1.01));
  EXPECT_EQ(rx.last_drop(), HandoffDrop::BadSync);
}

TEST(Handoff, DropsOldSeqAndKeepsLatest) {
  auto src = cv_source(1.00, {0, 0, -8}, {10, 0, 0});
  auto a = make_handoff_uplink(src, 1.00, 1.00);
  src.seq = 3;
  src.t_state_s = 1.10;
  src.t_plot_s = 1.10;
  src.state.p = {1.0, 0, -8};
  auto b = make_handoff_uplink(src, 1.10, 1.10);
  ASSERT_TRUE(a && b);
  HandoffRx rx;
  ASSERT_TRUE(rx.ingest(*b, 1.13));
  a->seq = 2;  // older
  EXPECT_FALSE(rx.ingest(*a, 1.14));
  EXPECT_EQ(rx.last_drop(), HandoffDrop::OldSeq);
  const auto s = rx.state_at(1.13);
  ASSERT_TRUE(s.has_value());
  EXPECT_NEAR(s->p.x(), 1.0 + 10.0 * 0.03, 1e-6);
}

TEST(Handoff, SeqWrapLatestWins) {
  EXPECT_TRUE(seq_newer(UINT32_MAX, 0));
  EXPECT_FALSE(seq_newer(8, 8));
  EXPECT_FALSE(seq_newer(8, 7));
}

TEST(Handoff, DelayDoesNotLookLikeNow) {
  // 25 m/s Group-1, 80 ms hop. Uncompensated error is 2.0 m.
  const double v = 25.0;
  const double delay = 0.080;
  auto src = cv_source(5.00, {100.0, 0.0, -12.0}, {-v, 0.0, 0.0});
  const auto u = make_handoff_uplink(src, 5.00, 5.00);
  ASSERT_TRUE(u.has_value());
  HandoffRx rx;
  ASSERT_TRUE(rx.ingest(*u, 5.00 + delay));
  const double t_now = 5.00 + delay;
  const auto pred = rx.state_at(t_now);
  ASSERT_TRUE(pred.has_value());
  const double truth = 100.0 - v * delay;
  EXPECT_NEAR(pred->p.x(), truth, 1e-9);
  const double naive = u->state.p.x();  // packet as now
  EXPECT_NEAR(std::abs(naive - truth), v * delay, 1e-9);
  EXPECT_GT(std::abs(naive - truth), 1.5);
}

TEST(Fusion, HandoffDropsStaleTvalid) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 1.0;
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 1;
  u.seq = 1;
  u.t_valid_s = 1.0;
  u.t_sent_s = 1.0;
  u.state.p = {0, 0, -10};
  u.covariance = Mat6::Identity();
  u.time_sync_quality = 3;
  EXPECT_FALSE(f.ingest_uplink(u, 1.60));
  EXPECT_FALSE(f.have_uplink());
}

TEST(Fusion, HandoffDropsBadTimeSync) {
  FusionFilter f;
  Designation d;
  d.track_id = 1;
  d.designated_at_s = 1.0;
  f.set_designation(d);
  TrackUpdate u;
  u.track_id = 1;
  u.seq = 1;
  u.t_valid_s = 1.0;
  u.t_sent_s = 1.0;
  u.time_sync_quality = 0;
  u.covariance = Mat6::Identity();
  EXPECT_FALSE(f.ingest_uplink(u, 1.02));
}
