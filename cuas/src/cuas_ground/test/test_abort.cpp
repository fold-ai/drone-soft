#include "cuas_ground/hitl.hpp"
#include "cuas_ground/station.hpp"
#include "cuas_ground/radar_source.hpp"

#include <gtest/gtest.h>

using namespace cuas;
using namespace cuas_ground;

static void seed_drone(GroundStation* st, double t = 1.0) {
  SyntheticRadar radar;
  st->ingest_plots(radar.poll(t), t);
}

TEST(Abort, AlwaysAcceptedWithoutDesignation) {
  GroundStation st;
  seed_drone(&st);
  st.abort("pad abort");
  EXPECT_TRUE(st.hitl().abort_latched);
  std::string note;
  EXPECT_EQ(st.take_pending_command(&note), static_cast<uint8_t>(HitlCommand::Abort));
  EXPECT_EQ(note, "pad abort");
  EXPECT_FALSE(st.make_uplink(1.0).has_value());
}

TEST(Abort, AfterDesignateStopsUplinkAndArm) {
  GroundStation st;
  seed_drone(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  ASSERT_TRUE(st.make_uplink(1.0).has_value());
  st.abort("operator abort");
  EXPECT_FALSE(st.make_uplink(1.1).has_value());
  EXPECT_FALSE(st.request_arm(42).accepted);
  EXPECT_EQ(st.hitl().abort_note, "operator abort");
}

TEST(Abort, InhibitPeopleBlocksArm) {
  GroundStation st;
  seed_drone(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_inhibit_people(true);
  EXPECT_FALSE(st.request_arm(42).accepted);
  std::string note;
  EXPECT_EQ(st.take_pending_command(&note), static_cast<uint8_t>(HitlCommand::Inhibit));
}

TEST(Abort, OperatorInhibitLatch) {
  GroundStation st;
  st.set_inhibit_latch(true);
  EXPECT_TRUE(st.hitl().inhibit_latched);
  EXPECT_TRUE(st.fire_blocked());
  st.set_inhibit_latch(false);
  EXPECT_FALSE(st.hitl().inhibit_latched);
}

TEST(Abort, DeadmanTimeoutAfterDesignate) {
  GroundStation st;
  seed_drone(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  st.set_deadman(true, 1.0);
  st.tick(1.05);
  EXPECT_FALSE(st.hitl().abort_latched);
  EXPECT_TRUE(st.hitl().deadman_ok);
  st.set_deadman(false, 1.05);
  st.tick(1.50);  // > 0.40 s timeout
  EXPECT_TRUE(st.hitl().abort_latched);
  std::string note;
  EXPECT_EQ(st.take_pending_command(&note), static_cast<uint8_t>(HitlCommand::Abort));
  EXPECT_NE(note.find("dead-man"), std::string::npos);
  EXPECT_FALSE(st.make_uplink(1.50).has_value());
}

TEST(Abort, HeldDeadmanKeepsUplink) {
  GroundStation st;
  seed_drone(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  for (int i = 0; i < 10; ++i) {
    const double t = 1.0 + 0.2 * i;
    st.set_deadman(true, t);
    st.tick(t);
    EXPECT_FALSE(st.hitl().abort_latched) << t;
    EXPECT_TRUE(st.make_uplink(t).has_value());
  }
}

TEST(Abort, PersonClassOnDesignatedTrackAborts) {
  GroundStation st;
  seed_drone(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  const auto c = st.set_operator_class(42, Classification::Person);
  EXPECT_TRUE(c.inhibit_people);
  EXPECT_TRUE(st.hitl().abort_latched);
  EXPECT_FALSE(st.make_uplink(1.1).has_value());
}

TEST(Abort, BirdClassFlipAbortsButDoesNotDeleteTrack) {
  GroundStation st;
  seed_drone(&st);
  ASSERT_TRUE(st.designate(42, Classification::Uas, true, 1.0).accepted);
  const auto c = st.set_operator_class(42, Classification::Bird);
  EXPECT_TRUE(c.accepted);
  EXPECT_TRUE(st.hitl().abort_latched);
  ASSERT_NE(st.track(42), nullptr);
  EXPECT_EQ(st.track(42)->operator_class, Classification::Bird);
}

TEST(Abort, HitlAbortCommandIsThree) {
  EXPECT_EQ(static_cast<uint8_t>(HitlCommand::Abort), 3);
  HitlController h;
  h.abort("x");
  std::string note;
  EXPECT_EQ(h.take_pending_command(&note), 3);
  EXPECT_EQ(note, "x");
  EXPECT_TRUE(h.state().abort_latched);
}
