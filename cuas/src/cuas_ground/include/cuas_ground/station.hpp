#pragma once

#include "cuas_core/arm_gate.hpp"
#include "cuas_core/types.hpp"
#include "cuas_ground/classification.hpp"
#include "cuas_ground/designation_gate.hpp"
#include "cuas_ground/hitl.hpp"
#include "cuas_ground/radar_source.hpp"
#include "cuas_ground/tracker.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace cuas_ground {

struct OperatorTrack {
  StationPlot plot;
  cuas::Classification operator_class = cuas::Classification::Unknown;
  bool operator_class_set = false;
  bool designated = false;
};

struct StationSnapshot {
  bool designated = false;
  uint64_t designated_track_id = 0;
  uint32_t designation_seq = 0;
  bool engage_authorized = false;
  bool abort_latched = false;
  bool inhibit_latched = false;
  bool inhibit_people = false;
  bool inhibit_ground = false;
  bool site_clear = true;
  bool deadman_ok = false;
  bool arm_requested = false;
  bool rtb_latched = false;
  bool kill_latched = false;
  cuas::Classification operator_class = cuas::Classification::Unknown;
  std::string radar_source = "synthetic";
  uint8_t radar_track_count = 0;
  std::string abort_note;
  std::vector<OperatorTrack> tracks;
};

class GroundStation {
 public:
  struct Config {
    double deadman_timeout_s = 0.40;
    double track_rate_hz = 20.0;
    int time_sync_quality = 3;
  };

  GroundStation() : GroundStation(Config{}) {}
  explicit GroundStation(Config cfg);

  void ingest_plots(const std::vector<StationPlot>& plots, double t_now);
  void set_radar_source_name(const std::string& name) { radar_source_name_ = name; }

  DesignateDecision designate(uint64_t track_id, cuas::Classification operator_class,
                              bool engage_authorized, double t_now);
  DesignateDecision designate_from_request(const DesignateRequest& req);

  struct ClassDecision {
    bool accepted = false;
    std::string reason;
    bool inhibit_people = false;
  };
  ClassDecision set_operator_class(uint64_t track_id, cuas::Classification c);

  cuas::ArmDecision request_arm(uint64_t track_id);
  void abort(const char* note);
  void rtb(const char* note);
  void note_fire();
  void reset_sil();
  void set_inhibit_people(bool v);
  void set_inhibit_ground(bool v);
  void set_inhibit_latch(bool v);
  void set_site_clear(bool v);
  void set_deadman(bool held, double t_now);

  /// Dead-man / abort bookkeeping. Call at the 20 Hz tick.
  void tick(double t_now);

  /// 20 Hz designated TrackUpdate. Empty if not designated, aborted, or class flipped.
  /// t_valid is the publish epoch (filter predicted to t_now). Air extrapolates the hop.
  std::optional<cuas::TrackUpdate> make_uplink(double t_now);

  uint8_t take_pending_command(std::string* note) { return hitl_.take_pending_command(note); }

  const HitlState& hitl() const { return hitl_.state(); }
  std::optional<cuas::Designation> designation() const { return designation_; }
  StationSnapshot snapshot() const;
  const OperatorTrack* track(uint64_t id) const;
  bool fire_blocked() const { return hitl_.fire_blocked(); }
  double last_tick_s() const { return last_tick_s_; }
  const GroundTracker& tracker() const { return tracker_; }

 private:
  OperatorTrack* mutable_track(uint64_t id);

  Config cfg_;
  HitlController hitl_;
  GroundTracker tracker_;
  std::optional<cuas::Designation> designation_;
  uint32_t designation_seq_ = 0;
  uint32_t uplink_seq_ = 0;
  std::unordered_map<uint64_t, OperatorTrack> tracks_;
  std::string radar_source_name_{"synthetic"};
  double last_tick_s_ = 0.0;
};

}  // namespace cuas_ground
