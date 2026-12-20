#pragma once

#include "cuas_core/types.hpp"

#include <array>
#include <cstddef>
#include <string>

namespace cuas {

/// v1 lock / handover gates from research 11 §10. Load from YAML; these are the defaults.
struct HandoverGates {
  double radar_snr_db_handover = 10.0;
  double radar_snr_db_fire = 13.0;
  double radar_snr_db_coast_ok = 8.0;

  double seeker_snr_detect = 6.0;
  double seeker_snr_lock = 8.0;
  double seeker_snr_terminal = 10.0;
  double seeker_snr_hold = 8.0;
  double seeker_snr_breaklock = 5.0;

  double age_plot_max_handover_s = 0.50;
  double age_plot_max_fire_s = 0.35;
  double age_plot_max_uplink_packet_s = 0.15;

  int track_confirm_m = 3;
  int track_confirm_n = 5;
  int seeker_confirm_m = 3;  // architecture lock: 3-of-5 before TERMINAL
  int seeker_confirm_n = 5;

  double nis_azel_lock = 9.21;    // χ² 2-DOF 99%
  double nis_azel_hold = 13.82;
  double nis_azel_break = 16.3;
  int nis_consec_fail = 3;
  int nis_pass_lock = 3;
  double nis_q_gate = 5.991;  // χ²_0.95,2 for Q_nis
  double ambig_ratio = 1.5;   // second-best NIS within 1.5× of best → reject

  double gate_angle_max_rad = 0.0087;
  double gate_grow_per_frame = 1.40;

  double t_coast_uplink_guide_s = 1.0;
  double t_coast_uplink_abort_s = 2.0;
  double t_coast_seeker_hold_s = 0.40;
  double t_coast_seeker_fallback_s = 0.80;
  double t_acq_window_s = 2.0;
  double t_reacquire_s = 2.0;
  bool no_fire_if_coasting = true;
  bool person_class_inhibit = true;
  double pipeline_lead_s = 0.08;

  double r_seeker_max_m = 800.0;
  double r_seeker_lock_m = 400.0;
  double r_seeker_min_m = 25.0;

  double fov_contain_k_sigma = 3.0;
  double fov_contain_margin = 0.65;
  double boresight_lock_frac = 0.35;
  double he_max_rad = 0.15;
  double n_pn = 3.0;
  double closing_mps_min = 2.0;

  double px_min_detect = 3.0;
  double px_min_lock = 6.0;
  double px_min_terminal = 8.0;
  double px_min_classify = 15.0;
  double px_vs_range_ratio_min = 0.40;
  double px_vs_range_ratio_max = 2.5;
  /// Group 1/2 lock window: 1×1 m to ~3×3 m (not bird-size 0.4 m).
  double target_size_m_min = 1.0;
  double target_size_m_max = 3.0;
  double target_size_m_default = 2.0;
  double aspect_max = 2.5;
  double smoothness_min = 0.45;
  double speed_mps_max = kTargetVMaxMps;
  double kinematics_min = 0.50;
  double discrim_fused_min = 0.55;

  double sat_pix_frac_inhibit = 0.15;
  double blob_max_in_cue_gate = 1.0;

  double class_uas_min = 0.70;
  double class_bird_max = 0.30;
  bool class_unknown_block_fire = true;

  double q_lock_min = 0.55;
  double q_w_score = 0.35;
  double q_w_nis = 0.30;
  double q_w_coast = 0.20;
  double q_w_size = 0.10;
  double q_w_id = 0.05;
};

inline ModeConfig mode_config_from_gates(const HandoverGates& g) {
  ModeConfig c;
  c.uplink_stale_s = g.age_plot_max_uplink_packet_s + 0.10;
  c.t_coast_s = g.t_coast_uplink_abort_s;
  c.t_coast_seeker_hold_s = g.t_coast_seeker_hold_s;
  c.t_coast_seeker_fallback_s = g.t_coast_seeker_fallback_s;
  c.t_acq_window_s = g.t_acq_window_s;
  c.r_seeker_m = g.r_seeker_lock_m;
  c.r_seeker_lock_m = g.r_seeker_lock_m;
  c.r_seeker_min_m = g.r_seeker_min_m;
  c.r_seeker_max_m = g.r_seeker_max_m;
  c.min_seeker_quality = g.q_lock_min;
  c.terminal_lost_s = g.t_coast_seeker_hold_s;
  c.no_fire_if_coasting = g.no_fire_if_coasting;
  return c;
}

/// Rolling M-of-N confirm (ICD: 3-of-5 associated detections in the χ² gate).
class MnConfirm {
 public:
  explicit MnConfirm(int m = 3, int n = 5) : m_(m), n_(n) {}

  void reset() {
    i_ = 0;
    filled_ = 0;
    hits_.fill(false);
  }

  void push(bool hit) {
    hits_[static_cast<size_t>(i_ % n_)] = hit;
    i_++;
    if (filled_ < n_) {
      filled_++;
    }
  }

  int hits() const {
    int c = 0;
    for (int k = 0; k < filled_; ++k) {
      if (hits_[static_cast<size_t>(k)]) {
        ++c;
      }
    }
    return c;
  }

  bool confirmed() const { return hits() >= m_; }

 private:
  int m_ = 3;
  int n_ = 5;
  int i_ = 0;
  int filled_ = 0;
  std::array<bool, 16> hits_{};
};

/// Dual handover: seeker acquire AND PN capture. Range is fused uplink, never monocular.
bool pn_capture_ok(const Ownship& own, const FusionOutput& fused, const HandoverGates& g,
                   std::string* reason = nullptr);

double q_lock(double score, double nis, bool coasting, double size_ratio, bool id_ok,
              const HandoverGates& g);

}  // namespace cuas
