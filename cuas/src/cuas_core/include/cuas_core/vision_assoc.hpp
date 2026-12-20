#pragma once

#include "cuas_core/camera_model.hpp"
#include "cuas_core/handover_gates.hpp"
#include "cuas_core/kalibr_camchain.hpp"

#include <string>
#include <vector>

namespace cuas {

struct AssocResult {
  bool ok = false;
  bool ambiguous = false;  // two+ dets in the χ² gate → reject
  ImageDetection det;
  double residual_rad = 1e9;
  double nis = 1e9;
  double az_rad = 0.0;  // site NED
  double el_rad = 0.0;
  int in_gate = 0;
};

struct HandoverConfig {
  double r_seeker_m = 400.0;
  double min_range_m = 25.0;
  double min_quality = 0.55;
  double los_gate_rad = 0.06;
  double nis_gate = 9.21;
  double sigma_px = 8.0;
  /// SIL default is the Kalibr-shaped FRD→optical placeholder (not measured).
  KalibrCamchain camchain{};
};

inline HandoverConfig handover_from_gates(const HandoverGates& g) {
  HandoverConfig c;
  c.r_seeker_m = g.r_seeker_lock_m;
  c.min_range_m = g.r_seeker_min_m;
  c.min_quality = g.q_lock_min;
  c.los_gate_rad = g.gate_angle_max_rad * 8.0;  // SIL-wide; χ² is the tight gate
  c.nis_gate = g.nis_azel_lock;
  return c;
}

/// GNN in the image plane: χ² 2-DOF gate (γ=9.21). Two detections in-gate → ambiguous reject.
AssocResult associate_to_uplink(const std::vector<ImageDetection>& dets, const PredLos& cue,
                                const CameraModel& cam, const HandoverConfig& cfg);

/// MIDCOURSE→TERMINAL envelope (range from fused uplink, not monocular).
bool vision_terminal_ok(bool associated, double quality, double range_m, const HandoverConfig& cfg,
                        std::string* reason = nullptr);

}  // namespace cuas
