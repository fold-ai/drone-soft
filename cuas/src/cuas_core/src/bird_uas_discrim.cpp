#include "cuas_core/bird_uas_discrim.hpp"

#include <algorithm>
#include <cmath>

namespace cuas {
namespace {

double trap(double x, double a, double b, double c, double d) {
  if (!(x >= a && x <= d) || d <= a) {
    return 0.0;
  }
  if (x < b) {
    const double den = std::max(b - a, 1e-9);
    return std::clamp((x - a) / den, 0.0, 1.0);
  }
  if (x <= c) {
    return 1.0;
  }
  const double den = std::max(d - c, 1e-9);
  return std::clamp((d - x) / den, 0.0, 1.0);
}

void fill_class_mass(const BirdUasObservation& o, double* p_uas, double* p_bird, double* p_person) {
  *p_uas = std::max(0.0, o.p_uas);
  *p_bird = std::max(0.0, o.p_bird);
  *p_person = std::max(0.0, o.p_person);
  if (*p_uas + *p_bird + *p_person > 1e-9) {
    return;
  }
  const double s = o.class_score > 0.0 ? o.class_score : 1.0;
  if (o.class_id == static_cast<uint8_t>(Classification::Uas)) {
    *p_uas = s;
  } else if (o.class_id == static_cast<uint8_t>(Classification::Bird)) {
    *p_bird = s;
  } else if (o.class_id == static_cast<uint8_t>(Classification::Person)) {
    *p_person = s;
  }
}

}  // namespace

double apparent_length_m(double box_w_px, double box_h_px, double range_m, double fx) {
  const double span = std::max(box_w_px, box_h_px);
  if (fx <= 1e-6 || range_m <= 1e-6 || span <= 0.0) {
    return 0.0;
  }
  return span * range_m / fx;
}

double box_aspect(double box_w_px, double box_h_px) {
  const double a = std::max(box_w_px, 1e-6);
  const double b = std::max(box_h_px, 1e-6);
  return std::max(a, b) / std::min(a, b);
}

void BirdUasDiscrim::reset() {
  hist_.fill({});
  n_ = 0;
  i_ = 0;
}

void BirdUasDiscrim::push_hist(double t_s, double u, double v) {
  hist_[static_cast<size_t>(i_ % kHist)] = Sample{t_s, u, v};
  ++i_;
  if (n_ < kHist) {
    ++n_;
  }
}

double BirdUasDiscrim::smoothness_score() const {
  if (n_ < 3) {
    return 0.55;  // unknown; size/class still gate lock
  }
  const int oldest = (n_ == kHist) ? (i_ - n_) : 0;
  double sum_d2 = 0.0;
  int nd2 = 0;
  for (int k = 1; k + 1 < n_; ++k) {
    const Sample& a = hist_[static_cast<size_t>((oldest + k - 1) % kHist)];
    const Sample& b = hist_[static_cast<size_t>((oldest + k) % kHist)];
    const Sample& c = hist_[static_cast<size_t>((oldest + k + 1) % kHist)];
    const double d2u = c.u - 2.0 * b.u + a.u;
    const double d2v = c.v - 2.0 * b.v + a.v;
    sum_d2 += d2u * d2u + d2v * d2v;
    ++nd2;
  }
  if (nd2 <= 0) {
    return 0.55;
  }
  const double rms = std::sqrt(sum_d2 / static_cast<double>(nd2));
  // Rigid Group 1/2 tracks stay within a few pixels of CV; birds weave.
  return 1.0 / (1.0 + rms / 2.5);
}

BirdUasVerdict BirdUasDiscrim::update(const BirdUasObservation& o, const HandoverGates& g) {
  BirdUasVerdict v;
  push_hist(o.t_s, o.u, o.v);

  double p_uas = 0.0;
  double p_bird = 0.0;
  double p_person = 0.0;
  fill_class_mass(o, &p_uas, &p_bird, &p_person);
  v.p_uas = p_uas;
  v.p_bird = p_bird;

  v.length_m = apparent_length_m(o.w, o.h, o.range_m, o.fx);
  v.aspect = box_aspect(o.w, o.h);
  v.score_smooth = smoothness_score();

  const double l_min = g.target_size_m_min;
  const double l_max = g.target_size_m_max;
  // Full credit inside 1–3 m; shoulders catch projection/aspect error.
  v.score_size = trap(v.length_m, l_min * 0.7, l_min, l_max, l_max * 1.35);

  // 1×1 to 3×3 envelopes are roughly square. Gliding birds (goose/raptor) elongate.
  const double asp_max = std::max(g.aspect_max, 1.05);
  if (v.aspect <= asp_max) {
    v.score_aspect = 1.0;
  } else {
    v.score_aspect = trap(v.aspect, asp_max, asp_max, asp_max, asp_max + 1.2);
  }

  v.score_speed = trap(o.speed_mps, -1.0, 0.0, g.speed_mps_max, g.speed_mps_max + 35.0);
  v.score_kinematics = 0.45 * v.score_size + 0.25 * v.score_aspect + 0.25 * v.score_smooth +
                       0.05 * v.score_speed;

  const double mass = p_uas + p_bird + p_person;
  v.score_class = mass > 1e-9 ? p_uas / mass : 0.0;

  // OBSS geometric mean of detector class and kinematic/sequence score.
  v.score_fused = std::sqrt(std::max(0.0, v.score_class) * std::max(0.0, v.score_kinematics));

  const bool class_person = o.class_id == static_cast<uint8_t>(Classification::Person) ||
                            p_person > std::max(p_uas, p_bird);
  const bool class_bird_head = o.class_id == static_cast<uint8_t>(Classification::Bird) ||
                               p_bird > g.class_bird_max;
  const bool class_uas_head = o.class_id == static_cast<uint8_t>(Classification::Uas) && !class_bird_head &&
                              !class_person;
  const bool class_uas_conf =
      class_uas_head && (p_bird + p_person < 1e-9 || v.score_class >= g.class_uas_min);

  if (class_person) {
    v.fused_class = Classification::Person;
    v.reason = "person class inhibit";
    return v;
  }
  if (o.range_m < 1.0 || o.fx <= 1e-6) {
    v.fused_class = Classification::Bird;
    v.reason = "no uplink range for size gate";
    return v;
  }
  if (class_bird_head) {
    v.fused_class = Classification::Bird;
    v.reason = "class head bird";
    return v;
  }
  if (!class_uas_conf) {
    v.fused_class = Classification::Bird;
    v.reason = "class head not UAS";
    return v;
  }
  if (v.score_size < 0.40) {
    v.fused_class = Classification::Bird;
    v.reason = "size outside Group 1/2 1-3 m window";
    return v;
  }
  if (v.score_aspect < 0.30) {
    v.fused_class = Classification::Bird;
    v.reason = "aspect elongated (bird/glider)";
    return v;
  }
  if (v.score_smooth < g.smoothness_min) {
    v.fused_class = Classification::Bird;
    v.reason = "track not smooth (bird-like weave)";
    return v;
  }
  if (v.score_fused < g.discrim_fused_min || v.score_kinematics < g.kinematics_min) {
    v.fused_class = Classification::Bird;
    v.reason = "fused class/kinematics below lock";
    return v;
  }

  v.may_lock = true;
  v.fused_class = Classification::Uas;
  v.reason = "Group 1/2 UAS";
  return v;
}

}  // namespace cuas
