#pragma once

// Ported from drone-soft interfaces/include/actprove/class_map.hpp LockAcceptance
// (conf / area / side / full-frame / 3-hit / coast). Class IDs rewritten:
// UAS / bird / person — not shahed_136 / geran_2 / gerbera.

#include "cuas_core/types.hpp"

#include <cstdint>

namespace cuas {

struct LockAcceptance {
  float min_conf{0.45f};
  float min_box_area_px{64.f};
  float min_box_side_px{6.f};
  float max_box_area_frac{0.85f};
  float associate_conf_min{0.25f};
  float lock_quality_min{0.6f};
  uint32_t confirm_hits{3};
  float t_coast_s{0.5f};
  /// Group 1–2 UAS: ~1×1 m to ~2–3 m. Birds (~0.2–0.6 m) fail this gate.
  float uas_span_min_m{0.80f};
  float uas_span_max_m{4.00f};  // Group 2 ~3 m plus bbox slop; not a person/vehicle
  bool enforce_size_class{true};

  static constexpr uint8_t kUas = static_cast<uint8_t>(Classification::Uas);
  static constexpr uint8_t kBird = static_cast<uint8_t>(Classification::Bird);
  static constexpr uint8_t kPerson = static_cast<uint8_t>(Classification::Person);

  bool classAllowedForLock(uint8_t class_id) const { return class_id == kUas; }

  bool geometryOk(float w, float h, uint16_t src_w, uint16_t src_h) const {
    if (w < min_box_side_px || h < min_box_side_px) {
      return false;
    }
    const float area = w * h;
    if (area < min_box_area_px) {
      return false;
    }
    if (src_w > 0 && src_h > 0) {
      const float frac = area / (static_cast<float>(src_w) * static_cast<float>(src_h));
      if (frac > max_box_area_frac) {
        return false;
      }
    }
    return true;
  }

  bool sizeClassOk(float w, float h, float range_m, float fx) const {
    if (!enforce_size_class) {
      return true;
    }
    if (range_m <= 1.f || fx <= 1.f) {
      return true;
    }
    const float span_px = w > h ? w : h;
    const float implied_m = span_px * range_m / fx;
    return implied_m >= uas_span_min_m && implied_m <= uas_span_max_m;
  }

  bool acceptAutoBox(uint8_t class_id, float conf, float w, float h, uint16_t src_w,
                     uint16_t src_h, float range_m = 0.f, float fx = 0.f) const {
    if (!classAllowedForLock(class_id)) {
      return false;
    }
    if (conf < min_conf) {
      return false;
    }
    if (!geometryOk(w, h, src_w, src_h)) {
      return false;
    }
    return sizeClassOk(w, h, range_m, fx);
  }
};

}  // namespace cuas
