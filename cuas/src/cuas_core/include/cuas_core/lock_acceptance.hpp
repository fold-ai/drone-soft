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

  bool acceptAutoBox(uint8_t class_id, float conf, float w, float h, uint16_t src_w,
                     uint16_t src_h) const {
    if (!classAllowedForLock(class_id)) {
      return false;
    }
    if (conf < min_conf) {
      return false;
    }
    return geometryOk(w, h, src_w, src_h);
  }
};

}  // namespace cuas
