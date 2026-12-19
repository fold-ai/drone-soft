#pragma once

#include "cuas_core/types.hpp"

namespace cuas {

class Geofence {
 public:
  explicit Geofence(GeofenceConfig cfg = {});

  bool contains(const Vec3& p_ned) const;
  const GeofenceConfig& config() const { return cfg_; }

 private:
  GeofenceConfig cfg_;
};

}  // namespace cuas
