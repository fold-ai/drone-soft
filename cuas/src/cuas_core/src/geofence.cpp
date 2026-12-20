#include "cuas_core/geofence.hpp"

#include <cmath>

namespace cuas {

Geofence::Geofence(GeofenceConfig cfg) : cfg_(cfg) {}

bool Geofence::contains(const Vec3& p_ned) const {
  const Vec3 d = p_ned - cfg_.origin_ned;
  const double h = std::hypot(d.x(), d.y());
  return h <= cfg_.radius_h_m && p_ned.z() >= cfg_.z_down_min && p_ned.z() <= cfg_.z_down_max;
}

}  // namespace cuas
