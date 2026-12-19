#pragma once

#include "cuas_core/camera_model.hpp"

#include <cstdint>
#include <vector>

namespace cuas_vision {

/// Lightweight OC-SORT + BYTE second pass (CPU Kalman + greedy Hungarian).
/// No Re-ID. Not CSRT/KCF. Association cost is L2 pixel + DIoU.
struct Track {
  uint64_t id = 0;
  cuas::ImageDetection box;
  double vu = 0.0;
  double vv = 0.0;
  int age = 0;
  int hits = 0;
  int time_since_update = 0;
  bool confirmed = false;
};

class OcSort {
 public:
  explicit OcSort(double high_score = 0.5, double low_score = 0.1, int max_age = 15);

  std::vector<Track> update(const std::vector<cuas::ImageDetection>& dets);

  /// Shift pixel tracks when ownship yaw changes so a heading slew is not a miss.
  void compensate_yaw(double d_yaw_rad, const cuas::CameraModel& cam);

  const std::vector<Track>& tracks() const { return tracks_; }

  void reset();

 private:
  void predict();
  static double diou(const cuas::ImageDetection& a, const cuas::ImageDetection& b);
  static double cost(const Track& t, const cuas::ImageDetection& d);

  double high_ = 0.5;
  double low_ = 0.1;
  int max_age_ = 15;
  uint64_t next_id_ = 1;
  std::vector<Track> tracks_;
};

}  // namespace cuas_vision
