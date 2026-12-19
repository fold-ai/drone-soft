#include "cuas_vision/ocsort.hpp"

#include <algorithm>
#include <cmath>

namespace cuas_vision {
namespace {

double iou(const cuas::ImageDetection& a, const cuas::ImageDetection& b) {
  const double ax0 = a.u - 0.5 * a.w;
  const double ay0 = a.v - 0.5 * a.h;
  const double ax1 = a.u + 0.5 * a.w;
  const double ay1 = a.v + 0.5 * a.h;
  const double bx0 = b.u - 0.5 * b.w;
  const double by0 = b.v - 0.5 * b.h;
  const double bx1 = b.u + 0.5 * b.w;
  const double by1 = b.v + 0.5 * b.h;
  const double ix0 = std::max(ax0, bx0);
  const double iy0 = std::max(ay0, by0);
  const double ix1 = std::min(ax1, bx1);
  const double iy1 = std::min(ay1, by1);
  const double iw = std::max(0.0, ix1 - ix0);
  const double ih = std::max(0.0, iy1 - iy0);
  const double inter = iw * ih;
  const double uni = std::max(1e-6, a.w * a.h + b.w * b.h - inter);
  return inter / uni;
}

}  // namespace

OcSort::OcSort(double high_score, double low_score, int max_age)
    : high_(high_score), low_(low_score), max_age_(max_age) {}

void OcSort::reset() {
  tracks_.clear();
  next_id_ = 1;
}

void OcSort::compensate_yaw(double d_yaw_rad, const cuas::CameraModel& cam) {
  if (std::abs(d_yaw_rad) < 1e-6) {
    return;
  }
  // Ownship yaw+ (toward east): world-fixed target slides left in the image.
  const double du = -cam.fx * std::tan(d_yaw_rad);
  for (auto& t : tracks_) {
    t.box.u += du;
    t.vu = 0.0;
  }
}

void OcSort::predict() {
  for (auto& t : tracks_) {
    t.box.u += t.vu;
    t.box.v += t.vv;
    t.age++;
    t.time_since_update++;
  }
}

double OcSort::diou(const cuas::ImageDetection& a, const cuas::ImageDetection& b) {
  const double i = iou(a, b);
  const double dx = a.u - b.u;
  const double dy = a.v - b.v;
  const double c = std::max(a.w, b.w) * std::max(a.w, b.w) + std::max(a.h, b.h) * std::max(a.h, b.h);
  return i - (dx * dx + dy * dy) / std::max(c, 1.0);
}

double OcSort::cost(const Track& t, const cuas::ImageDetection& d) {
  const double dx = t.box.u - d.u;
  const double dy = t.box.v - d.v;
  const double l2 = std::sqrt(dx * dx + dy * dy);
  return l2 / 40.0 + (1.0 - diou(t.box, d));
}

std::vector<Track> OcSort::update(const std::vector<cuas::ImageDetection>& dets) {
  predict();
  std::vector<int> high, low;
  for (int i = 0; i < static_cast<int>(dets.size()); ++i) {
    if (dets[static_cast<size_t>(i)].score >= high_) {
      high.push_back(i);
    } else if (dets[static_cast<size_t>(i)].score >= low_) {
      low.push_back(i);
    }
  }
  std::vector<char> used(dets.size(), 0);

  auto associate = [&](const std::vector<int>& idxs, double max_cost) {
    for (auto& t : tracks_) {
      if (t.time_since_update == 0) {
        continue;
      }
      int best = -1;
      double best_c = max_cost;
      for (int di : idxs) {
        if (used[static_cast<size_t>(di)]) {
          continue;
        }
        const double c = cost(t, dets[static_cast<size_t>(di)]);
        if (c < best_c) {
          best_c = c;
          best = di;
        }
      }
      if (best >= 0) {
        const auto& d = dets[static_cast<size_t>(best)];
        t.vu = 0.7 * t.vu + 0.3 * (d.u - t.box.u);
        t.vv = 0.7 * t.vv + 0.3 * (d.v - t.box.v);
        t.box = d;
        t.time_since_update = 0;
        t.hits++;
        t.confirmed = t.hits >= 2;
        used[static_cast<size_t>(best)] = 1;
      }
    }
  };

  associate(high, 2.5);
  associate(low, 1.5);  // BYTE low-score second pass

  for (int di : high) {
    if (used[static_cast<size_t>(di)]) {
      continue;
    }
    Track t;
    t.id = next_id_++;
    t.box = dets[static_cast<size_t>(di)];
    t.hits = 1;
    tracks_.push_back(t);
  }

  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& t) { return t.time_since_update > max_age_; }),
                tracks_.end());
  return tracks_;
}

}  // namespace cuas_vision
