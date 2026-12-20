#include "cuas_vision/pipeline.hpp"

#include "cuas_core/kinematics.hpp"
#include "cuas_core/reacquire.hpp"

#include <algorithm>
#include <cmath>

namespace cuas_vision {
namespace {

std::vector<cuas::ImageDetection> gate_for_assoc(const std::vector<cuas::ImageDetection>& dets,
                                                 const cuas::LockAcceptance& lock, uint16_t src_w,
                                                 uint16_t src_h) {
  std::vector<cuas::ImageDetection> out;
  out.reserve(dets.size());
  for (const auto& d : dets) {
    if (d.class_id == static_cast<uint8_t>(cuas::Classification::Person) ||
        d.class_id == static_cast<uint8_t>(cuas::Classification::Bird)) {
      continue;
    }
    if (d.score < static_cast<double>(lock.associate_conf_min)) {
      continue;
    }
    if (!lock.geometryOk(static_cast<float>(d.w), static_cast<float>(d.h), src_w, src_h)) {
      continue;
    }
    out.push_back(d);
  }
  return out;
}

bool any_class(const std::vector<cuas::ImageDetection>& dets, cuas::Classification c) {
  for (const auto& d : dets) {
    if (d.class_id == static_cast<uint8_t>(c)) {
      return true;
    }
  }
  return false;
}

}  // namespace

VisionPipeline::VisionPipeline(std::unique_ptr<Detector> det, PipelineConfig cfg)
    : det_(std::move(det)),
      cfg_(cfg),
      tracker_(0.5, 0.1, 15),
      confirm_(std::max(cfg.gates.seeker_confirm_m, static_cast<int>(cfg.lock.confirm_hits)),
               cfg.gates.seeker_confirm_n) {}

void VisionPipeline::reset() {
  tracker_.reset();
  confirm_.reset();
  discrim_.reset();
  have_last_ = false;
  last_meas_t_ = -1.0;
  last_good_ = {};
  have_yaw_ = false;
}

cuas::SeekerMeasurement VisionPipeline::process(const cv::Mat& bgr, double t_s,
                                                const cuas::PredLos& cue, bool run_detector,
                                                bool allow_lock) {
  cuas::SeekerMeasurement m;
  m.t_s = t_s;
  if (!allow_lock) {
    reset();
    return m;
  }
  if (!det_ || bgr.empty()) {
    return m;
  }

  const uint16_t src_w = static_cast<uint16_t>(std::max(0, bgr.cols));
  const uint16_t src_h = static_cast<uint16_t>(std::max(0, bgr.rows));

  cuas::Ownship own_yaw;
  own_yaw.valid = cue.valid;
  own_yaw.yaw_rad = cue.yaw_rad;
  const auto turn = cuas::compute_reacquire_turn(own_yaw, cue,
                                                last_meas_t_ >= 0.0 ? &last_good_ : nullptr, cfg_.cam);
  m.yaw_err_rad = turn.az_body_rad;
  m.in_fov = cue.valid && !turn.off_fov;

  std::vector<cuas::ImageDetection> raw;
  std::vector<cuas::ImageDetection> dets;
  if (run_detector) {
    raw = det_->detect(bgr);
    if (have_yaw_) {
      tracker_.compensate_yaw(cuas::wrap_pi(cue.yaw_rad - last_yaw_), cfg_.cam);
    }
    last_yaw_ = cue.yaw_rad;
    have_yaw_ = cue.valid;
    dets = gate_for_assoc(raw, cfg_.lock, src_w, src_h);
    tracker_.update(dets);
    const bool within_coast =
        last_meas_t_ >= 0.0 && (t_s - last_meas_t_) <= static_cast<double>(cfg_.lock.t_coast_s);
    if (dets.empty() && within_coast && !turn.off_fov) {
      // Brief miss, still in FOV: OC-SORT predicted boxes (yaw-compensated).
      for (const auto& t : tracker_.tracks()) {
        if (t.time_since_update <= 8 && t.hits >= 1) {
          dets.push_back(t.box);
        }
      }
    }
  }

  if (any_class(raw, cuas::Classification::Person)) {
    m.classification = cuas::Classification::Person;
  } else if (any_class(raw, cuas::Classification::Bird) && dets.empty()) {
    m.classification = cuas::Classification::Bird;
  }

  auto assoc = cuas::associate_to_uplink(dets, cue, cfg_.cam, cfg_.handover);

  bool box_ok = false;
  cuas::BirdUasVerdict discrim{};
  if (assoc.ok) {
    box_ok = cfg_.lock.acceptAutoBox(
        assoc.det.class_id, static_cast<float>(assoc.det.score), static_cast<float>(assoc.det.w),
        static_cast<float>(assoc.det.h), src_w, src_h, static_cast<float>(cue.range_m),
        static_cast<float>(cfg_.cam.fx));
    cuas::BirdUasObservation obs;
    obs.t_s = t_s;
    obs.u = assoc.det.u;
    obs.v = assoc.det.v;
    obs.w = assoc.det.w;
    obs.h = assoc.det.h;
    obs.range_m = cue.range_m;
    obs.fx = cfg_.cam.fx;
    obs.speed_mps = cue.speed_mps;
    obs.class_id = assoc.det.class_id;
    obs.class_score = assoc.det.class_score > 0.0 ? assoc.det.class_score : assoc.det.score;
    obs.p_uas = assoc.det.p_uas;
    obs.p_bird = assoc.det.p_bird;
    obs.p_person = assoc.det.p_person;
    discrim = discrim_.update(obs, cfg_.gates);
  }

  confirm_.push(assoc.ok && !assoc.ambiguous && box_ok && discrim.may_lock);

  m.ambiguous = assoc.ambiguous;
  m.confirm_hits = static_cast<uint8_t>(confirm_.hits());
  m.nis = assoc.ok ? assoc.nis : 1e3;

  if (assoc.ok) {
    m.associated = true;
    m.associated_track_id = cue.track_id;
    m.az_rad = assoc.az_rad;
    m.el_rad = assoc.el_rad;
    m.bbox_u = assoc.det.u;
    m.bbox_v = assoc.det.v;
    m.bbox_w = assoc.det.w;
    m.bbox_h = assoc.det.h;
    m.classification = discrim.fused_class;
    const double span = std::max(assoc.det.w, assoc.det.h);
    const double expected = cfg_.cam.fx * cfg_.gates.target_size_m_default / std::max(cue.range_m, 1.0);
    const double size_ratio = span / std::max(expected, 1.0);
    const bool id_ok = discrim.may_lock && m.classification == cuas::Classification::Uas;
    m.quality = cuas::q_lock(assoc.det.score, assoc.nis, false, size_ratio, id_ok, cfg_.gates);
  } else if (assoc.ambiguous) {
    m.associated = false;
    m.quality = 0.0;
  }

  // Range is always the uplink/fused cue. Never a monocular bbox range for fire.
  m.range_m = cue.valid ? cue.range_m : 0.0;
  m.range_valid = false;
  const double closing = std::max(cue.closing_mps, 0.5);
  m.range_to_go_s = m.range_m / closing;

  if (m.associated && have_last_ && t_s > last_t_) {
    const double dt = t_s - last_t_;
    m.los_rate_az = cuas::wrap_pi(m.az_rad - last_az_) / dt;
    m.los_rate_el = (m.el_rad - last_el_) / dt;
  }
  if (m.associated) {
    last_az_ = m.az_rad;
    last_el_ = m.el_rad;
    last_t_ = t_s;
    have_last_ = true;
  }

  std::string why;
  const bool envelope = cuas::vision_terminal_ok(m.associated, m.quality, m.range_m, cfg_.handover, &why);
  (void)why;
  const double q_min = std::max(static_cast<double>(cfg_.lock.lock_quality_min), cfg_.handover.min_quality);
  m.locked = envelope && confirm_.confirmed() && !m.ambiguous && box_ok && discrim.may_lock &&
             m.quality >= q_min && m.classification == cuas::Classification::Uas;

  if (assoc.ok && box_ok) {
    last_good_ = m;
    last_meas_t_ = t_s;
  } else if (last_meas_t_ >= 0.0 && (t_s - last_meas_t_) <= static_cast<double>(cfg_.lock.t_coast_s) &&
             last_good_.classification == cuas::Classification::Uas) {
    // Predict LOS from uplink (plus last seeker). Do not drop on a brief miss.
    const double age = t_s - last_meas_t_;
    m.associated = true;
    m.associated_track_id = last_good_.associated_track_id;
    m.az_rad = cue.valid ? cue.az_rad : last_good_.az_rad;
    m.el_rad = cue.valid ? cue.el_rad : last_good_.el_rad;
    m.bbox_u = last_good_.bbox_u;
    m.bbox_v = last_good_.bbox_v;
    m.bbox_w = last_good_.bbox_w;
    m.bbox_h = last_good_.bbox_h;
    m.classification = last_good_.classification;
    m.los_rate_az = last_good_.los_rate_az;
    m.los_rate_el = last_good_.los_rate_el;
    m.quality = std::max(0.35, last_good_.quality * (1.0 - 0.5 * (age / std::max(1e-6, static_cast<double>(cfg_.lock.t_coast_s)))));
    m.nis = last_good_.nis;
    m.confirm_hits = last_good_.confirm_hits;
    m.in_fov = !turn.off_fov;
    m.yaw_err_rad = turn.az_body_rad;
    m.locked = last_good_.locked && m.in_fov && m.classification == cuas::Classification::Uas;
  }

  if (m.classification == cuas::Classification::Bird ||
      m.classification == cuas::Classification::Person) {
    m.locked = false;
  }
  return m;
}

}  // namespace cuas_vision
