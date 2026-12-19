#include "cuas_vision/pipeline.hpp"

#include <algorithm>
#include <cmath>

namespace cuas_vision {

VisionPipeline::VisionPipeline(std::unique_ptr<Detector> det, PipelineConfig cfg)
    : det_(std::move(det)),
      cfg_(cfg),
      tracker_(0.5, 0.1, 15),
      confirm_(cfg.gates.seeker_confirm_m, cfg.gates.seeker_confirm_n) {}

void VisionPipeline::reset() {
  tracker_.reset();
  confirm_.reset();
  have_last_ = false;
}

cuas::SeekerMeasurement VisionPipeline::process(const cv::Mat& bgr, double t_s,
                                                const cuas::PredLos& cue, bool run_detector) {
  cuas::SeekerMeasurement m;
  m.t_s = t_s;
  if (!det_ || bgr.empty()) {
    return m;
  }

  std::vector<cuas::ImageDetection> dets;
  if (run_detector) {
    dets = det_->detect(bgr);
    tracker_.update(dets);
  }

  auto assoc = cuas::associate_to_uplink(dets, cue, cfg_.cam, cfg_.handover);
  confirm_.push(assoc.ok && !assoc.ambiguous);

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
    m.classification = static_cast<cuas::Classification>(assoc.det.class_id);
    if (assoc.det.class_id == static_cast<uint8_t>(cuas::Classification::Bird)) {
      m.classification = cuas::Classification::Bird;
    }
    const double span = std::max(assoc.det.w, assoc.det.h);
    const double expected = cfg_.cam.fx * cfg_.gates.target_size_m_default / std::max(cue.range_m, 1.0);
    const double size_ratio = span / std::max(expected, 1.0);
    const bool id_ok = m.classification == cuas::Classification::Uas ||
                       assoc.det.class_id == 1;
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
    m.los_rate_az = (m.az_rad - last_az_) / dt;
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
  m.locked = envelope && confirm_.confirmed() && !m.ambiguous &&
             m.classification != cuas::Classification::Person &&
             m.classification != cuas::Classification::Bird;
  return m;
}

}  // namespace cuas_vision
