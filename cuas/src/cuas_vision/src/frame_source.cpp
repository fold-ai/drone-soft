#include "cuas_vision/frame_source.hpp"

#include "cuas_core/kinematics.hpp"

#include <cmath>
#include <opencv2/imgproc.hpp>

namespace cuas_vision {
namespace {

void draw_quad(cv::Mat& img, double u, double v, double span_px) {
  const int x = static_cast<int>(std::lround(u));
  const int y = static_cast<int>(std::lround(v));
  if (span_px < 1.5) {
    if (x >= 0 && y >= 0 && x < img.cols && y < img.rows) {
      img.at<cv::Vec3b>(y, x) = {20, 20, 20};
    }
    return;
  }
  const int arm = std::max(2, static_cast<int>(std::lround(0.5 * span_px)));
  const int body = std::max(2, arm / 3);
  const int thick = std::max(2, arm / 4);
  const cv::Scalar dark(25, 25, 28);
  cv::rectangle(img, {x - body, y - body}, {x + body, y + body}, dark, cv::FILLED);
  cv::line(img, {x - arm, y - arm}, {x + arm, y + arm}, dark, thick);
  cv::line(img, {x - arm, y + arm}, {x + arm, y - arm}, dark, thick);
  const int r = std::max(1, body);
  cv::circle(img, {x - arm, y - arm}, r, dark, cv::FILLED);
  cv::circle(img, {x + arm, y - arm}, r, dark, cv::FILLED);
  cv::circle(img, {x - arm, y + arm}, r, dark, cv::FILLED);
  cv::circle(img, {x + arm, y + arm}, r, dark, cv::FILLED);
}

/// Elongated silhouette so the blob detector labels bird, not UAS.
/// Keep the minor axis thin vs 5×5 blur so the bbox stays aspect > 2.15.
void draw_bird(cv::Mat& img, double u, double v, double span_px) {
  const int x = static_cast<int>(std::lround(u));
  const int y = static_cast<int>(std::lround(v));
  if (span_px < 2.0) {
    return;
  }
  const int major = std::max(18, static_cast<int>(std::lround(0.9 * span_px)));
  const int minor = 2;
  cv::ellipse(img, {x, y}, {major, minor}, 18.0, 0.0, 360.0, cv::Scalar(40, 52, 65), cv::FILLED);
}

}  // namespace

FileReplaySource::FileReplaySource(const std::string& path) {
  cap_.open(path);
}

bool FileReplaySource::grab(cv::Mat& bgr, double& t_s) {
  if (!cap_.read(bgr) || bgr.empty()) {
    return false;
  }
  t_s_ += 1.0 / std::max(1.0, cap_.get(cv::CAP_PROP_FPS));
  t_s = t_s_;
  return true;
}

V4l2Source::V4l2Source(int device, int width, int height) {
  cap_.open(device, cv::CAP_V4L2);
  if (cap_.isOpened()) {
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, width);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height);
  }
}

bool V4l2Source::grab(cv::Mat& bgr, double& t_s) {
  if (!cap_.read(bgr) || bgr.empty()) {
    return false;
  }
  t_s = 0.0;
  return true;
}

GstSource::GstSource(const std::string& pipeline) {
  cap_.open(pipeline, cv::CAP_GSTREAMER);
}

bool GstSource::grab(cv::Mat& bgr, double& t_s) {
  if (!cap_.read(bgr) || bgr.empty()) {
    return false;
  }
  t_s = 0.0;
  return true;
}

SyntheticScene::SyntheticScene(cuas::CameraModel cam, double wingspan_m)
    : cam_(cam), wingspan_m_(wingspan_m) {}

cv::Mat SyntheticScene::render(const cuas::Ownship& own, const cuas::KinematicState& tgt,
                               bool visible) const {
  SyntheticActors actors;
  actors.drone_wingspan_m = wingspan_m_;
  actors.drone_visible = visible;
  return render(own, tgt, actors);
}

cv::Mat SyntheticScene::render(const cuas::Ownship& own, const cuas::KinematicState& tgt,
                               const SyntheticActors& actors) const {
  cv::Mat img(cam_.height, cam_.width, CV_8UC3);
  if (actors.tube_occluded) {
    img.setTo(cv::Scalar(18, 16, 14));
    return img;
  }
  for (int y = 0; y < img.rows; ++y) {
    const int v = 210 - (40 * y) / std::max(img.rows, 1);
    img.row(y).setTo(cv::Scalar(v + 15, v + 8, v));
  }
  if (!own.valid) {
    return img;
  }
  const auto cue = cuas::predict_los(own, tgt, 0);
  if (!cue.valid) {
    return img;
  }
  if (actors.bird_enabled) {
    const double az_cam = cue.az_rad - own.yaw_rad + actors.bird_az_offset_rad;
    const double el_cam = cue.el_rad + actors.bird_el_offset_rad;
    double u = 0, v = 0;
    if (cam_.project(az_cam, el_cam, u, v)) {
      const double span_px = cam_.fx * actors.bird_wingspan_m / std::max(cue.range_m, 1.0);
      draw_bird(img, u, v, span_px);
    }
  }
  if (!actors.drone_visible) {
    return img;
  }
  const double az_cam = cue.az_rad - own.yaw_rad;
  double u = 0, v = 0;
  if (!cam_.project(az_cam, cue.el_rad, u, v)) {
    return img;
  }
  const double span_px = cam_.fx * actors.drone_wingspan_m / std::max(cue.range_m, 1.0);
  draw_quad(img, u, v, span_px);
  return img;
}

SyntheticSource::SyntheticSource(cuas::CameraModel cam, double wingspan_m)
    : scene_(cam, wingspan_m) {}

void SyntheticSource::set_state(const cuas::Ownship& own, const std::optional<cuas::KinematicState>& tgt,
                                bool visible) {
  own_ = own;
  tgt_ = tgt;
  visible_ = visible;
}

bool SyntheticSource::grab(cv::Mat& bgr, double& t_s) {
  t_s_ += 0.025;
  t_s = own_.t_s > 0.0 ? own_.t_s : t_s_;
  if (!tgt_.has_value()) {
    bgr = scene_.render(own_, {}, false);
    return true;
  }
  bgr = scene_.render(own_, *tgt_, visible_);
  return true;
}

std::unique_ptr<FrameSource> create_frame_source(const std::string& kind, const std::string& path,
                                                 const std::string& gst_pipeline, int device,
                                                 const cuas::CameraModel& cam) {
  if (kind == "file") {
    return std::make_unique<FileReplaySource>(path);
  }
  if (kind == "v4l2") {
    return std::make_unique<V4l2Source>(device, cam.width, cam.height);
  }
  if (kind == "gst") {
    return std::make_unique<GstSource>(gst_pipeline);
  }
  return std::make_unique<SyntheticSource>(cam);
}

}  // namespace cuas_vision
