#pragma once

#include "cuas_core/camera_model.hpp"
#include "cuas_vision/yolox_decode.hpp"

#include <algorithm>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace cuas_vision {

inline cv::Mat letterbox_bgr(const cv::Mat& bgr, const Letterbox& lb, int pad_value = 114) {
  cv::Mat canvas(lb.imgsz, lb.imgsz, CV_8UC3, cv::Scalar(pad_value, pad_value, pad_value));
  if (bgr.empty() || lb.resized_w <= 0 || lb.resized_h <= 0) {
    return canvas;
  }
  cv::Mat resized;
  cv::resize(bgr, resized, {lb.resized_w, lb.resized_h}, 0, 0, cv::INTER_LINEAR);
  const int x = std::clamp(static_cast<int>(lb.pad_x), 0, std::max(0, lb.imgsz - 1));
  const int y = std::clamp(static_cast<int>(lb.pad_y), 0, std::max(0, lb.imgsz - 1));
  const int w = std::min(lb.resized_w, lb.imgsz - x);
  const int h = std::min(lb.resized_h, lb.imgsz - y);
  if (w > 0 && h > 0) {
    resized(cv::Rect(0, 0, w, h)).copyTo(canvas(cv::Rect(x, y, w, h)));
  }
  return canvas;
}

inline void canvas_bgr_to_nchw_rgb(const cv::Mat& canvas, float input_scale, std::vector<float>* nchw) {
  const int s = canvas.rows;
  const size_t plane = static_cast<size_t>(s) * static_cast<size_t>(s);
  nchw->assign(3 * plane, 0.f);
  for (int y = 0; y < s; ++y) {
    const auto* row = canvas.ptr<cv::Vec3b>(y);
    for (int x = 0; x < s; ++x) {
      const size_t p = static_cast<size_t>(y) * static_cast<size_t>(s) + static_cast<size_t>(x);
      (*nchw)[p] = static_cast<float>(row[x][2]) * input_scale;
      (*nchw)[plane + p] = static_cast<float>(row[x][1]) * input_scale;
      (*nchw)[2 * plane + p] = static_cast<float>(row[x][0]) * input_scale;
    }
  }
}

inline std::vector<cuas::ImageDetection> yolox_boxes_to_dets(const std::vector<YoloxBox>& boxes) {
  std::vector<cuas::ImageDetection> out;
  out.reserve(boxes.size());
  for (const auto& b : boxes) {
    cuas::ImageDetection d;
    d.u = b.u;
    d.v = b.v;
    d.w = b.w;
    d.h = b.h;
    d.score = b.score;
    d.class_id = b.class_id;
    d.class_score = b.score;
    d.p_uas = b.p_uas;
    d.p_bird = b.p_bird;
    d.p_person = b.p_person;
    out.push_back(d);
  }
  return out;
}

}  // namespace cuas_vision
