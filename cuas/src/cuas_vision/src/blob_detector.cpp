#include "cuas_vision/detector.hpp"

#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace cuas_vision {

BlobUasDetector::BlobUasDetector(int min_area_px) : min_area_px_(min_area_px) {}

std::vector<cuas::ImageDetection> BlobUasDetector::detect(const cv::Mat& bgr) {
  std::vector<cuas::ImageDetection> out;
  if (bgr.empty()) {
    return out;
  }
  cv::Mat gray, blur, mask;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, blur, cv::Size(5, 5), 0);
  cv::threshold(blur, mask, 90, 255, cv::THRESH_BINARY_INV);
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3}));

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  for (const auto& c : contours) {
    const double area = cv::contourArea(c);
    if (area < static_cast<double>(min_area_px_)) {
      continue;
    }
    const cv::Rect r = cv::boundingRect(c);
    const double aspect = r.height > 0 ? static_cast<double>(r.width) / r.height : 0.0;
    if (aspect < 0.25 || aspect > 4.0) {
      continue;
    }
    cuas::ImageDetection d;
    d.u = r.x + 0.5 * r.width;
    d.v = r.y + 0.5 * r.height;
    d.w = r.width;
    d.h = r.height;
    d.score = std::min(1.0, area / 80.0);
    // Quad-like → UAS. Elongated ellipse (SIL bird) → bird: no TERMINAL / no fire.
    const bool elongated = aspect > 2.15 || aspect < (1.0 / 2.15);
    d.class_id = static_cast<uint8_t>(elongated ? cuas::Classification::Bird : cuas::Classification::Uas);
    d.class_score = d.score;
    d.p_uas = d.score;
    d.p_bird = 0.0;
    d.p_person = 0.0;
    out.push_back(d);
  }
  return out;
}

}  // namespace cuas_vision
