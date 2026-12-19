#include "cuas_vision/yolox_decode.hpp"

#include <algorithm>
#include <cmath>

namespace cuas_vision {
namespace {

float at(const YoloxTensor& t, int pred, int attr) {
  if (t.channel_first) {
    return t.data[static_cast<size_t>(attr) * static_cast<size_t>(t.n) + static_cast<size_t>(pred)];
  }
  return t.data[static_cast<size_t>(pred) * static_cast<size_t>(t.c) + static_cast<size_t>(attr)];
}

}  // namespace

Letterbox make_letterbox(int src_w, int src_h, int imgsz) {
  Letterbox lb;
  lb.imgsz = imgsz;
  lb.src_w = src_w;
  lb.src_h = src_h;
  if (src_w <= 0 || src_h <= 0 || imgsz <= 0) {
    return lb;
  }
  lb.scale = std::min(static_cast<float>(imgsz) / static_cast<float>(src_w),
                      static_cast<float>(imgsz) / static_cast<float>(src_h));
  lb.resized_w = std::max(1, static_cast<int>(std::round(static_cast<float>(src_w) * lb.scale)));
  lb.resized_h = std::max(1, static_cast<int>(std::round(static_cast<float>(src_h) * lb.scale)));
  lb.pad_x = 0;
  lb.pad_y = 0;
  return lb;
}

void unletterbox_cxcywh(const Letterbox& lb, float cx, float cy, float w, float h, YoloxBox* out) {
  if (!out || lb.scale <= 0.f) {
    return;
  }
  const float x = (cx - 0.5f * w - static_cast<float>(lb.pad_x)) / lb.scale;
  const float y = (cy - 0.5f * h - static_cast<float>(lb.pad_y)) / lb.scale;
  const float bw = w / lb.scale;
  const float bh = h / lb.scale;
  const float src_w = static_cast<float>(std::max(1, lb.src_w));
  const float src_h = static_cast<float>(std::max(1, lb.src_h));
  out->u = std::clamp(x + 0.5f * bw, 0.f, src_w);
  out->v = std::clamp(y + 0.5f * bh, 0.f, src_h);
  out->w = std::clamp(bw, 0.f, src_w);
  out->h = std::clamp(bh, 0.f, src_h);
}

uint8_t map_yolox_class(int class_index, YoloxClassLayout layout) {
  // Numeric values match cuas::Classification without pulling Eigen into this TU.
  constexpr uint8_t kUnknown = 0;
  constexpr uint8_t kUas = 1;
  constexpr uint8_t kBird = 2;
  constexpr uint8_t kPerson = 4;
  if (class_index < 0) {
    return kUnknown;
  }
  if (layout == YoloxClassLayout::Program) {
    if (class_index == 0) {
      return kUas;
    }
    if (class_index == 1) {
      return kBird;
    }
    if (class_index == 2) {
      return kPerson;
    }
    return kUas;
  }
  // COCO SIL fallback only.
  if (class_index == 0) {
    return kPerson;
  }
  if (class_index == 14) {
    return kBird;
  }
  return kUas;
}

float box_iou_cxcywh(const YoloxBox& a, const YoloxBox& b) {
  const float ax0 = a.u - 0.5f * a.w;
  const float ay0 = a.v - 0.5f * a.h;
  const float ax1 = a.u + 0.5f * a.w;
  const float ay1 = a.v + 0.5f * a.h;
  const float bx0 = b.u - 0.5f * b.w;
  const float by0 = b.v - 0.5f * b.h;
  const float bx1 = b.u + 0.5f * b.w;
  const float by1 = b.v + 0.5f * b.h;
  const float ix0 = std::max(ax0, bx0);
  const float iy0 = std::max(ay0, by0);
  const float ix1 = std::min(ax1, bx1);
  const float iy1 = std::min(ay1, by1);
  const float iw = std::max(0.f, ix1 - ix0);
  const float ih = std::max(0.f, iy1 - iy0);
  const float inter = iw * ih;
  const float uni = std::max(1e-6f, a.w * a.h + b.w * b.h - inter);
  return inter / uni;
}

std::vector<YoloxBox> nms_class_aware(std::vector<YoloxBox> dets, float iou_thresh, int max_dets) {
  std::sort(dets.begin(), dets.end(), [](const YoloxBox& a, const YoloxBox& b) { return a.score > b.score; });
  std::vector<YoloxBox> kept;
  kept.reserve(static_cast<size_t>(std::max(1, max_dets)));
  for (const auto& cand : dets) {
    bool suppressed = false;
    for (const auto& prior : kept) {
      if (cand.class_id == prior.class_id && box_iou_cxcywh(cand, prior) > iou_thresh) {
        suppressed = true;
        break;
      }
    }
    if (!suppressed) {
      kept.push_back(cand);
    }
    if (static_cast<int>(kept.size()) >= max_dets) {
      break;
    }
  }
  return kept;
}

YoloxTensor yolox_tensor_from_shape(const float* data, const int* dims, int ndims) {
  YoloxTensor t;
  t.data = data;
  if (!data || !dims || ndims <= 0) {
    return t;
  }
  auto looks_like_attrs = [](int d) { return d >= 4 && d <= 128; };
  // Squeeze leading batch ones, keep at least one dim.
  int start = 0;
  while (start < ndims - 1 && dims[start] == 1) {
    ++start;
  }
  const int rank = ndims - start;
  if (rank == 1) {
    if (looks_like_attrs(dims[start])) {
      t.n = 1;
      t.c = dims[start];
    } else {
      t.n = dims[start];
      t.c = 1;
    }
    return t;
  }
  const int a = dims[start];
  const int b = dims[start + 1];
  const bool a_c = looks_like_attrs(a);
  const bool b_c = looks_like_attrs(b);
  if (a_c && !b_c) {
    t.channel_first = true;
    t.c = a;
    t.n = b;
  } else if (b_c && !a_c) {
    t.channel_first = false;
    t.n = a;
    t.c = b;
  } else if (a <= b) {
    t.channel_first = true;
    t.c = a;
    t.n = b;
  } else {
    t.channel_first = false;
    t.n = a;
    t.c = b;
  }
  return t;
}

std::vector<YoloxBox> decode_yolox(const YoloxTensor& t, const Letterbox& lb, const YoloxConfig& cfg) {
  std::vector<YoloxBox> cand;
  if (!t.data || t.n <= 0 || t.c < 4) {
    return cand;
  }
  cand.reserve(static_cast<size_t>(std::min(t.n, 4096)));
  const int cls0 = (t.c > 5) ? 5 : 4;
  for (int i = 0; i < t.n; ++i) {
    const float cx = at(t, i, 0);
    const float cy = at(t, i, 1);
    const float w = at(t, i, 2);
    const float h = at(t, i, 3);
    float obj = 1.f;
    if (t.c > 5) {
      obj = at(t, i, 4);
    }
    float best = 0.f;
    int best_k = 0;
    if (t.c > cls0) {
      for (int k = cls0; k < t.c; ++k) {
        const float s = at(t, i, k);
        if (s > best) {
          best = s;
          best_k = k - cls0;
        }
      }
    } else {
      best = obj;
    }
    const float score = obj * best;
    if (score < cfg.conf_thresh) {
      continue;
    }
    YoloxBox box;
    unletterbox_cxcywh(lb, cx, cy, w, h, &box);
    if (box.w < 1.f || box.h < 1.f) {
      continue;
    }
    box.score = score;
    box.class_id = map_yolox_class(best_k, cfg.class_layout);
    cand.push_back(box);
  }
  return nms_class_aware(std::move(cand), cfg.nms_iou, cfg.max_dets);
}

}  // namespace cuas_vision
