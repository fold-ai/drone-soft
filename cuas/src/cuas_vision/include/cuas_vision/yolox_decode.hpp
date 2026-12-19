#pragma once

#include <cstdint>
#include <vector>

namespace cuas_vision {

/// Class index mapping for the seeker. Program layout is DUT + MAV-VID + Halmstad
/// `drone|bird` plus person-inhibit. COCO is a SIL fallback only.
enum class YoloxClassLayout : uint8_t {
  Program = 0,  // 0=Uas, 1=Bird, 2=Person
  Coco = 1,     // 0=Person, 14=Bird, else Uas
};

struct YoloxConfig {
  int imgsz = 1280;
  float conf_thresh = 0.25f;
  float nms_iou = 0.65f;
  YoloxClassLayout class_layout = YoloxClassLayout::Program;
  /// Megvii YOLOX uses 0–255 (`input_scale=1`). Not Ultralytics 1/255.
  float input_scale = 1.0f;
  int pad_value = 114;
  int max_dets = 64;
};

/// Megvii YOLOX letterbox: uniform scale, pad 114, content at **top-left** (not center).
struct Letterbox {
  int imgsz = 1280;
  int src_w = 0;
  int src_h = 0;
  float scale = 1.0f;
  int pad_x = 0;
  int pad_y = 0;
  int resized_w = 0;
  int resized_h = 0;
};

struct YoloxBox {
  float u = 0.f;
  float v = 0.f;
  float w = 0.f;
  float h = 0.f;
  float score = 0.f;
  uint8_t class_id = 1;  // cuas::Classification::Uas
};

struct YoloxTensor {
  const float* data = nullptr;
  int n = 0;  // predictions
  int c = 0;  // attributes per prediction
  bool channel_first = false;
};

Letterbox make_letterbox(int src_w, int src_h, int imgsz);

void unletterbox_cxcywh(const Letterbox& lb, float cx, float cy, float w, float h, YoloxBox* out);

uint8_t map_yolox_class(int class_index, YoloxClassLayout layout);

float box_iou_cxcywh(const YoloxBox& a, const YoloxBox& b);

/// Class-aware NMS. Always runs in our C++ — never inside the TensorRT engine.
std::vector<YoloxBox> nms_class_aware(std::vector<YoloxBox> dets, float iou_thresh, int max_dets);

/// Decode Megvii YOLOX decoded output (`cx,cy,w,h,obj,cls...`) in network pixels.
/// Accepts `[N,C]` or `[C,N]` (and the leading batch dim already squeezed).
std::vector<YoloxBox> decode_yolox(const YoloxTensor& t, const Letterbox& lb, const YoloxConfig& cfg);

/// Infer `[n,c]` vs `[c,n]` from a rank-2 / squeezed rank-3 shape.
YoloxTensor yolox_tensor_from_shape(const float* data, const int* dims, int ndims);

}  // namespace cuas_vision
