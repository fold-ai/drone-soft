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

/// Center = drone-soft `vision/detect/src/detector.cpp` (first-party, tested).
/// TopLeft = native Megvii YOLOX export.
enum class LetterboxStyle : uint8_t { Center = 0, TopLeft = 1 };

struct YoloxConfig {
  int imgsz = 1280;
  float conf_thresh = 0.25f;
  float nms_iou = 0.45f;  // detector.cpp nms_iou_
  YoloxClassLayout class_layout = YoloxClassLayout::Program;
  /// First-party detector.cpp uses RGB /255. Native Megvii YOLOX is 0–255.
  float input_scale = 1.0f / 255.0f;
  int pad_value = 114;
  int max_dets = 32;  // detector.cpp MAX_DET
  LetterboxStyle letterbox_style = LetterboxStyle::Center;
};

/// Uniform scale, pad 114. Center matches drone-soft letterbox+NMS.
struct Letterbox {
  int imgsz = 1280;
  int src_w = 0;
  int src_h = 0;
  float scale = 1.0f;
  float pad_x = 0.f;
  float pad_y = 0.f;
  int resized_w = 0;
  int resized_h = 0;
  LetterboxStyle style = LetterboxStyle::Center;
};

struct YoloxBox {
  float u = 0.f;
  float v = 0.f;
  float w = 0.f;
  float h = 0.f;
  float score = 0.f;
  uint8_t class_id = 1;  // cuas::Classification::Uas
  float p_uas = 0.f;
  float p_bird = 0.f;
  float p_person = 0.f;
};

struct YoloxTensor {
  const float* data = nullptr;
  int n = 0;  // predictions
  int c = 0;  // attributes per prediction
  bool channel_first = false;
};

Letterbox make_letterbox(int src_w, int src_h, int imgsz,
                         LetterboxStyle style = LetterboxStyle::Center);

/// Top-left xywh IoU — same formula as vision/detect/src/detector.cpp.
float box_iou_xywh(float ax, float ay, float aw, float ah, float bx, float by, float bw, float bh);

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
