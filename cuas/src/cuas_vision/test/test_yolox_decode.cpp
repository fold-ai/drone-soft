#include "cuas_vision/detector.hpp"
#include "cuas_vision/yolox_decode.hpp"

#include <gtest/gtest.h>

using namespace cuas_vision;

TEST(YoloxLetterbox, CenterMatchesDetectCpp) {
  // vision/detect/src/detector.cpp: pad = 0.5 * (dst - scaled)
  const Letterbox lb = make_letterbox(1920, 1080, 1280, LetterboxStyle::Center);
  EXPECT_NEAR(lb.scale, 1280.0f / 1920.0f, 1e-5f);
  EXPECT_EQ(lb.resized_w, 1280);
  EXPECT_EQ(lb.resized_h, 720);
  EXPECT_NEAR(lb.pad_x, 0.f, 1e-3f);
  EXPECT_NEAR(lb.pad_y, 0.5f * (1280.f - 720.f), 1e-3f);
}

TEST(YoloxLetterbox, TopLeftMegvii) {
  const Letterbox lb = make_letterbox(1920, 1080, 1280, LetterboxStyle::TopLeft);
  EXPECT_EQ(lb.resized_w, 1280);
  EXPECT_EQ(lb.resized_h, 720);
  EXPECT_NEAR(lb.pad_x, 0.f, 1e-3f);
  EXPECT_NEAR(lb.pad_y, 0.f, 1e-3f);
}

TEST(YoloxLetterbox, UnletterboxInvertsCenter) {
  const Letterbox lb = make_letterbox(640, 480, 1280, LetterboxStyle::Center);
  YoloxBox box;
  const float cx = 100.f * lb.scale + lb.pad_x;
  const float cy = 80.f * lb.scale + lb.pad_y;
  unletterbox_cxcywh(lb, cx, cy, 20.f * lb.scale, 10.f * lb.scale, &box);
  EXPECT_NEAR(box.u, 100.f, 0.6f);
  EXPECT_NEAR(box.v, 80.f, 0.6f);
  EXPECT_NEAR(box.w, 20.f, 0.6f);
  EXPECT_NEAR(box.h, 10.f, 0.6f);
}

TEST(YoloxNms, XywhMatchesDetectCpp) {
  EXPECT_GT(box_iou_xywh(0, 0, 10, 10, 1, 1, 10, 10), 0.5f);
  EXPECT_NEAR(box_iou_xywh(0, 0, 10, 10, 20, 20, 5, 5), 0.f, 1e-6f);
}

TEST(YoloxClassMap, ProgramAndCoco) {
  EXPECT_EQ(map_yolox_class(0, YoloxClassLayout::Program), 1);  // Uas
  EXPECT_EQ(map_yolox_class(1, YoloxClassLayout::Program), 2);  // Bird
  EXPECT_EQ(map_yolox_class(2, YoloxClassLayout::Program), 4);  // Person
  EXPECT_EQ(map_yolox_class(0, YoloxClassLayout::Coco), 4);     // Person
  EXPECT_EQ(map_yolox_class(14, YoloxClassLayout::Coco), 2);    // Bird
  EXPECT_EQ(map_yolox_class(4, YoloxClassLayout::Coco), 1);     // else Uas
}

TEST(YoloxNms, SuppressesOverlapKeepsFar) {
  YoloxBox a;
  a.u = 100;
  a.v = 100;
  a.w = 40;
  a.h = 40;
  a.score = 0.9f;
  a.class_id = 1;
  YoloxBox b = a;
  b.score = 0.6f;
  b.u = 105;
  YoloxBox c = a;
  c.u = 400;
  c.score = 0.8f;
  const auto kept = nms_class_aware({a, b, c}, 0.5f, 16);
  ASSERT_EQ(kept.size(), 2u);
  EXPECT_NEAR(kept[0].score, 0.9f, 1e-5f);
  EXPECT_NEAR(kept[1].u, 400.f, 1e-3f);
}

TEST(YoloxDecode, SyntheticDecodedNc) {
  // One prediction: cx,cy,w,h,obj,cls_uas at network pixels, imgsz=1280, src=1280x1280.
  const float row[6] = {100.f, 80.f, 20.f, 10.f, 0.9f, 0.95f};
  const int dims[2] = {1, 6};
  const YoloxTensor t = yolox_tensor_from_shape(row, dims, 2);
  EXPECT_FALSE(t.channel_first);
  EXPECT_EQ(t.n, 1);
  EXPECT_EQ(t.c, 6);
  YoloxConfig cfg;
  cfg.imgsz = 1280;
  cfg.conf_thresh = 0.25f;
  cfg.class_layout = YoloxClassLayout::Program;
  const Letterbox lb = make_letterbox(1280, 1280, 1280);
  const auto dets = decode_yolox(t, lb, cfg);
  ASSERT_EQ(dets.size(), 1u);
  EXPECT_NEAR(dets[0].u, 100.f, 0.6f);
  EXPECT_NEAR(dets[0].v, 80.f, 0.6f);
  EXPECT_NEAR(dets[0].score, 0.9f * 0.95f, 1e-4f);
  EXPECT_EQ(dets[0].class_id, 1);
}

TEST(YoloxDecode, ChannelFirstAndPersonClass) {
  // [C, N] = 8 x 1: cx cy w h obj c0 c1 c2 (class 2 = person).
  const float data[8] = {50.f, 60.f, 12.f, 12.f, 1.f, 0.1f, 0.1f, 0.9f};
  const int dims[2] = {8, 1};
  const YoloxTensor t = yolox_tensor_from_shape(data, dims, 2);
  EXPECT_TRUE(t.channel_first);
  EXPECT_EQ(t.n, 1);
  EXPECT_EQ(t.c, 8);
  YoloxConfig cfg;
  cfg.class_layout = YoloxClassLayout::Program;
  const Letterbox lb = make_letterbox(1280, 1280, 1280);
  const auto dets = decode_yolox(t, lb, cfg);
  ASSERT_EQ(dets.size(), 1u);
  EXPECT_EQ(dets[0].class_id, 4);  // Person
  EXPECT_NEAR(dets[0].p_person, 0.9f, 1e-5f);
  EXPECT_NEAR(dets[0].p_bird, 0.1f, 1e-5f);
}

TEST(YoloxDecode, ProgramBirdClassHead) {
  // Halmstad-style Program layout: 0=uas 1=bird 2=person. No Ultralytics.
  const float data[8] = {50.f, 60.f, 20.f, 16.f, 1.f, 0.12f, 0.91f, 0.04f};
  const int dims[2] = {8, 1};
  const YoloxTensor t = yolox_tensor_from_shape(data, dims, 2);
  YoloxConfig cfg;
  cfg.class_layout = YoloxClassLayout::Program;
  const Letterbox lb = make_letterbox(1280, 1280, 1280);
  const auto dets = decode_yolox(t, lb, cfg);
  ASSERT_EQ(dets.size(), 1u);
  EXPECT_EQ(dets[0].class_id, 2);  // Bird
  EXPECT_NEAR(dets[0].p_bird, 0.91f, 1e-5f);
  EXPECT_NEAR(dets[0].p_uas, 0.12f, 1e-5f);
  EXPECT_LT(dets[0].p_uas, 0.70f);
}

TEST(YoloxDecode, BelowConfDropped) {
  const float row[6] = {100.f, 80.f, 20.f, 10.f, 0.05f, 0.05f};
  const int dims[2] = {1, 6};
  const auto t = yolox_tensor_from_shape(row, dims, 2);
  YoloxConfig cfg;
  cfg.conf_thresh = 0.25f;
  const Letterbox lb = make_letterbox(1280, 1280, 1280);
  EXPECT_TRUE(decode_yolox(t, lb, cfg).empty());
}

TEST(TensorRtFactory, MissingEngineReturnsNull) {
  EXPECT_EQ(make_tensorrt_detector("", {}), nullptr);
  EXPECT_EQ(make_tensorrt_detector("/no/such/yolox.engine", {}), nullptr);
}

TEST(CreateDetector, BlobWhenNoModel) {
  auto d = create_detector("opencv_blob", "");
  ASSERT_TRUE(d);
  EXPECT_EQ(d->backend(), "opencv_blob");
}

TEST(CreateDetector, AutoFallsBackToBlob) {
  auto d = create_detector("auto", "");
  ASSERT_TRUE(d);
  EXPECT_EQ(d->backend(), "opencv_blob");
}

TEST(CreateDetector, ExplicitTensorRtWithoutEngineIsNull) {
  // Fail-closed: do not silently swap in blob (or Ultralytics) when the operator asked for TRT.
  EXPECT_EQ(create_detector("yolox_tensorrt", "/no/such/yolox.engine"), nullptr);
}

TEST(CreateDetector, ExplicitOrtWithoutOnnxIsNull) {
  // x86 SIL: TensorRT is a stub. Explicit yolox_ort must not fall back to blob or Ultralytics.
  EXPECT_EQ(create_detector("yolox_ort", ""), nullptr);
  EXPECT_EQ(create_detector("yolox_ort", "/no/such/yolox.onnx"), nullptr);
  EXPECT_EQ(create_detector("onnxruntime", "yolov8n.onnx"), nullptr);
}

TEST(OrtFactory, MissingOnnxReturnsNull) {
  EXPECT_EQ(make_ort_detector("", {}), nullptr);
  EXPECT_EQ(make_ort_detector("/no/such/yolox.onnx", {}), nullptr);
}
