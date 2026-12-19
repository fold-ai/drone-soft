# YOLOX TensorRT FP16 @1280 (Orin seeker)

Apache-2.0 **Megvii YOLOX** (or original RT-DETR). **Not** Ultralytics YOLO11/26 (AGPL). **Not** Isaac ROS. NMS runs in `cuas_vision` C++, never inside the engine.

## Contract

| Item | Value |
| --- | --- |
| Input | NCHW RGB, **center** letterbox (drone-soft `detector.cpp`, pad 114), `imgsz=1280`, **RGB/255**. Native Megvii top-left 0–255 is `letterbox_style:=topleft input_scale:=1.0` |
| Precision | TensorRT **FP16** (I/O may still be FP32) |
| Output | Decoded `cx,cy,w,h,obj,cls…` then CPU NMS (`nms_iou=0.45`, `max_dets=32`) |
| Classes | Program: `0=Uas, 1=Bird, 2=Person`. COCO SIL fallback only |
| Engine portability | **None.** Build on the Orin that flies. x86 `.engine` is SIL-only |

## Export (x86 or Orin)

From [Megvii YOLOX](https://github.com/Megvii-BaseDetection/YOLOX) (Apache-2.0):

```bash
python tools/export_onnx.py --output-name yolox_s_1280.onnx -n yolox-s --input imgsz \
  --dynamic --decode_in_inference
# then reshape / fix input to 1x3x1280x1280 for the seeker
```

Train seed (ops-safe): DUT + MAV-VID + Halmstad `drone|bird`. Do not `import ultralytics`.

Copy the **ONNX** to the Orin. Do not copy an x86 `.engine`.

## Build engine (on Orin)

```bash
python3 cuas/tools/build_tensorrt_engine.py \
  --onnx yolox_s_1280.onnx \
  --engine /opt/cuas/yolox_s_1280.fp16.engine
# alias: cuas/tools/build_yolox_engine.py (same flags)
```

`trtexec --fp16` only. No EfficientNMS plugin. SIL x86: add `--allow-x86-sil` and never ship that file.

## Run

```bash
ros2 launch cuas_bringup sil.launch.py use_vision:=true
# then, on Orin, override:
# backend:=yolox_tensorrt model_path:=/opt/cuas/yolox_s_1280.fp16.engine engine_imgsz:=1280
```

Without TensorRT or without an engine, `create_detector("auto")` falls back to OpenCV blob SIL. An explicit `yolox_tensorrt` backend with a missing engine is **null** (fail-closed), not a silent blob swap.
