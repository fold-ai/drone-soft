# YOLOX-S TensorRT FP16 @1280 — Orin NX seeker

Apache-2.0 **Megvii YOLOX-S**. **Not** Ultralytics YOLO11/26 (AGPL). **Not** Isaac ROS.
NMS runs in `cuas_vision` C++, never inside the engine. Do not copy `vision/yolov8n.pt`.
Do not merge this branch to public `main`.

Export is portable (**ONNX**). The **engine is not**. Build the plan on the Orin that flies.

## Contract

| Item | Value |
| --- | --- |
| Weights | Megvii YOLOX-S Apache-2.0 (COCO bring-up, then DUT + MAV-VID + Halmstad `uas\|bird\|person`) |
| Input | NCHW RGB, **static** `1×3×1280×1280`, ONNX input name `images` |
| Official Megvii preprocess | **Top-left** letterbox, pad 114, **RGB 0–255** (`input_scale=1.0`) |
| First-party `detector.cpp` preprocess | **Center** letterbox, pad 114, **RGB/255** — keep for trained program weights |
| Precision | TensorRT **FP16** (I/O may still be FP32) |
| Head | **Decode in-graph** (`cx,cy,w,h,obj,cls…`). **No NMS** in ONNX / engine |
| Classes | COCO SIL: `class_layout=coco`. Program: `0=Uas, 1=Bird, 2=Person` |
| Engine portability | **None.** Orin NX engine ≠ x86 ≠ AGX. x86 `.engine` is SIL-only |

Launch official COCO YOLOX with `letterbox_style:=topleft input_scale:=1.0`. Program weights that match `detector.cpp` keep the node defaults (center, `/255`).

## 1. Export ONNX (x86 or Orin)

Megvii YOLOX is an **external Apache-2.0 clone**. This repo does not vendor Ultralytics and does not ship `yolov8n.pt`.

```bash
git clone https://github.com/Megvii-BaseDetection/YOLOX
pip install -v -e YOLOX   # torch + onnx; do NOT pip install ultralytics

# Official COCO YOLOX-S .pth (Apache). Not yolov8n.pt.
python3 cuas/tools/export_yolox_onnx.py \
  --yolox-root YOLOX \
  --download-coco \
  --out /tmp/yolox_s_1280.onnx

# Fine-tuned 3-class seeker head (after you train):
python3 cuas/tools/export_yolox_onnx.py \
  --yolox-root YOLOX \
  --ckpt /path/to/best_ckpt.pth \
  --num-classes 3 --class-layout program \
  --out /opt/cuas/yolox_s_1280.onnx
```

`--print-plan` prints the sidecar JSON and the exact `build_tensorrt_engine.py` argv without touching torch.

The exporter writes `/tmp/yolox_s_1280.onnx` **and** `/tmp/yolox_s_1280.onnx.json`. That sidecar is what the TensorRT wrapper consumes.

Copy the **ONNX + JSON** to the Orin. Do not copy an x86 `.engine`.

## 2. Orin NX 16GB bring-up

Target module: **Jetson Orin NX 16GB** (seeker). Raspberry Pi / CM5 is GNC/comms only.

| Item | Pick |
| --- | --- |
| Module | Orin NX 16GB (2 DLA @ 614 MHz). Not Nano (no DLA). Not AGX as the air SKU. |
| JetPack | **The flash that flies.** Program pick is JP **7.2.x**. Cookbook numbers below also cover JP **6.2 / TRT 10.3.0**. Rebuild the engine after any JetPack/TRT bump. |
| TensorRT | The one JetPack installed. Do **not** `pip install tensorrt` over it. |
| Power | **15 / 25 W `nvpmodel`**, then `jetson_clocks`. **No MAXN** on the interceptor (thermal). Confirm IDs in `/etc/nvpmodel.conf` — do not copy `nvpmodel -m 0` blindly. |
| DLA | Off for the 1280 detector (GPU FP16). DLA is for a sidecar net later. |
| Workspace | `--memPoolSize=workspace:4096` (1280 is RAM-hungry; close desktop, build one engine). |

```bash
# On the Orin NX that will fly
sudo nvpmodel -q
grep POWER_MODEL /etc/nvpmodel.conf
# 15W / 25W IDs from that file — not MAXN
sudo nvpmodel -m <ID>
sudo jetson_clocks --store
sudo jetson_clocks

python3 -c "import tensorrt as trt; print(trt.__version__)"
cat /etc/nv_tegra_release
ls /usr/src/tensorrt/bin/trtexec
```

NVIDIA: after `jetson_clocks` you cannot change `nvpmodel` until reboot.

https://docs.nvidia.com/jetson/archives/r36.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html

## 3. Build engine (on that Orin)

Wired path: export sidecar → first-party builder → `trtexec --fp16`. No EfficientNMS plugin.

```bash
python3 cuas/tools/build_tensorrt_engine.py \
  --from-export /opt/cuas/yolox_s_1280.onnx.json \
  --engine /opt/cuas/yolox_s_1280.fp16.engine

# equivalent explicit flags (same defaults):
python3 cuas/tools/build_tensorrt_engine.py \
  --onnx /opt/cuas/yolox_s_1280.onnx \
  --engine /opt/cuas/yolox_s_1280.fp16.engine \
  --input-name images \
  --shape 1x3x1280x1280
# alias: cuas/tools/build_yolox_engine.py (same flags)
```

x86 SIL only: add `--allow-x86-sil` and **never** copy that `.engine` onto the Jetson.

Benchmark the plan (network-only, not ROS e2e):

```bash
/usr/src/tensorrt/bin/trtexec \
  --loadEngine=/opt/cuas/yolox_s_1280.fp16.engine \
  --useCudaGraph --warmUp=400 --duration=10
```

**Budget on Orin NX 16GB, YOLOX-S-class @ 1280 FP16:** ~25 ms GPU compute (~40 FPS network-only), **~20–30 FPS** ROS e2e. That is enough for a 20–30 Hz fused seeker. Quote both numbers. INT8 is not the v1 path (tiny-AP hit; TRT 10.3 + baked NMS is broken — we do not bake NMS anyway).

## 4. Run

```bash
ros2 launch cuas_bringup sil.launch.py use_vision:=true
# On Orin, override:
#   backend:=yolox_tensorrt \
#   model_path:=/opt/cuas/yolox_s_1280.fp16.engine \
#   engine_imgsz:=1280
# Official COCO export also needs:
#   letterbox_style:=topleft input_scale:=1.0
```

Without TensorRT or without an engine, `create_detector("auto")` tries **onnxruntime SIL** (`yolox_ort`) on an `.onnx`, then OpenCV DNN, then the OpenCV blob SIL. An explicit `yolox_tensorrt` / `yolox_ort` backend with a missing model is **null** (fail-closed), not a silent blob swap and not Ultralytics.

x86 SIL (this VM / CI — TensorRT is a stub here):

```bash
# After the export above:
python3 cuas/tools/sil_yolox_ort.py \
  --onnx /tmp/yolox_s_1280.onnx \
  --dummy \
  --class-layout coco --letterbox-style topleft --input-scale 1.0
```

Do **not** pass `--allow-x86-sil` and then copy the `.engine` to Orin. The portable artifact is the ONNX.

## 5. Do not

- `from ultralytics import YOLO` / `yolo export` / `yolov8n.pt` / `smoke_e2.onnx`
- Bake NMS or EfficientNMS into the ONNX
- `--int8` without a UAV calibration cache; do not start from INT8
- Ship an x86 `.engine` to Orin NX
- Merge `cuas/interceptor` to public `main`
- Expect DLA to beat GPU FP16 latency on 1280 YOLOX-S
