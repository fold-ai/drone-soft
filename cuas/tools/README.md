# Tools

| Script | Role |
| --- | --- |
| `export_yolox_onnx.py` | Megvii **YOLOX-S Apache-2.0** → static 1280 ONNX. No Ultralytics. No `yolov8n.pt`. Writes a sidecar JSON for the engine builder. |
| `sil_yolox_ort.py` | **x86 SIL**: CPU onnxruntime infer on that ONNX when TensorRT is a stub. Decode + NMS in-process. |
| `yolox_decode.py` | Python port of `cuas_vision` letterbox / decode / NMS (tests + SIL). |
| `build_tensorrt_engine.py` | ONNX → TensorRT FP16 on the **target Orin NX**. `--from-export` reads that sidecar. NMS stays in C++. |
| `build_yolox_engine.py` | Alias of `build_tensorrt_engine.py` (same flags). |

Kalibr-shaped SIL `T_cam_imu` (not a measured bag; no camera on this host): `src/cuas_core/config/camchain-imucam-sil.yaml`. Loader tests: `test_kalibr_camchain` (C++) and `tools/host_test/test_kalibr_camchain.py`.

Refuse-path tests (no torch / no TensorRT / no `yolov8n.pt`):

```bash
python3 tools/host_test/test_export_yolox_onnx.py
python3 tools/host_test/test_sil_yolox_ort.py
python3 tools/test_build_tensorrt_engine_refuse.py
python3 tools/host_test/test_build_yolox_engine.py
```

x86 SIL (onnxruntime), after a Megvii export:

```bash
python3 tools/sil_yolox_ort.py --onnx /tmp/yolox_s_1280.onnx --dummy
```

Host tests also cover ground radar ingest (ASTERIX CAT 048/062, JSON plots, SIL 1–3 m UAS vs bird) via `test_radar_ingest`.

Host unit tests for YOLOX decode (no ROS, no TensorRT):

```bash
sudo apt-get install -y cmake g++ libgtest-dev
cmake -S tools/host_test -B /tmp/cuas-host-test
cmake --build /tmp/cuas-host-test
/tmp/cuas-host-test/test_yolox_decode
```
