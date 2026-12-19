# Tools

| Script | Role |
| --- | --- |
| `build_yolox_engine.py` | ONNX → TensorRT FP16 on the **target Orin**. No Ultralytics. NMS stays in C++. |

Host unit tests for YOLOX decode (no ROS, no TensorRT):

```bash
sudo apt-get install -y cmake g++ libgtest-dev
cmake -S tools/host_test -B /tmp/cuas-host-test
cmake --build /tmp/cuas-host-test
/tmp/cuas-host-test/test_yolox_decode
```
