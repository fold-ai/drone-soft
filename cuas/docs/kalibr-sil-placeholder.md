# Kalibr `T_cam_imu` — SIL placeholder

SIL loads a **Kalibr-shaped** camchain (`cam0.T_cam_imu`, `timeshift_cam_imu`, pinhole `intrinsics`) so the cue gate uses the same YAML Kalibr would emit.

**This file is not a calibration.** This host has **no camera**, no Aprilgrid, and no IMU bag. `kalibr_calibrate_imu_camera` cannot be run here. The YAML is a documented FRD→optical frame plus CAD lever-arm, flagged `cuas_sil.measured: false`.

| Item | Path |
| --- | --- |
| SIL camchain | `src/cuas_core/config/camchain-imucam-sil.yaml` |
| Loader | `cuas_core` `load_kalibr_camchain` |
| Cue gate | `rss_cue_gate` — 3σ RSS of radar + yaw + extrinsics residual, not a hardcoded 128 px crop |

When a bench bag exists, drop Kalibr’s `camchain-imucam-<bag>.yaml` in place of the SIL file (same keys). Keep `cuas_sil` only until a measured chain is signed. Procedure: [ethz-asl/kalibr camera–IMU](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration), [YAML formats](https://github.com/ethz-asl/kalibr/wiki/Yaml-formats).

`timeshift_cam_imu` is 0.0 in SIL (`t_imu = t_cam + shift`). Real hardware needs `CAM_CAP` / exposure stamps; do not invent a shift without a bag.
