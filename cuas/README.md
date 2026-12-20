# NYPD C-UAS interceptor — onboard + visual seeker

> **Repo note:** `gh repo create fold-ai/cuas-interceptor --private` was denied for this agent token (`createRepository`). This stack lives on the **public** `fold-ai/drone-soft` branch `cuas/interceptor` until Zahar moves it to a private repo. Do not merge to `main`.

Remote-site interceptor companion software. **Not** urban overflight. Ground designates a UAS **before takeoff**; the air vehicle flies mid-course on an uplink track (~10 km radio), then switches to onboard seeker-referenced TPN/APN. Effector is a **black-box** `arm` / `fire` / `abort` / `inhibit` stub. No EMP/HPM internals.

Locked architecture: `docs/visual-seeker-stack.md` (Orin NX 16GB seeker, Pi/CM5 GNC-only, YOLOX Apache-2.0, OC-SORT+BYTE, χ² 3-of-5, IMF fusion, packed UDP on RF).

## Packages

| Package | Role |
| --- | --- |
| `cuas_msgs` | Message / service ICD |
| `cuas_core` | Mode machine, TPN/APN, IMF+angle EKF, χ² association, handover gates (no ROS) |
| `cuas_onboard` | Companion node + two-gate payload proxy **AND** SIL MCU inhibit (Unix socket) |
| `cuas_ground` | Designate-before-launch, HITL abort/inhibit, 20 Hz `TrackUpdate`, ASTERIX CAT 048/062 or JSON ingest, SIL UAS vs bird vs person |
| `cuas/ground_ui` | TypeScript HITL shell: seeker PIP, mode, lock quality |
| `cuas_vision` | Blob SIL detector, YOLOX ONNX + TensorRT FP16 @1280 (NMS in C++), OC-SORT+BYTE |
| `cuas_seeker` | `vision_node` on `/camera/image_raw` + mock GNC seeker + synthetic camera |
| `cuas_radio` | Packed UDP `TrackUpdate` bridge (10 km hop). Cyclone stays on LAN |
| `cuas_px4_adapter` | uXRCE-DDS adapter (`OffboardSetpoint` → `/fmu/in`) + virtual SITL mock; point-mass sink is fallback |
| `cuas_bringup` | SIL launch + `config/handover.yaml` + HITL operator panel |

## Build (ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
export CC=gcc CXX=g++              # if /usr/bin/c++ is clang without libstdc++
cd <workspace>
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
```

System deps: `libeigen3-dev`, `libopencv-dev`, `ros-jazzy-rclcpp`, `ros-jazzy-sensor-msgs`, Cyclone DDS (Jazzy default).

## Run SIL

Default: mock seeker (GNC). Vision L0: synthetic camera → `/camera/image_raw` → blob/YOLOX node.

```bash
ros2 launch cuas_bringup sil.launch.py
ros2 launch cuas_bringup sil.launch.py use_vision:=true
ros2 launch cuas_bringup sil.launch.py use_radio_bridge:=true   # DDS on LAN, packed UDP loopback (zero impairment)
ros2 launch cuas_bringup radio_sil.launch.py                   # packed UDP + delay/jitter/loss SIL (not Silvus); BURST proves COAST_UPLINK
ros2 launch cuas_bringup sil.launch.py ingest_mode:=sil_radar uas_sigma_m:=2.0 inject_bird:=true
ros2 launch cuas_bringup sil.launch.py ingest_mode:=sil_radar sil_asterix_cat:=48 inject_bird:=true
# live mast / vendor stand-in (JSON or CAT 048/062 datagrams) + optional SIL emitter:
#   sil_asterix_udp --port 45210 --cat 62 --bird
ros2 launch cuas_bringup ground.launch.py ingest_mode:=udp
ros2 launch cuas_bringup ground.launch.py                       # HITL station + radio TX (no auto-designate)
ros2 launch cuas_bringup e2e.launch.py                         # designate → uplink → midcourse → 1–3 m drone lock (not bird) → FOV recapture
ros2 launch cuas_bringup container.launch.py                   # canister stow → hatch/eject → MIDCOURSE uplink → UAS lock (bird reject) → FOV coast
ros2 launch cuas_bringup gz_l1.launch.py                        # X500 camera mule via uXRCE-DDS (virtual mock; real SITL if PX4_AUTOPILOT_DIR)
ros2 launch cuas_bringup sil.launch.py use_operator_panel:=true auto_designate:=false auto_arm:=false
# HTML panel: http://127.0.0.1:8088/   Foxglove: share/cuas_bringup/operator/foxglove_layout.json
# TypeScript shell: cuas/ground_ui on :4173 talks to ground_node HTTP :8090
ros2 launch cuas_bringup lock_proof.launch.py                   # 1×1 m UAS lock (mock)
ros2 launch cuas_bringup lock_proof.launch.py scenario:=uas_1m
ros2 launch cuas_bringup lock_proof.launch.py scenario:=uas_3m
ros2 launch cuas_bringup lock_proof.launch.py scenario:=bird
ros2 launch cuas_bringup lock_proof.launch.py scenario:=bird_size
ros2 launch cuas_bringup lock_proof.launch.py scenario:=turn_hold
ros2 launch cuas_bringup lock_proof.launch.py scenario:=fov_reacquire
ros2 launch cuas_bringup lock_proof.launch.py scenario:=uplink_coast
```

Operator UI: Foxglove `src/cuas_ground/layouts/{watch,engage}.json` and `src/cuas_bringup/operator/foxglove_layout.json`. HITL chrome: `ground_ui/` (`python3 -m http.server 4173`) or `operator_panel.py`.

MCAP: `src/cuas_bringup/config/mcap_evidence.yaml` (native chunk Zstd) for the ICD bus. Container/e2e SIL also run `record_cop_mcap.py`, which writes the COP track table + snapshot as JSON channels (`/cuas/cop/tracks`, `/cuas/cop/snapshot`) with **chunk Zstd + CRC**, then SHA-256-seals the file in a sidecar (`*.mcap.sha256`) — hash is not stored inside the bag (NIST IR 8387). `pip install mcap zstandard`. Disable with `record_mcap:=false`. Output: `mcap_dir:=/tmp/cuas_mcap` `mcap_case:=e2e|container`.

## Tests

| Case | Where |
| --- | --- |
| No arm without designation | `SilScenarios.NoFlyWithoutDesignation` |
| Mid-course on uplink | `SilScenarios.MidcourseOnUplink` |
| Dual-condition handover (acquire AND capture) | `HandoverGates.DualConditionNeedsCapture` |
| 3-of-5 / χ² / ambiguity | `cuas_core` `VisionAssoc`, `MnConfirm` |
| 10 km stays mid-course | `SilScenarios.TenKmUplinkLatencyStaysMidcourse`, `VisionPipeline.TenKmCueDoesNotLock` |
| Lost lock COAST_SEEKER → REACQUIRE → ABORT | `ModeMachine.LostLockGoesCoastSeekerThenReacquire` |
| Person inhibit fail-closed; bird no-fire | `ModeMachine.PersonClassAbortsFailClosed` |
| SIL MCU inhibit fail-closed (people/ground/abort/stale/disconnect) | `cuas_core` `McuInhibit`, `PayloadAnd`, `McuSocket` |
| payload_proxy AND MCU ENABLE (no EM internals) | `cuas_onboard` `PayloadProxyMcuTest` |
| Fusion keeps uplink range; IMF vs naive R=P | `Fusion.SeekerAnglesKeepUplinkRange`, `Fusion.ImfNotNaiveRP` |
| Terminal accel-only | `Guidance.TerminalAccelOnlyUsesFusedRange` |
| FOV recapture (strapdown yaw/pitch, target walks off-frame) | `FovRecapture` |
| Packed UDP TrackUpdate | `cuas_radio` `PackedTrack` |
| Packed UDP delay/jitter/loss SIL (not loopback) | `cuas_radio` `test_sil_udp_emu`, `cuas_bringup` `test_radio_sil` / `radio_sil.launch.py` |
| ASTERIX CAT 048/062 / JSON plots → TrackUpdate | `cuas_ground` `RadarIngest` |
| Public CAT 048/062 sample decode + generated SIL datagrams | `cuas_ground` `Asterix` |
| UDP SIL (noisy CAT 048/062 loopback, bird no-fire) | `cuas_ground` `SilUdp` |
| Late plot OOSM buffer (400 ms) vs 500 ms stale-drop | `cuas_ground` `Tracker.Oosm*` |
| SIL 1–3 m UAS vs bird tracks | `cuas_ground` `SilRadar` |
| Ground→air e2e (1–3 m drone, not bird, FOV recapture) | `cuas_vision` `E2eSil`, `cuas_bringup` `test_e2e.py` / `e2e.launch.py` |
| Container/canister launch (stow → hatch → eject → uplink) | `cuas_core` `Canister`, `cuas_bringup` `test_container.py` / `container.launch.py` |
| COP MCAP record + SHA-256 sidecar seal | `cuas_bringup` `test_cop_mcap.py`; e2e/container post-shutdown |
| Virtual mock seeker lock / far / disabled | `cuas_seeker` `MockSeekerVirtual` |
| Virtual camera + blob vision lock (not bird-only) | `cuas_seeker` `VirtualCamera` |
| Virtual PX4 sink (start pose, vel, accel-only, canister hold/eject) | `cuas_px4_adapter` `OffboardSinkVirtual` |
| Virtual canister node (ready / airborne / abort / inhibit) | `cuas_px4_adapter` `CanisterNodeVirtual` |
| PX4 uXRCE-DDS OffboardSetpoint map (terminal NaN p/v) | `cuas_px4_adapter` `OffboardMap` |
| Virtual PX4 SITL loop (`/fmu/in` ↔ OwnshipState) | `cuas_bringup` `test_uxrce_loop.py`, `test_gz_l1.py` |
| Designate-before-launch; bird/person filter | `cuas_ground` `DesignationGate` |
| HITL abort / dead-man | `cuas_ground` `Abort` |
| Synthetic handover / loss-of-lock | `cuas_vision` `VisionPipeline` |
| **Lock proof: 1×1 m / 2–3 m UAS accept** | `LockProofUasSize`, `LockProofVision`, `test_lock_proof_pixels.py` |
| **Lock proof: bird-sized / bird-class reject** | `LockProofBird`, `LockProofVision.BirdSizedAndBirdClassDoNotLock` |
| **Lock proof: turn hold ≥ 2 s** | `LockProofHold.TargetTurnLockHoldsTwoSeconds` |
| **Lock proof: FOV exit, yaw to LOS, reacquire** | `LockProofFov.YawTowardPredictedLosThenReacquire` |
| **Lock proof: uplink coast then recover** | `LockProofUplink.DropoutCoastThenRecover`, `test_lock_proof_coast.py` (ground mute), `test_radio_sil.py` (packed-UDP blackout) |
| YOLOX decode / NMS / letterbox (no Ultralytics) | `cuas_vision` `YoloxDecode` |
| YOLOX-S Apache ONNX export (no Ultralytics, no `yolov8n.pt`) | `tools/host_test/test_export_yolox_onnx.py` |
| YOLOX onnxruntime SIL (x86, TensorRT stub) | `tools/host_test/test_sil_yolox_ort.py` |
| TensorRT factory fail-closed | `cuas_vision` `TensorRtFactory` |

## Mode machine

`IDLE → DESIGNATED → MIDCOURSE ⇄ COAST_UPLINK → TERMINAL ⇄ COAST_SEEKER → REACQUIRE → ENGAGE_WINDOW → ABORT → RTB`

- `TERMINAL` only on **dual AND**: seeker acquire (3-of-5 χ², class=UAS) **and** PN capture, uplink not lost, inhibits clear. Not a range-only trigger. Not a one-frame YOLO box.
- Seeker lost: **COAST_SEEKER** (no fire) → **REACQUIRE** (global detect gated by uplink LOS) → **ABORT**. Never skip to abort on one glitch.
- Bird class: no TERMINAL / no fire; do not delete the radar track. Person class: `inhibit_people`, fail-closed.
- Range through terminal is the **fused uplink**. Monocular bbox is not range (`range_valid=false`).

## Datalink

- Companion LAN and ground LAN: **ROS 2 Jazzy + Cyclone DDS**.
- 10 km hop: **packed UDP** (`cuas_radio` `PackedTrackUpdate`), one datagram per `TrackUpdate`. **No DDS discovery over RF.**
- SIL hop is `sil_udp_emu.py` (delay 30 ms, jitter 8 ms, 1% loss, reorder) between radio TX and RX. Loopback remains zero-impairment. **Not live Silvus.**
- Predict every packet from `t_valid`. Never treat latest packet as now.
- Radio drop longer than `uplink_stale_s` (0.25 s) → **COAST_UPLINK**; restore before `t_coast_s` (2.0 s) → MIDCOURSE. Prove with `BURST` on the emu control port, not by muting ground radar.

## PX4

uXRCE-DDS (`px4_msgs`), not MAVROS. Mid-course: position+velocity+accel feedforward. Terminal: **acceleration only**, position/velocity **NaN**. Setpoints ~50 Hz. Heartbeat ~10 Hz.

SIL default is virtual: `px4_uxrce_adapter` + `px4_sitl_mock` speak the same `/fmu/in` and `/fmu/out` topics as MicroXRCEAgent. Canister/e2e/gz_l1 send `OffboardSetpoint` over that contract. Point-mass `px4_offboard_sink` remains `px4_backend:=sink`.

Real Gazebo Harmonic X500 mule (not the 10 km tailsitter), Ubuntu 24.04 + ROS 2 Jazzy:

```bash
# eProsima Micro XRCE-DDS Agent v2.4.3
MicroXRCEAgent udp4 -p 8888
# PX4 SITL (headless). SYS_AUTOSTART 4010 = gz_x500_mono_cam
HEADLESS=1 PX4_SYS_AUTOSTART=4010 PX4_SIM_MODEL=gz_x500_mono_cam \
  $PX4_AUTOPILOT_DIR/build/px4_sitl_default/bin/px4
export PX4_AUTOPILOT_DIR=/path/to/PX4-Autopilot
ros2 launch cuas_bringup gz_l1.launch.py
```

If ROS 2 uses Gazebo sim time, set `UXRCE_DDS_SYNCT 0` on the FMU. Keep timesync on for a real companion. Do not mix MAVROS ENU with `px4_msgs` NED.

Strapdown **90–120°** camera: if the designated UAS leaves FOV, recapture body-points from last `SeekerMeasurement` (LOS-rate coast) + uplink `TrackUpdate` predicted from `t_valid`. PX4 **accel + yaw** (not IBVS as the vehicle law).

## Pi vs Orin

| Computer | Role |
| --- | --- |
| **Jetson Orin NX 16GB** | Seeker: YOLOX TensorRT FP16 @1280, NMS in our C++, fusion/GNC may co-reside |
| **Raspberry Pi / CM5** | Comms + GNC only. CPU YOLO is not a terminal loop. No Hailo as the program seeker |

Detector: **YOLOX** (Apache-2.0) or original RT-DETR. **Not** Ultralytics (AGPL). **Not** Isaac ROS. x86 SIL: CPU **onnxruntime** on the exported ONNX (`yolox_ort`) when TensorRT is a stub. Last-resort SIL: OpenCV blob on `/camera/image_raw`.

## Operator panel (HITL)

HTML + Foxglove layout in `src/cuas_bringup/operator/`. Designate (`/cuas/ground/designate`), arm (`/cuas/onboard/request_arm_takeoff`), abort (`OperatorCommand.command=3`). Lock quality and bird vs drone from `/cuas/seeker/measurement`. Seeker PIP is `/cuas/seeker/image` (alias of `/camera/image_raw`). **No fire button.** Mock without ROS: `python3 src/cuas_bringup/scripts/operator_panel.py --static-only`.

## Real vs stub

**Real in this branch:** ICD, arm gate, dual-condition mode machine with COAST_SEEKER/REACQUIRE, IMF uplink + sequential angle EKF, TPN/APN, χ² 3-of-5, OC-SORT+BYTE, blob SIL detector, YOLOX Megvii letterbox + decode + **CPU NMS**, TensorRT FP16 load/infer path (when JetPack is present), packed UDP radio (latest-wins, abort/downlink datagrams) plus `sil_udp_emu.py` delay/jitter/loss/reorder SIL (not loopback), uXRCE-DDS PX4 adapter (terminal accel-only NaN p/v) + virtual SITL mock, two-gate payload AND **series-ANDed with an independent SIL MCU inhibit process** (Unix-socket virtual UART; people/ground/abort; fail-closed), synthetic `/camera/image_raw` L0, Gazebo L1 launch (`gz_x500_mono_cam` mule; real SITL when `PX4_AUTOPILOT_DIR` is set), **ground station** (designate-before-launch, 20 Hz synthetic or **UDP SIL CAT 048/062**, ASTERIX CAT-048/062 ingest, IMM-EKF + 400 ms OOSM, HITL designate/arm/abort/inhibit, drone/bird/person filter, Foxglove + `ground_ui` + operator panel).

**Stub / later:** Trained YOLOX-S **P2** weights (stock YOLOX-S P3/P4/P5 export is in-tree), **Kalibr-measured** `T_cam_imu` (SIL loads a Kalibr-shaped placeholder; this host has no camera so `kalibr_calibrate_imu_camera` cannot run — see `docs/kalibr-sil-placeholder.md`), live Gazebo Harmonic world without `PX4_AUTOPILOT_DIR`, v4l2loopback L2, live mast radar (codec is a UAP subset, not full EUROCONTROL), **live Silvus** (SIL hop is `sil_udp_emu.py`, not the radio), **hardware** inhibit MCU (SIL is the socket process), any EM payload internals (never in-tree).

YOLOX-S Apache ONNX export: `tools/export_yolox_onnx.py` (no Ultralytics, no `yolov8n.pt`). x86 SIL infer: `tools/sil_yolox_ort.py`. Orin NX engine: `docs/tensorrt-yolox.md` and `tools/build_tensorrt_engine.py --from-export`.
