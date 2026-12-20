# Visual seeker stack — NYPD remote-site C-UAS interceptor

**For:** Zahar Bernyk, lead autonomy / fusion / GNC.  
**Mission:** radar-cued interceptor for **unpopulated out-of-town NYPD plots**. Mid-course ~10 km on a licensed uplink; terminal on onboard vision. Net/inert first. No people targeting. No in-house EMP/HPM.  
**Companion split:** NVIDIA Jetson **Orin NX 16GB** runs the seeker (and may host fusion/GNC). Raspberry Pi / CM5 is **GNC and comms only** — not a seeker.  
**This document** picks one stack, maps radar→seeker handover onto **our ICD**, and says what to build in the next two weeks. It is not legal advice and not a weapon recipe.

---

## 1. Recommended stack (pick this)

| Layer | Pick | Why |
| --- | --- | --- |
| **Airframe** | Group 1 **electric tailsitter** (2–3 kg class, dash ≥ ~50 m/s). **Holybro X500 is SIL mule only.** | 10 km radius + dash vs DJI FPV-class kinematics. A mapping quadplane is slow. A pure X500 cannot close 10 km + RTB. See [Holybro X500 V2](https://holybro.com/products/x500-v2-kits), [PX4 tailsitter](https://docs.px4.io/main/en/frames_vtol/tailsitter). |
| **Seeker computer** | **Jetson Orin NX 16GB**, JetPack 7.2.x, 15/25 W `nvpmodel`, `jetson_clocks`, no MAXN. UAV carrier with CSI/GMSL. | Dual DLA + 16 GB for EO engine + ROS 2 + fusion. Nano lacks DLA; AGX is too heavy. [Jetson Orin](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/). |
| **GNC-only companion** | **Raspberry Pi CM5** (lab: Pi 5). No Hailo as the program seeker. | Comms, MAVLink/XRCE, PN, geofence, MCAP. CPU YOLO is not a terminal loop. |
| **Seeker camera (MVP)** | **Strapdown global-shutter RGB, 90–120° HFOV.** Optional strapdown LWIR later on a second CSI. | Body-pointing keeps the target in FOV after radar cue. Telephoto / gimbal zoom is **Phase 2 FOR**, not GNC v1. |
| **Middleware** | **ROS 2 Jazzy + Cyclone DDS** on ground LAN and companion. Hot path **C++20**. | Matches the onboard MVP. Do not dual-track Humble. |
| **FMU** | **PX4** inner loop. Companion talks **uXRCE-DDS** (`px4_msgs`), not MAVROS, on a dedicated cable/Ethernet. MAVLink stays for QGC. | Terminal injects **acceleration only** (`TrajectorySetpoint.acceleration`, position/velocity `NaN`). [Offboard](https://docs.px4.io/main/en/flight_modes/offboard), [uXRCE-DDS](https://docs.px4.io/main/en/middleware/uxrce_dds). |
| **Detector** | **YOLOX-S (P2 head) or original RT-DETR** ([Megvii YOLOX](https://github.com/Megvii-BaseDetection/YOLOX), [lyuwenyu/RT-DETR](https://github.com/lyuwenyu/RT-DETR)), **Apache-2.0**. Train on DUT + MAV-VID + Halmstad (ops-safe). TensorRT **FP16, imgsz=1280**, **NMS outside the engine**. | Ultralytics YOLO11/YOLO26 are **AGPL-3.0**. Tiny UAS need 1280, not 640. INT8 hurts tiny-AP. |
| **Tracker** | **OC-SORT** + **ByteTrack low-score second pass**. Association cost = DIoU + center L2. CMC from **INS**, not optical-flow GMC. | StrongSORT Re-ID is noise on 8 px blobs and steals GPU. CSRT/KCF are not the engage track. [OC-SORT](https://github.com/noahcao/OC_SORT), [ByteTrack](https://github.com/FoundationVision/ByteTrack) (MIT). |
| **Association** | Image-plane **χ² / Mahalanobis**, GNN, **3-of-5 confirm** before TERMINAL. Fusion **ignores mismatched `track_id`.** | Camera measures angle. Cartesian 3-D gating is the wrong metric. |
| **Guidance** | **True PN / APN** on **inertial LOS rate**. **Offset-ZEM** for net/effector miss envelope. IBVS only for keep-in-FOV, never as the vehicle law. | Success is CPA inside `[R_min, R_eff]`, not a kinetic hit. |
| **Onboard fusion** | **Hybrid centralized EKF:** seeker sequential updates; uplink as **IMF / equivalent measurement**. **Do not copy ground IMM onto the air vehicle.** Covariance intersection is fallback only. | Consecutive `TrackUpdate` packets are correlated. Naive `R = P` every 50 ms overcounts. |
| **Ground tracker** | Ingest stub now: ASTERIX CAT 048/062 or JSON plots → `TrackUpdate`. SIL injects **1–3 m UAS** vs **bird** tracks. First-party **IMM-EKF CV/CA/CT** on those plots comes later. | IMM is for target motion on the ground, not sensor switching on the air. |
| **Datalink** | Licensed **2×2 MIMO MANET** (Silvus StreamCaster-class), **star / P2P from a tall mast**. **Packed UDP** for `TrackUpdate` on RF. **ROS 2 only on LAN.** **No DDS discovery over the radio.** | 20 Hz 6-state+cov is cheap (~50–90 kbit/s). Video is the pipe. |
| **Time** | Ground: GNSS PTP grandmaster. Air: **GNSS PPS**. Every packet: `t_valid` (GPS-epoch ns). Predict-to-now. Never “latest packet as now.” | Light delay at 10 km is ~33 µs; 50–200 ms is radio/stack. |
| **SIL** | Gazebo Harmonic + PX4 SITL (`gz_x500_mono_cam` mule) + MCAP replay. Custom 6-DoF for Monte Carlo Pk. | Isaac Sim later if GZ pixels fail on real sky/tree. |
| **Record** | **MCAP** native chunk Zstd + CRC. Compressed camera + boxes, not raw 4K. | Evidence and HIL playback are the same files. |
| **Effector** | **Net / inert first.** Vendor black-box EM only behind `arm/fire/inhibit/abort` and a legal gate. Independent **inhibit board** for live payloads. | Empty land does not legalize HPM or jamming. |
| **HITL** | Human latch for every `arm`/`fire` in v1. Person-class detections raise `inhibit_people`. Bird class = **no-fire**, not track-delete. | Rural trespassers and Atlantic Flyway birds are expected. |

**Isaac ROS is not on the seeker hot path** — not as detector, not as MOT, **not even as the camera node**. Vanilla ROS 2 Jazzy + V4L2/Argus + TensorRT C++. NITROS is deprecated and fights Cyclone DDS.

**Licenses to ship:** YOLOX / original RT-DETR **Apache-2.0**, ByteTrack / OC-SORT **MIT**, SAHI **MIT** (mast only), PX4 **BSD-3**, Eigen/Ceres **BSD**. Do not link Ultralytics AGPL, ViSP GPL, or ISB-NMPC GPL into the aircraft image. Buy Ultralytics Enterprise only if someone later forces YOLO11; v1 does not.

---

## 2. Radar → seeker handover (our ICD)

Public interceptors (Fortem DroneHunter, Origin BLAZE, Harmattan GOBI, Anduril Anvil, Coyote analog) all split **ground search + ROE** from **air terminal seeker**. Copy that. Do **not** expect EO lock at 10 km on a Group 1 quad. **10 km is flyout / radar envelope. EO lock is the last ~0.2–2 km** (often hundreds of metres on a 90–120° strapdown). Sources: [Fortem F700](https://fortemtech.com/products/dronehunter-f700/), [BLAZE](https://www.edrmagazine.eu/dsei-2025-origin-robotics-counter-uas-interceptor-blaze), [GOBI](https://counteruasworld.com/product/gobi), [Echodyne EchoShield](https://www.echodyne.com/radar-systems/echoshield).

### 2.1 Messages we already have

Onboard MVP (`cuas_msgs`): frames `0=NED`, `1=ECEF`, `2=ENU`. Modes `0 IDLE … 7 RTB`.

| Message | When | What handover uses |
| --- | --- | --- |
| **`TargetDesignation`** | Pre-launch, latched | `track_id`, `designated_at`, `frame`, `last_state`, `covariance[36]`, `classification`, `engage_authorized`, `designation_seq` |
| **`TrackUpdate`** | 20 Hz in flight | `track_id`, `seq`, `t_valid`, `t_sent`, `t_receive`, `uplink_latency_ns`, `time_sync_quality`, `frame`, `state` (p,v,a), `covariance[36]`, `quality` (Confirmed/Coasting/Lost), `classification`, `snr_db`, `age_since_plot_s`, `engage_authorized` |
| **`SeekerMeasurement`** | 30–60 Hz | `az_rad`, `el_rad`, `los_rate_*`, optional `range_m` + `range_valid`, `associated_track_id`, `locked`, `quality`, **image `t_valid` (exposure, not publish time)** |
| **`FusedTrack`** | 50–100 Hz | State + P + which sources updated. Range channel stays **radar/uplink**. |
| **`MissionMode`** | 50 Hz | Mode machine output. |
| **`OwnshipState`** | 50–200 Hz | Full **quaternion**, not yaw-only. Association and LOS reconstruction need it. |
| **`SafetyInhibits` / `OperatorCommand` / `EffectorCommand`** | event + watchdog | HITL, people/ground, arm/fire/abort. |

**Rules that are not optional**

1. Predict every `TrackUpdate` from `t_valid` to image time / `t_now`. Never guide on “latest packet as now.”
2. `associated_track_id` must equal `TargetDesignation.track_id`. Fusion **drops** mismatches.
3. `locked` means **confirmed association**, not “YOLO box appeared.”
4. `range_m` is valid only if LRF/stereo/RF actually measured it. Monocular bbox size is **not** range. If `range_valid` is false, fusion is **angle-only**; `range_to_target` on the payload ICD is the **fused uplink range**.
5. Keep the **uplink prior through terminal**. AIM-120-style “dismiss datalink after lock” is wrong for birds and trees.

### 2.2 Dual-condition handover (not a range trigger)

Missile literature (Palumbo, Buss, Pue) is a **dual AND**: (1) seeker can **acquire** (target in FOV, SNR, cue gate), and (2) interceptor is in the **PN capture region** (heading error, closing, remaining divert). Fail either → stay on the uplink.

```
handover_ok =
  seeker_acq          // SNR, pixels, NIS, M/N, inner FOV, class
  AND capture_ok      // heading error, N', closing V_c
  AND uplink_not_lost
  AND class_uas
  AND inhibit_clear
```

Do **not** switch on range-to-PIP alone.

### 2.3 Mode machine (including COAST → REACQUIRE → ABORT)

```
IDLE → LAUNCH → MIDCOURSE ⇄ COAST_UPLINK
                    ↓
                 ACQUIRE → LOCK_CONFIRM → TERMINAL
                    │                         ⇄ COAST_SEEKER → REACQUIRE
                    │                         ↓
                    │                    ENGAGE_WINDOW → FIRE | ABORT
                    ↓                         ↓
                  ABORT  ←←←←←←←←←←←←←←←←←  RTB
```

| Mode | Guidance source | Seeker | Fire? |
| --- | --- | --- | --- |
| **MIDCOURSE** | TPN/APN on fused **uplink** (predict-to-now) | Slave / body-point at predicted LOS. Detector runs in a **3σ RSS cue gate**, not full-frame. | No |
| **COAST_UPLINK** | Last predicted intercept, ≤ **1.0 s** guide / **2.0 s** abort | Still search if 3σ in FOV | **No** |
| **ACQUIRE** | Still uplink | Search in cue ellipse; M/N | No |
| **LOCK_CONFIRM** | Uplink | **3-of-5** gated hits, unambiguous, class=UAS | No |
| **TERMINAL** | Seeker-referenced TPN/APN on **inertial LOS rate**; uplink is **prior + range** | Confirmed lock | No until ENGAGE_WINDOW |
| **COAST_SEEKER** | Fused predict (last LOS rate + uplink if valid) | Drop/down-weight measurements | **No** |
| **REACQUIRE** | Uplink predict | Pause local tracker; **global** detect around predicted LOS; gate vs uplink P + class | **No** |
| **ENGAGE_WINDOW** | Offset-ZEM / virtual aimpoint | Lock held | Only if HITL + all inhibits + miss in envelope |
| **ABORT** | Hold / RTL | Safe | **No** |

**COAST → REACQUIRE → ABORT ladder** (Anti-UAV pattern: local track → Kalman coast → global re-detect → empty box):

- **Coast first** (short, reversible): sun bloom, 1–N missed frames, vibration blur, thermal crossover.
- **Re-acquire** if coast exceeds `T_coast_seeker_hold` (~0.4 s): global detector, χ² vs uplink, bird/person reject.
- **Abort** if re-acquire times out, class stays bird/unknown, both seeker and uplink are dead, geofence/people inhibit, or remaining energy cannot close.

Never skip to abort on one glitch. Never stay in coast until the miss budget is already blown. **No speculative fire while coasting.**

### 2.4 Association (image plane)

Each camera frame \(t_k\):

1. Predict designated `TrackUpdate` to \(t_k\) (`cv_predict` from `t_valid`).
2. Project LOS through **Kalibr** `T_cam_imu` + INS quaternion. Size the **pixel gate from 3σ RSS of radar angle + yaw/attitude + extrinsics**, not a hardcoded crop.
3. Run detector in that window (full-frame only if cue is off-image).
4. χ² NIS on (az, el): default **γ = 9.21** (2-DOF 99%). Ambiguous if second-best \(d^2\) within 1.5× of best → **no lock**.
5. **3 hits in 5 frames** → `locked=true`, `associated_track_id` = designation.
6. Person class → `inhibit_people`. Bird class → **block TERMINAL / FIRE**; do **not** delete the radar track.

### 2.5 Range through terminal

A monocular seeker is a **bearing / LOS-rate instrument**. Scale is not observable on a collision course (Nardone & Aidala 1981; PN drives \(\dot\lambda\to 0\)).

| Channel | Owner |
| --- | --- |
| Range \(R\), \(\dot R\), `range_to_target`, \(t_{go}\) for APN/fire | **Uplink radar**, kept through TERMINAL (IMF, then coast \(R\) with \(\dot R\)) |
| Angles, \(\omega_\text{LOS}\) | Seeker |
| Apparent size \(w_{px}\) | Soft residual **only** when \(w_{px}\gtrsim 15\) **and** χ²-gated against uplink range. Fail → drop, do not overwrite \(R\). |

**Monocular-only range = lost-lock on the range channel.** Inhibit fire if range is seeker-only, uplink age > `T_coast`, or extent disagrees with radar.

### 2.6 v1 numeric gates (SIL starting points)

Copy into `cuas_bringup` YAML. Retune in SIL; these are not certified. From handover-lock research (§10) plus the 3-of-5 association lock.

```yaml
handover:
  radar_snr_db_handover: 10
  radar_snr_db_fire: 13
  radar_snr_db_coast_ok: 8
  seeker_snr_detect: 6.0              # LINEAR
  seeker_snr_lock: 8.0
  seeker_snr_terminal: 10.0
  seeker_snr_hold: 8.0
  seeker_snr_breaklock: 5.0
  age_plot_max_handover_s: 0.50
  age_plot_max_fire_s: 0.35
  age_uplink_packet_s: 0.15
  track_confirm_m: 3                  # ground plots
  track_confirm_n: 5
  seeker_confirm_m: 3                 # association lock (program pick)
  seeker_confirm_n: 5
  nis_azel_lock: 9.21                 # chi2 2-dof 99%
  nis_azel_hold: 13.82
  nis_azel_break: 16.3
  nis_consec_fail: 3
  nis_consec_pass_lock: 3
  gate_angle_max_rad: 0.0087          # 0.5 deg cap; also 3σ RSS of radar+yaw+extrinsics
  t_coast_uplink_guide_s: 1.0
  t_coast_uplink_abort_s: 2.0
  t_coast_seeker_hold_s: 0.40
  t_coast_seeker_fallback_s: 0.80
  t_acq_window_s: 2.0
  t_reacquire_s: 2.0
  no_fire_if_coasting: true
  r_seeker_max_m: 800                 # measure on THIS camera; wide FOV will be shorter
  r_seeker_lock_m: 400
  r_seeker_min_m: 25
  fov_contain_k_sigma: 3.0
  fov_contain_margin: 0.65
  boresight_lock_frac: 0.35
  he_max_rad: 0.15
  n_pn: 3.0
  closing_mps_min: 2.0
  px_min_detect: 3
  px_min_lock: 6
  px_min_terminal: 8
  sat_pix_frac_inhibit: 0.15
  blob_max_in_cue_gate: 1
  class_uas_min: 0.70
  class_bird_max: 0.30
  class_unknown_block_fire: true
  person_class_inhibit: true
  pipeline_lead_s: 0.08
```

SIL retune order: (1) FOV 3σ vs mid-course miss, (2) `R_SEEKER_*` from real pixels-on-target, (3) NIS on recorded rural radar+video, (4) bird ROC, (5) coast timers.

---

## 3. What to build now vs later

| Now (v1 / next sprints) | Later (do not start) |
| --- | --- |
| ICD + mode machine + CV predict-from-`t_valid` (exists); ground ingest stub (ASTERIX/JSON → TrackUpdate) | Ground **IMM-EKF** on live ASTERIX plots (Phase 1 tracker) |
| Strapdown GS RGB 90–120°, Kalibr cam–IMU, 3σ RSS cue gate | Gimbal + zoom telephoto FOR; 100 mm lock-beyond-few-hundred-metres |
| YOLOX (or original RT-DETR) TensorRT FP16 @1280, NMS in our C++ | Ultralytics YOLO11/26; INT8 acquire model; DetectNet/PeopleNet as seeker |
| OC-SORT + BYTE second pass | StrongSORT / DeepSORT Re-ID; CSRT as engage track |
| Image-plane χ² + 3-of-5 + mismatched-id drop | MHT, PHD, learned association, JPDA onboard (JPDA is a **ground** flock upgrade) |
| Hybrid EKF + IMF uplink; seeker angle-only | Copy CV/CA/CT IMM onto the interceptor; CI at 100 Hz |
| TPN/APN + offset-ZEM + fire-window + break-collision | OGL, AOPN weave, 6-DoF IBVS as vehicle law |
| PX4 uXRCE-DDS, terminal **accel-only** | Attitude/rate Offboard from vision; PX4 Follow-Me / Precision Land as intercept |
| Packed UDP `TrackUpdate` on Silvus-class star; Cyclone on LAN | DDS discovery over RF; 4.9 GHz public-safety airborne C2; ISM 2.4 as intercept link |
| Gazebo Harmonic SIL + MCAP replay + v4l2loopback HIL | Isaac Sim / Isaac ROS on the seeker; optical collimator lab |
| Dual EO+LWIR **decision** path when IR hardware exists; Person → inhibit | Night lock beyond ~1.5 km (cooled MWIR) |
| HITL arm/fire; software AND **plus SIL MCU socket ENABLE** for inert | Hardware MCU inhibit board (required before **live** net) |
| Net / inert miss scoring | Vendor EM LRU — **Gate 4b only**, listed tech + NCUTC + Ops Plan + FCC |
| Vanilla ROS 2 camera node | Isaac ROS Argus/SIPL camera node |

**Explicit nos:** Isaac ROS on the seeker; Ultralytics in the ship binary; IMM on the air vehicle; IBVS as PN replacement; people as a track class; homemade RF disable.

---

## 4. Conflicts (two briefings disagreed — pick and why)

| Topic | Disagreement | **Pick** | Why |
| --- | --- | --- | --- |
| **Detector** | `02`/`23` used Ultralytics YOLO11/26 + TensorRT as the deploy example. `04`/`17` forbid AGPL on a closed municipal stack. | **YOLOX or original RT-DETR (Apache-2.0). TensorRT FP16 @1280, NMS outside engine.** | Weights you train are yours; Ultralytics **code** is AGPL unless Enterprise. `23` remains a *TensorRT cookbook*, not a license pick. |
| **Tracker** | `03`/`04` allowed CSRT as Pi terminal hold. `01` named KCF/CSRT. `24` says OC-SORT + BYTE. | **OC-SORT + ByteTrack low-score pass. Not StrongSORT. Not CSRT as engage track.** | CSRT has no birth/death/designation among two blobs. StrongSORT Re-ID is garbage on 8 px and burns GPU. BYTE recovery is still the occlusion trick. |
| **Computer** | `02` Orin NX 16GB. `03` Pi+Hailo as cheap seeker. User: Orin seeker / Pi GNC. | **Orin NX 16GB seeker. Pi/CM5 = GNC/comms only.** | 1280 detect + fusion + ROS on one Pi fails (Rey et al.). Hailo does not fix pixels-on-target. |
| **Isaac ROS** | `02` allowed Isaac Argus as camera node. `15` says stay vanilla, even for camera. | **No Isaac ROS on the seeker hot path.** | Distro lock (Humble vs Jazzy vs Lyrical), NITROS deleted in 5.x, Cyclone vs GPU buffers, PeopleNet/COCO graphs. |
| **Camera FOV** | `10` pushed 100 mm tele / 4–8° NFOV for km-class pixels. `22` pushed **90–120° GS strapdown** so body-pointing holds FOV. | **MVP = strapdown wide GS 90–120°.** Tele/gimbal is Phase 2 if SIL shows we need lock beyond a few hundred metres. | Radar owns 10 km. Wide FOV is the FOV-barrier for a tilting tailsitter/quad. A 2.3° tele without a gimbal loses the target on the first PN bank. |
| **Association M/N** | `05` 3-of-5. `11` 5-of-8. | **3-of-5 before TERMINAL.** | User lock. 5/8 is optional at ≥50 fps; do not wait 200 ms if 3-of-5 is clean. |
| **χ² γ** | `01` 5.99 (95%). `05`/`11` 9.21 (99%). | **9.21** with a **0.5° angle cap** and 3σ RSS gate. | Rural birds sit near the cue. A fat 95% gate false-locks. |
| **Guidance** | Hobby PX4 demos and some OS pursuit repos use IBVS / pixel PID as the vehicle law. `06` is TPN. | **TPN/APN from inertial LOS rate. Offset-ZEM for miss. IBVS = gimbal/keep-in-FOV only.** | Nulling pixel error is pursuit, not lead. Crossing UAS needs PN. |
| **Fusion** | Plan stub named IMM-EKF onboard. `30` forbids copying ground IMM to air. | **Hybrid centralized EKF, seeker sequential, uplink IMF.** | IMM is motion models on **ground plots**. Air problem is correlated track + angles. |
| **PX4 link** | Plan originally said MAVLink 2 companion↔FMU. `09` says uXRCE-DDS. | **uXRCE-DDS; terminal accel-only.** | Current PX4 ROS 2 path; lower jitter; PN is acceleration. |
| **Airframe** | X500 is the Gazebo camera model. `21` says it cannot do 10 km. | **Tailsitter class for 10 km + dash. X500 = SIL mule only.** | Energy and dash vs Avata/DJI FPV. |
| **Range from vision** | Visual-servo papers treat bbox size as \(Z\). `13` says no. | **Radar range through terminal.** | Collision-course BOT is unobservable. Class error scales range by 60%–4×. |

---

## 5. Datalink (10 km C2 + track)

| Decision | Pick |
| --- | --- |
| Radio | Licensed **MIMO MANET OEM** (Silvus StreamCaster LITE 5200-class in air + 4200/4400 or PRISM sector on mast). Alternates: Persistent WR-5200 / MPU5, Doodle Labs Helix. |
| Topology | **Star / P2P from a tall mast** as the guidance path. Mesh enabled as a **relay option** (far-fence mast), not the default hop. |
| RF protocol | **Packed protobuf/CDR over UDP**, one datagram per `TrackUpdate`, no IP fragmentation. |
| LAN protocol | ROS 2 + Cyclone. **Do not run DDS discovery over the radio.** |
| Load | 20 Hz 6-state + full 6×6 cov is **~50–90 kbit/s**. Video is what fills the pipe — QoS-isolate it or use a second radio. |
| Time | GNSS PPS on air. PTP on ground LAN. **Do not run PTP over RF.** |
| Band law | Do **not** use **4.9 GHz public safety** for airborne C2 ([47 CFR 90.1205(c)](https://www.ecfr.gov/current/title-47/section-90.1205)). Do not use ISM 2.4/5.8 as intercept C2. Do not use CBRS airborne. Ops legal home is licensed experimental/STA on the test range; Part 88 CNPC if/when certified radios exist. |

Mast height and Fresnel clearance beat watts. Budget **20–40 ms** radio one-way. Coast 1–2 s on burst loss. Latest-wins + predict; **no TCP/DDS RELIABLE** on the track.

---

## 6. Camera–IMU calibration (cue gate)

Use **[Kalibr](https://github.com/ethz-asl/kalibr)** `kalibr_calibrate_imu_camera` on the **same IMU EKF2 uses**. ROS `camera_calibration` is intrinsics only. iKalibr is a targetless check for a future telephoto, not the MVP source.

Project `TrackUpdate` NED → body → IMU → camera → pixels at **exposure time**. Size the image ROI from **3σ RSS of radar pointing + yaw/attitude + residual extrinsics**, not a hardcoded 128 px crop. At even a few hundred metres, rotation error dominates lever-arm; a 0.3° boresight miss throws a tiny blob out of a tight gate.

Delay-match gyro vs CV (Hong & Ryoo parasitic loop). Do not feed consumer EIS-warped pixels into PN.

---

## 7. Rural site is not “easier radar”

Rural clutter is **birds and canopy**, not glass canyons. Wind-blown foliage Doppler overlaps hover. X/Ku does **not** see Group 1 through woods — mast above canopy, no chase into radar shadow. Birds dominate false tracks; kinematics overlap drones. **Bird class = no-fire / no TERMINAL, not track-delete** (the radar track may still be a drone with a bird in the FOV). Dual **EO + LWIR**: RGB fails at dusk/glare; LWIR fails on thermal crossover and birds. Uplink prior when contrast collapses. Site-tune IMM on **rural recordings**, not Manhattan RF. See IEC-style C-UAS clutter notes and [Sandia C-UAS imager eval](https://www.osti.gov/servlets/purl/1342469).

---

## 8. Law and policy (not legal advice)

Empty land does **not** waive FAA, FCC, or aircraft-protection law. The interceptor and the target are aircraft in the NAS.

- **Detect/track** with radar/EO/acoustics is the NYPD-shaped first product. Cameras/radar that intercept no communications are generally not § 124n list-limited (still FAA/FCC).
- **Net/capture is still “mitigation.”** It can implicate 18 U.S.C. § 32 / 49 U.S.C. § 46502 unless done inside **6 U.S.C. § 124n**.
- **SAFER SKIES** (Pub. L. 119-60, Dec 2025) added a **conditional SLTT path** at § 124n(a)(2). It is gated: **FBI NCUTC** mitigation schoolhouse, **Authorized Technologies / Systems Lists**, **Operations Plan**, FAA coordination, **FCC authorization** (the Act did **not** waive 47 U.S.C. §§ 301, 302a, 333). IFR: 91 Fed. Reg. 41,466 (July 6, 2026).
- NYPD **public posture is detection-first** (POST Act policy); mitigation statements describe **federal-trained** electronic countermeasures for major events — not a homemade interceptor EM.
- Homemade or unlisted HPM/jamming is out. Vendor EM, if ever, is a listed black box behind the same ICD and inhibit board.

Counsel must verify current statute, IFR, FCC authorizations, and the lists before acquisition or sortie. 2020 interagency advisory: [FAA/DOJ/FCC/DHS](https://www.faa.gov/sites/faa.gov/files/2020-08/UAS_Detection_Mitigation_Advisory.pdf) (criminal overlay still applies; “federal-only mitigation” is partly superseded by SAFER SKIES).

---

## 9. PX4 mapping (companion must not fight the inner loop)

| Mode | `OffboardControlMode` | `TrajectorySetpoint` |
| --- | --- | --- |
| MIDCOURSE / COAST_UPLINK | `position=true` | position + velocity + **accel feedforward** (PN) |
| TERMINAL / ENGAGE_WINDOW | `acceleration=true` | **accel = saturated PN/APN in NED**; position and velocity **NaN** |
| ABORT / RTB | stop setpoints | PX4 Hold / RTL via executor |

Heartbeat ~10 Hz, setpoints ~50 Hz, decoupled. Collision Prevention **off** during intercept (`CP_DIST < 0`). Geofence stays on. Adapter watchdog: XRCE keep-alive is not proof GNC is alive. [Controller diagrams](https://docs.px4.io/main/en/flight_stack/controller_diagrams).

---

## 10. Next two weeks (software)

Work against the existing `cuas_*` ICD. No effector internals. No live chase.

**Week 1**

1. Freeze this stack in `cuas_bringup` YAML (gates in §2.6, FOV 90–120°, `person_class_inhibit`, `no_fire_if_coasting`).
2. **Associator** in `cuas_seeker` / `cuas_core`: project uplink→pixels with Kalibr-shaped SIL `T_cam_imu` (`src/cuas_core/config/camchain-imucam-sil.yaml`; not a measured bag — no camera on this host); 3σ RSS cue gate; χ²; 3-of-5; publish `SeekerMeasurement` with `associated_track_id`; fusion **ignores** id mismatch. Fixture: two truths, designated id must not switch.
3. Mode machine: wire **COAST_SEEKER** and **REACQUIRE** (today SIL jumps MIDCOURSE→TERMINAL on one mock lock). Dual-condition `handover_ok`.
4. Fusion stub → **single EKF** with `update_seeker` (angles) + `update_uplink_imf`. Unit test: naive `R=P` at 20 Hz is overconfident; IMF is not. **Do not** instantiate CV/CA/CT mixing onboard.
5. PX4 adapter contract: uXRCE-DDS, terminal **accel-only NaN** fields (even if still talking to SITL).
6. Packed `TrackUpdate` UDP schema (same fields as ROS msg). Document: DDS stays on LAN.

**Week 2**

7. **L0 SIL:** `ros2 bag play` / Anti-UAV or DUT clips → `cuas_seeker` → lock / false-lock / time-to-handover vs labeled boxes. Log NIS.
8. **L1 SIL:** PX4 SITL + Gazebo Harmonic, `gz_x500_mono_cam` **mule** + second X500 as target. Score FOV containment vs mid-course miss. This is **not** the 10 km airframe.
9. **L2:** `v4l2loopback` + `usb_cam` so the flight driver path is exercised.
10. Detector path: `cuas/tools/export_yolox_onnx.py` (Megvii YOLOX-S Apache, no Ultralytics, no `yolov8n.pt`) → x86 SIL `cuas/tools/sil_yolox_ort.py` (onnxruntime; TensorRT is a stub off-Orin) → `cuas/tools/build_tensorrt_engine.py --from-export` **on the Orin NX that flies**. Never ship an x86 `.engine` to Jetson. NMS in our node. Train seed: DUT + MAV-VID + Halmstad `drone|bird`. **No Ultralytics import in `cuas_seeker`.** See `docs/tensorrt-yolox.md`.
11. OC-SORT + BYTE on detections; `Q_lock` into `SeekerMeasurement.quality`.
12. Kalibr procedure write-up + one lab bag on the mule camera/IMU; replace hardcoded crop with **3σ RSS gate**.
13. Guidance tests already in `cuas_core`: collision triangle → TPN≈0; offset-ZEM CPA vs envelope; opening geometry → no fire. Add fire-window **no-coast** assert.
14. MCAP record of `/cuas/*` + compressed images + annotations; hash outside the file.

**Exit:** mock one-frame lock is gone; handover is gated; range stays on the uplink; SIL produces a miss-vs-FOV curve that justifies (or later kills) wide strapdown vs Phase-2 tele/gimbal.

---

## 11. Citations

**ICD / plan / products**

- Program plan: `plans/nypd-c-uas-interceptor.plan.md`
- Onboard MVP ICD: `internal/onboard-mvp.md`
- [Fortem DroneHunter F700](https://fortemtech.com/products/dronehunter-f700/)
- [Origin BLAZE (EDR)](https://www.edrmagazine.eu/dsei-2025-origin-robotics-counter-uas-interceptor-blaze)
- [Harmattan GOBI](https://counteruasworld.com/product/gobi)
- [Echodyne EchoShield](https://www.echodyne.com/radar-systems/echoshield)
- [SAPIENT](https://www.gov.uk/guidance/sapient-autonomous-sensor-system)

**Vision / MOT / deploy**

- [YOLOX (Apache-2.0)](https://github.com/Megvii-BaseDetection/YOLOX)
- [RT-DETR original (Apache-2.0)](https://github.com/lyuwenyu/RT-DETR)
- [ByteTrack](https://arxiv.org/abs/2110.06864) · [code](https://github.com/FoundationVision/ByteTrack)
- [OC-SORT](https://github.com/noahcao/OC_SORT) (Cao et al., CVPR 2023)
- [Ultralytics license (AGPL / Enterprise)](https://github.com/ultralytics/ultralytics)
- [DUT Anti-UAV](https://github.com/wangdongdut/DUT-Anti-UAV) · [MAV-VID](https://huggingface.co/datasets/guaguarobotics/mav-vid) · [Halmstad](https://github.com/DroneDetectionThesis/Drone-detection-dataset)
- [Anti-UAV](https://anti-uav.github.io/)
- [Sandia C-UAS DRI](https://www.osti.gov/servlets/purl/1342469)
- [FLIR Prism C-UAS](https://oem.flir.com/products/prism-c-uas?model=110-0201-90) (architecture analog, not our AGPL-free detector)

**GNC / fusion / PX4**

- Palumbo et al., “Basic Principles of Homing Guidance,” [JHU/APL](https://secwww.jhuapl.edu/techdigest/content/techdigest/pdf/V29-N01/29-01-Palumbo_Principles_Rev2018.pdf)
- Zarchan, *Tactical and Strategic Missile Guidance*
- Fasano et al., radar/EO fusion, [doi:10.1016/j.ast.2015.08.010](https://doi.org/10.1016/j.ast.2015.08.010)
- Bar-Shalom OOSM, *IEEE TAES* 38(3), 2002
- [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard) · [uXRCE-DDS](https://docs.px4.io/main/en/middleware/uxrce_dds) · [GimbalManagerSetAttitude](https://docs.px4.io/main/en/msg_docs/GimbalManagerSetAttitude)
- [Kalibr cam–IMU](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration)

**Compute / radio**

- [Jetson Orin](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/)
- Rey et al., Pi 5 vs Orin UAV pipeline, [Electronics 2025](https://www.mdpi.com/2079-9292/14/3/638)
- [Isaac ROS releases](https://nvidia-isaac-ros.github.io/releases/) (why we do not take it)
- [47 CFR 90.1205](https://www.ecfr.gov/current/title-47/section-90.1205) (4.9 GHz PS not aeronautical)

**Policy (not legal advice)**

- 6 U.S.C. § 124n; SAFER SKIES Pub. L. 119-60; IFR [91 Fed. Reg. 41,466](https://www.federalregister.gov/documents/2026/07/06)
- [2020 FAA/DOJ/FCC/DHS C-UAS advisory](https://www.faa.gov/sites/faa.gov/files/2020-08/UAS_Detection_Mitigation_Advisory.pdf)

Research briefings synthesized: `internal/research/01`–`30` (files present at write time, including `07` datalink, `11` lock gates, `13` monocular range, `19` rural sensors, `20` LE policy, `22` gimbal vs strapdown, `24` aerial MOT, `25` cam–INS, `30` onboard fusion).
