# Operator panel (HITL COP)

EAGLE-style COP: tracks list, satellite map, yellow engagement ring, mission Fire/arm, Scout ISR PIP, speed/alt, lat/lon footer.

Fire is **gated** (UAS designation + arm + lock + inhibits clear). Abort is always live. Unauthorized UAS only. No EMP/HPM internals.

| Asset | Path |
| --- | --- |
| HTML COP | served from `cuas/ground_ui` (`index.html` + `dist/`) |
| Foxglove layout | `foxglove_layout.json` (Studio → Open layout) |

## Topics / services

| Pin | Type | UI |
| --- | --- | --- |
| `/cuas/ground/tracks` | `RadarTrackArray` | map + Tracks list |
| `/cuas/px4/ownship` | `OwnshipState` | EAGLE-1 interceptor |
| `/cuas/seeker/image` | `sensor_msgs/Image` | Scout ISR PIP (alias of `/camera/image_raw`) |
| `/cuas/seeker/measurement` | `SeekerMeasurement` | lock quality, bird vs drone |
| `/cuas/onboard/mission_mode` | `MissionMode` | mode strip |
| `/cuas/ground/safety_inhibits` | `SafetyInhibits` | people / ground lamps |
| `/cuas/ground/designate` | `DesignateTarget` | DESIGNATE |
| `/cuas/onboard/request_arm_takeoff` | `RequestArmTakeoff` | ARM |
| `/cuas/ground/operator_command` | `OperatorCommand` command=3 | ABORT |
| `/cuas/ground/operator_command` | `OperatorCommand` command=6 | FIRE (gated) |

Bird class: no TERMINAL / no fire; do not delete the radar track. Person class: `inhibit_people`.

## Run

```bash
# mock HTML (no ROS) — http://127.0.0.1:8088/
python3 src/cuas_bringup/scripts/operator_panel.py --static-only

# live SIL, operator owns HITL
ros2 launch cuas_bringup sil.launch.py auto_designate:=false auto_arm:=false use_vision:=true
ros2 launch cuas_bringup operator.launch.py
```
