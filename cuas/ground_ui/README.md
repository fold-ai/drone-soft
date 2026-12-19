# CUAS ground operator COP

EAGLE-style common operational picture for the interceptor ground station: **dark satellite map**, left **Tracks** (EAGLE-1.. / SCOUT ISR / radar), **yellow engagement ring**, right **Mission** (designate / arm / gated fire / abort), **Scout ISR** seeker PIP, speed/alt HUD, lat/lon footer.

Foxglove layouts remain in `../src/cuas_ground/layouts/`. This page owns HITL. Fire is gated (designated UAS + arm + lock + inhibits clear). No EMP/HPM internals. No Ultralytics.

ROS pins: `/cuas/ground/tracks`, `/cuas/ground/designate`, `/cuas/onboard/request_arm_takeoff`, `/cuas/ground/operator_command` (abort=3, fire=6), `/cuas/seeker/measurement`, `/cuas/px4/ownship`.

## Run

1. Ground node (HTTP on loopback `:8090`; operator panel HTML uses `:8088`):

   ```bash
   ros2 launch cuas_bringup ground.launch.py
   # or SIL: ros2 launch cuas_bringup sil.launch.py
   ros2 launch cuas_bringup operator.launch.py
   ```

2. UI (this folder, talks to `:8090` then `:8088`):

   ```bash
   cd cuas/ground_ui
   npm run build   # tsc → dist/
   python3 -m http.server 4173 --bind 127.0.0.1
   ```

   Open `http://127.0.0.1:4173`. Enable **mock** if the station is not running.

   Operator panel COP: `python3 ../src/cuas_bringup/scripts/operator_panel.py --static-only` → `http://127.0.0.1:8088/`.
