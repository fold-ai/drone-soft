# CUAS ground operator UI

HITL shell for the interceptor ground station: **seeker PIP**, **mode**, **lock quality**, designate / arm / abort / inhibit, and a drone vs bird vs person track filter.

Foxglove layouts (map / image / gauges) live in `../src/cuas_ground/layouts/`. This page owns the two-step designate and the big ABORT. Do not put Fire on a Foxglove Publish button.

No EMP/HPM controls. No Ultralytics.

## Run

1. Ground node (HTTP on loopback `:8090`; operator panel HTML uses `:8088`):

   ```bash
   ros2 launch cuas_bringup ground.launch.py
   # or SIL: ros2 launch cuas_bringup sil.launch.py
   ```

2. UI:

   ```bash
   cd cuas/ground_ui
   python3 -m http.server 4173 --bind 127.0.0.1
   ```

   Open `http://127.0.0.1:4173`. Enable **mock** if the station is not running. The station JSON API is `http://127.0.0.1:8090/api/status`.

Foxglove: load `watch.json` (pre-launch) or `engage.json` (post-arm) from `cuas/src/cuas_ground/layouts/`.
