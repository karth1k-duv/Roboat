# Task manifest

This is the shared work list for Claude and Codex. Claude plans, reviews and integrates the work. Codex does most of the implementation, each task in its own git worktree and branch. One task owns each file set at a time. Update a row when its status changes, and cite the commit or test run that proves it.

The boat is indoors on sawhorses. Nothing may arm, drive, energize propulsion, run the launcher or flash firmware without the owner's OK in the project thread. Automation stays virtual.

## Dependency graph

```
G0 Batch 1 (pilot session, Testing/Logs, sensor feeds) ──┬─> G1 Cameras + OAK depth ──> G5 ZED SDK capture + depth
                                                          ├─> G2 Mount geometry ───────> G6 Calibration / extrinsics checks
                                                          ├─> G3 Satellite map + tile cache ──┐
                                                          └─> G4 Automation (virtual) <──────┘ (uses G3 tiles)
G1..G4 ──> D1 Deploy with install-gcs.sh + MAXN reboot (owner OK) ──> V1 Boat checks
```

## Tasks

| ID | Objective | Depends on | Agent | Owned files | Acceptance | Status | Evidence | Blockers |
|---|---|---|---|---|---|---|---|---|
| G0a | Arming survives page switches; a link lapse holds motors at zero; 60 s idle disarms | — | Codex + Claude review | `server.py` (session), `web/app.js` | Tab switch stays armed with neutral PWM; lapse holds zero; neutral packet needed to resume | Merged on `main` | `0c280a3`; `tests/test_pilot_link.py`; browser check: armed across Testing tab, PWM 0 | Real-time check on the boat |
| G0b | Remove Motor under test; readable run names | — | Codex | `roboat/propulsion/recording.py`, `web/gcs-testing.js` | Old archives load; new ids `cat-YYYY-MM-DD-HHMMSS-xxxx` | Merged on `main` | `5849df6` | — |
| G0c | Every sensor shows live data or a specific reason; OAK IMU | — | Codex | `roboat/propulsion/acquisition.py`, `roboat/telemetry/gcs_sources.py`, `roboat/sensors/oak_*.py`, `web/gcs-sensors.js` | No silent stale cards | Merged on `main` | `gcs/testing-sensors` merge; OAK IMU flags still off in the deployed units | Deploy |
| G1 | Camera images in Sensors and Testing; OAK depth image and stats; timestamps | G0 | Codex | `web/gcs-sensors.js` (cameras), `roboat/sensors/oak_preview.py`, camera routes | Live thumbnails; depth JPEG and JSON served read-only | Done on `claude-project-thread-vrnkg9` | `956b810`, `ddf0e33`; MJPEG 15 fps with JPEG fallback; 295 tests | Real camera fps and latency on the boat |
| G2 | Versioned mount geometry, editable in Settings | G0 | Codex | `roboat/core/mounts.py`, `config/sensor-mounts.json`, `web/gcs-mounts.js` | Password-protected save, versions kept, math tested | Done on `claude-project-thread-vrnkg9` | `f9c8e5a`, `40c853a` (StateDirectory); `tests/test_mounts.py` | — |
| G3 | Satellite GPS map with offline tile cache | G0 | Codex | `roboat/core/tile_cache.py`, tile routes, `web/gcs-sensors.js` (map) | Cached tiles served offline; prefetch needs password | Done on `claude-project-thread-vrnkg9` | `b09c4ef`, `40c853a`; cached tiles served with upstream down | Outdoor GPS fix for real tracks |
| G4 | Automation tab with a virtual vessel | G0 (G3 optional) | Codex | `roboat/simulation/virtual_vessel.py`, `web/gcs-automation.*`, automation routes | `motor_output: false`; Control untouched | Done on `claude-project-thread-vrnkg9` | `dc7594e`, `c466d3c`; `motor_output: false` tested; mock run with Pilot at PWM 0 | — |
| G5 | ZED SDK capture, depth and IMU from the SDK as the single owner of each ZED | G1 | Claude research, then Codex | `camera_preview.py`, `roboat/sensors/zed_*` | Each ZED opened once; preview JPEG published by the SDK process | Researching | — | SDK install needs the owner's OK |
| G6 | Extrinsic checks against measured buoys | G2, G5 | Claude + operator | `roboat/localization/*` | Measured vs predicted buoy bearings | Not started | — | Indoor buoy layout |
| D1 | Deploy `main` with `install-gcs.sh`, then reboot into MAXN | G1–G4 | Claude | Jetson | HTTPS 200, 401 without password, Simulation, PWM 0, cameras 200 after reboot | Done 2026-12-04 (release `7cafe34`) | install-gcs.sh; MAXN reboot; roboat.local 200, arm 401, Simulation, PWM 0 | Cameras unattached at the dorm |
| G7 | Purdue black-and-gold restyle, fonts bundled offline | G1–G4 | Claude subagent | `web/*.css`, `web/fonts/*` | Viewport-locked, desktop and phone, no shadows/gradients/pills, data hooks unchanged | Done on `claude-project-thread-vrnkg9` | `dcc02e2`, `b7e952e`; 24 screenshots; mock check | Phone check on the hotspot |
| G8 | One site at https://roboat.local | G1–G4 | Codex | `roboat/core/gcs_gateway.py`, `deploy/network/install-easy-name.sh`, `deploy/systemd/roboat-https-443.service` | Alias accepted, other names 403, 443 and 8443 work, auto-rollback | Done and applied on the Jetson | `92605cf`, `152da2c`; hotspot mDNS returns only 10.42.43.1 | Re-trust the new CA on each device |
