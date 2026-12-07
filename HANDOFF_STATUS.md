# Roboat handoff status (2026-12-07)

The deploy record and evidence log. Start a session with [PROGRESS.md](PROGRESS.md), which has the current state and the exact next step, and read only the section of this file you need. It covers what is on `main`, what runs on the Jetson, rollback, and what still needs the boat. Dated decisions and older evidence are in [docs/development-handoff.md](docs/development-handoff.md).

## Linux workstation and Gazebo (2026-12-07, on `main`, not deployed)

- **Workstation.** indy's Linux laptop (Debian host, kernel 7.3, RTX 5060 on NVIDIA 620.70) is now the place for all Roboat work: Ground Control in the browser, ROS 2, VRX and Gazebo. ROS 2 Jazzy, Gazebo Sim 8.15.0 and VRX `jazzy` at `7609d1bd90ce7edb29d040a082f949e8b089c864` live in the `roboat-noble` distrobox (Ubuntu 24.04, `--nvidia`). New scripts: `deploy/sim-distrobox.sh`, `deploy/install-ros-jazzy.sh`, `deploy/ros-env.sh`, and `deploy/sim-session.sh` for a whole session in one command. `sim/gazebo/pilot_operator.py` drives Pilot's HTTP routes and runs missions headlessly.
- **Checked in Gazebo** ([evidence](docs/gazebo.md#linux-evidence-2026-12-07)): GPU rendering at real-time factor 1.00 with all cameras, perception and previews; thruster signs (positive turn yaws to starboard); Pilot drive at 0.88 m/s for forward 0.5 at 50 %; the ROS bringup with localization and autonomy; `tests/ros_smoke.py`. This covers the "real Gazebo + `rclpy` run", thruster-sign and `roboat_msgs` items pending from the Gazebo-only switch below. Dropping the network during a drive is still unchecked.
- **Fixed:** the Gazebo hull drag now matches the mission's thrust scale (linear 8.1, angular 2.05), after a mission aborted on an invalid estimate; the blue buoy hue starts at 103, because VRX water (H 98) read as blue; Pilot exited with status 134 when stopped with the ROS bridge on, and now joins the bridge thread first.
- **GPS-free mission in Gazebo:** the gate and the first two slalom buoys pass with zero contacts and the estimate within 0.9 m of truth. The third crossing aborts safely ("Slalom side or hull clearance could not be verified."): the hull reaches the approach point turned 45–55°. Return has not been reached. Fixing the slalom approach is the next step in PROGRESS.md.
- **Split layout ready, not applied.** `deploy/sim-session.sh --jetson ADDR` runs Gazebo on the laptop; on the Jetson, `deploy/write-ros-env.sh` writes `/etc/roboat/ros.env`, `roboat-live.service.d/65-ros.conf` loads it into Pilot if it exists, and the new `roboat-gazebo-client.service` (no `[Install]`, started by hand, no serial access) runs the bridge and perception against `ROBOAT_GAZEBO_HOST`. `install-gcs.sh` manages both units. Verified on one machine through static peers (0.88 m/s drive); the Jetson needs ROS 2 Jazzy, a synced clock and the owner's OK. Steps: [docs/gazebo.md](docs/gazebo.md#laptop-hosts-gazebo-and-the-jetson-runs-the-stack).
- **Claude Code only** from 2026-12-07: `.codex/` removed, rules in [CLAUDE.md](CLAUDE.md), current state in [PROGRESS.md](PROGRESS.md), `/pickup` and `/handoff` commands in `.claude/commands/`.

## Completed

- **Batch 2 (G1–G4)** is merged to `main` (2026-12-04, fast-forward from the session branch, which was then deleted):
  - Camera images and OAK depth in Sensors and Testing. Previews stream as MJPEG at 15 fps by default and fall back to single JPEGs while retrying the stream.
  - Sensor mount geometry is versioned and editable in **Settings → Sensor positions**. Saves need the Pilot password and keep the earlier versions. The source of truth is now `config/sensor-mounts.json`; the old YAML file is gone (see Decisions).
  - Satellite GPS map with an offline tile cache. Prefetch needs the Pilot password.
  - Map-based **Automation** tab with a virtual vessel only. Every response carries `motor_output: false`, and tests check that Pilot and serial are never touched.
- **One easy address.** Ground Control is at **https://roboat.local** (port 443, plus 8443 as before). `/mobile` redirects to the main page, which has the phone Monitor layout. `https://10.42.43.1:8443/` still works.
- **Purdue black-and-gold restyle** of Ground Control. It follows indy's spec, is locked to the viewport, and was checked on desktop and phone. Inter (SIL OFL 1.1) is bundled in `web/fonts/` and used for all text, readouts included, on indy's decision (2026-12-05; IBM Plex was tried earlier that night and dropped).
- **UI polish pass (2026-12-05, branch `worktree-agent-a352fbd0d87fa1887`, not yet on `main`).** 16px floor for prose, labels and controls (14px only for key caps, units, IDs, camera and map metadata, record dumps). E-STOP label is black on red (5.6:1). 8px gaps in groups, 16px between sections. The Pilot Map view fits 1024x700, 1280x720, 1366x768, 1440x900 and 1920x1080 with no page or panel scrolling (measured in headless Edge). Settings is a section list with one flat pane. Not yet checked on the Jetson or a real phone.
- **Review fixes** from a Codex review of the whole branch:
  - Mounts and tiles are writable under the service: `StateDirectory` and `CacheDirectory`.
  - The `install-jetson.sh` manifest now includes the new files.
  - The easy-name installer stages TLS before swapping and rolls back automatically on failure.
  - SIGTERM runs the normal stop, which sends the serial STOP first.
  - The new routes check Host and Origin.
  - The Testing chart hides again when Camera is selected.
- **Jetson deployed and tuned** (with indy's OK in the project thread):
  - Release `7cafe34` installed with `deploy/install-gcs.sh`.
  - roboat.local applied.
  - The Jetson rebooted into **MAXN**: 12 cores at 2.2 GHz, and `roboat-max-clocks` still locks clocks at boot.
  - 85 desktop packages purged.
  - 10 background services and timers disabled.
  - The apt cache was cleaned.

## Makerspace bring-up (2026-12-04 afternoon, first pass)

- **ZED SDK 5.6.0** (`ZED_SDK_Tegra_L4T39.2_v5.6.0.zstd.run`, the official Stereolabs build for L4T 39.2) is installed in `/usr/local/zed`, with `pyzed` 5.6.0 for the system Python. It was installed with `silent skip_od_module skip_tools`, and the installer is kept in `~/roboat-gcs/downloads/`. Pilot still reads both ZEDs through V4L2, so the SDK lists them as NOT AVAILABLE while Pilot runs. Moving the ZEDs to the SDK, including the ZED IMU and depth, is G5. The Argus/ZED-X daemon warnings only concern GMSL cameras and can be ignored.
- **Release `6bba2ad`** turns on the OAK IMU: the OAK preview gets `--imu-output`, and the recorder gets `--oak-imu`.
- **Sensor states:**
  - Live: ZED 1 and 2, OAK RGB, OAK depth, OAK IMU, network, system.
  - GPS: receiver connected, no fix indoors.
  - Uno motor and safety feedback: only in Real time. Pilot stayed in Simulation.
- **Measured MJPEG over https://roboat.local, 5 s each:**
  - ZED 1: 64 frames (about 13 fps).
  - ZED 2: 65 frames.
  - OAK RGB: 64 frames.
  - OAK depth: 22 frames (about 4.4 fps). Depth stats: median 3.20 m, 87 % valid pixels.
- **Both ZEDs enumerate at USB 2.0 (480M)**, which caps their resolution and rate. Use USB 3 cables on the Jetson's USB 3 ports.
- **New ZED positions** were saved in Settings as version 2 on the Jetson (`/var/lib/roboat-gcs/sensor-mounts.json`; v1 kept):
  - `zed_left`: (0.8509, 0.2032, 0.0762) m with roll 100°.
  - `zed_right`: (0.8509, −0.1778, 0.0762) m.
  - The repo default still holds v1 until the owner confirms the 100° roll.

## Night of 2026-12-04 → 05 (deployed as release `e042e29`, 2026-12-05 about 09:30 UTC; previous `7af072a`)

- **Live on the Jetson:** release `7af072a`, deployed 2026-12-05 about 08:55 UTC with the rollback installer; the previous release is `7794c73`. After the deploy: the page, `/api/gcs/compass`, `/api/gcs/sensor-settings` and `/api/gcs/autopilot/state` returned 200, the Inter font is served, arm without a password returned 401, Pilot was in Simulation and disarmed, and all six roboat services were active. No sensors were attached at the dorm.
- **Magnetometer:** Settings → Magnetometer runs a 60 s spin calibration (hard and soft iron, a fixed reference axis, turn direction from the gyro, bound to one ZED). The GPS alignment learns only while driving forward. Go to point uses the magnetometer for heading while stopped once it's aligned. It hasn't been calibrated on the boat yet.
- **Reviews and fixes:**
  - Claude and Codex reviewed `dfa8398..6d9d2d2`. The fixes are in `cb6fee7` and `c07c5fe`:
    - stale or wrong-camera magnetometer heading
    - calibration while armed
    - reverse-travel alignment
    - the 40% blind-acquisition cap
    - sealed run delete
    - command generation, so no stale serial frame goes out after STOP
    - GST receiver accuracy, with HDOP as a marked fallback
    - Host and Origin checks on the legacy routes
    - installer rollback when a restart fails
    - the ZED profile ceiling
    - the settings save order
  - The third-round fixes and control-path self-audit are complete in the `safety-final` working tree based on WIP `3ec7c34` and main `68c105f`. STOP accepts missing or opaque browser metadata with a valid Host and password and rejects explicit cross-site evidence. Forward GPS course requires continuous forward command and distinct fixes. Calibration binds to the camera, rejects legacy files, cancels on arm or Go to point, waits for disarm, and finishes at its deadline even if the ZED goes silent. Guidance rejects compass windows older than 0.5 s.
  - Propulsion and servo use independent command generations. STOP sends propulsion STOP and the supported servo reset before waiting for their acknowledgements. Unexpected thrust feedback on a neutral Minn Kota or U92 channel disarms the link. Mode changes wait for the previous serial handle to close. Compass saves stay outside the serial command lock.
  - GPS matches GST by epoch and tracks VALSET replies. Recent GST makes matched receiver accuracy mandatory for Real time. Failed settings apply or commit restores both ZED settings. Rollback restores the saved unit and drop-in files, removes newly installed units, reloads systemd and restarts the previous release. Malformed run manifests return JSON errors and stay in the archive. See the offline run in Test evidence. The changes remain in the working tree and await live verification.
- **UI (frozen by indy, 2026-12-05):**
  - Pilot has one flush sidebar column that fits without scrolling.
  - Settings is a section menu.
  - Inter is used for all text.
  - On desktop the base text size scales with the window: 16 px at 1440×900 and larger, smaller in smaller windows.
  - Automation fits the screen without scrolling (`7af072a`).
  - Don't change the look unless indy asks.
- **Run delete:** Logs has a Delete button (Pilot password). Runs move to `.trash` inside the archive.
- **Parked:** ZED SDK depth draft on the local branch `zed-sdk-wip`. It's untested and breaks the Uno-monitor tests as written.

## In progress

Every branch named in this section is merged into `main`: Phase 2 (`54803c9` to `2cfc00b`, `44d000e`), Phases 3–4 (`dc6cec4`, `d02e773`, `f46a1a0`, `63fcd8a`), the Gazebo-only switch (`e324e17`, `521186b`) and the integration follow-ups (`0295f84`). None of it is deployed; the Jetson runs `e042e29`. Read "not yet on `main`" below as historical.

- **Simulator switch to Gazebo only (2026-12-06, branch `worktree-agent-ae813a7ba26eb2bf1`, not yet on `main`, not deployed).** Owner decision: the built-in Python simulator is removed as a product. Removed `gate.py`, `roboat/simulation/{virtual_vessel,course,demo,gate_log,gcs_preview,autonomy,u92_control}.py`, `replay.html`, the **Run gate** button and `/api/gate`, and the virtual Automation vessel and `/api/gcs/automation/*`. Ground Control's Simulation now drives Gazebo through `GazeboLink` and `roboat/simulation/gazebo_vessel.py` (`--gazebo auto|off|HOST`, `ROBOAT_GAZEBO_HOST`, `ROBOAT_GAZEBO_OUTPUT`). With no fresh bridge heartbeat the connection text reads **Simulation · No simulator connected**, and arm, drive and STOP work with zero applied output. A dropped, restarted or newly connected Gazebo session disarms Pilot. Real time never constructs the Gazebo link. Gazebo cameras appear as Sensors and Pilot camera cards, including the follow-camera **Gazebo view**, only in Simulation. Gazebo GPS and pose feed the GPS map and Go to point, and the IMU, yaw windows and perception map feed the Sensors cards, **Map** and missions. Pilot's ROS 2 command gate (`roboat/ros/pilot_bridge.py`, `--ros-bridge auto|on|off`, lazy `rclpy`) accepts `/roboat/cmd_vel` only during an operator-started run (`/api/gcs/ros/*`) under the existing lease, heartbeat, STOP, manual-override, 0.35 s lapse and 60 s idle rules, and publishes `/roboat/pilot_state`. Tests use `tests/fake_gazebo.py` and `tests/mission_harness.py`. Pending on Linux: a real Gazebo + `rclpy` run of the Ground Control path (thruster signs, `needs_neutral` timing, camera JPEG throughput, network-drop disarm), a `roboat_msgs` build for the command gate, the ROS smoke job's new course fixture, and the Jetson drop-in for a shared Gazebo output directory. The propulsion recorder's `--simulate` fixture is unchanged (open item). [Gazebo guide](docs/gazebo.md#ground-control-on-the-gazebo-laptop) · [Ground Control](docs/ground-control.md#simulation-is-gazebo)

- **Integration follow-ups and review fixes (2026-12-06, agent worktree branch `worktree-agent-a2641440e1a6cfe65` based on `521186b`, not merged or deployed).** Pilot's `_apply_drive` calls `allocation.allocate()` for every drive source, with PWM identical to the old inline mixer over a sweep of axes, motor sets, trims, budgets and limits. Settings routes, missions and Go to point share one `TuningStore` (`--tuning`, else `ROBOAT_TUNING`); Go to point applies live Guidance gains during a run and latches allocation fields; tuning files are read outside Pilot's lock. Decision (review): the estimator hold limits and degraded thrust only tighten during a run, and the hold limits are capped at the EKF validity limits (defaults now 2 m / 0.5 rad; the seeded harness is unchanged at 100/100 per scenario). ROS: shared `ROS_DRIVE_SOURCE` ("ros") for thrust feedback, each drive run locked to its first `(run_id, source)`, fresh invalid commands neutralize at once, VelocityCommand stamped in wall time. Gazebo gets all four thrusters in one update. `deploy/systemd/roboat-live.service.d/60-gazebo.conf` creates `/run/roboat-gazebo`, and `ROBOAT_GAZEBO_HOST`/`ROBOAT_GAZEBO_OUTPUT` in `hardware.env` are empty by default (the Jetson's existing file needs the lines added). `config/course-gazebo-practice.json` now lays out the mission's course (it had 3 yellow slalom buoys, the mission expects 4 blue), and a test keeps them matched. Pending: Jetson deploy of the drop-in, a Gazebo + `rclpy` run, a Jazzy build of the autonomy node. [Autonomy](docs/autonomy.md#planner-output-and-allocation) · [Gazebo](docs/gazebo.md#ground-control-on-the-gazebo-laptop)

These entries record earlier checkpoints on `main`, including release `da3ad3f` and OAK flags applied directly from `main`.

- **Phases 3–4 wiring (2026-12-06, agent worktree branch `worktree-agent-a575ec677bcfb06bd` based on `f46a1a0`, not merged or deployed).** The local EKF is now the estimator behind `LocalState`: full-rate gyro predictions on capture epochs, the `thrust-speed.json` model, rewinds for late maps and thrust, confirmed-buoy range/bearing updates once per camera frame with landmark uncertainty, and the optional magnetometer. Behaviors slow when the EKF reports invalid and hold above configurable uncertainty limits; Pilot's existing `state.valid()` check neutralizes on hold. Guidance outputs body velocity and `roboat/autonomy/allocation.py` maps it to `drive_math.mix`, including split mode. **Settings → Autonomy, Guidance, EKF** schemas are live through `MissionTuning` (live fields during a mission, others at the next mission). ROS packages `roboat_localization` and `roboat_autonomy` wrap `roboat/ros/localization.py` and `roboat/ros/autonomy.py`. Decisions: EKF bias prior tightened (0.01 rad/s, 0.0003 rad/s/√s) and course-memory tracks freeze after ten sightings, both because the looser setup failed 13 of 100 seeded full-course runs; `thrust-speed.json` now reproduces the offline hull. Open: PilotState has no applied PWM for ROS thrust feedback; ROS nodes need a Jazzy colcon build; IMU mount rotation is assumed level. [Autonomy](docs/autonomy.md) · [EKF](docs/localization-ekf.md#mission-integration) · [ROS 2](docs/ros2.md)
- **Phases 3 and 4 GPS-free autonomy (2026-12-05, `phase3-4-autonomy` working tree at `44d000e`).** Gate, Slalom and Return execute in the dock frame using ZED yaw, Pilot thrust feedback and remembered boat-map buoys. The mission runs the configured legs and search and logs five Phase 5 skips. Pilot uses separate authenticated mission routes with the existing lease and STOP path. The offline fixture and full virtual Pilot path are working. Water calibration and acceptance are pending. [API and configurations](docs/autonomy.md)

- **Phase 2 buoy detection (2026-12-05, in progress, branch `buoy-detection`, not merged or deployed):**
  - Exists: `roboat/perception/` (camera models and ZED `SN*.conf` loading, geometry, stereo matching, color detector with `config/buoy-colors.json`, boat map fusion, metrics), the `roboat.perception.live` process, `record` and `replay` tools, the roboat-live ZED frame export (`--zed-frame-dir`, `/run/roboat-frames`), and the `roboat-perception` unit wired into `deploy/install-gcs.sh`. Guide: [docs/perception.md](docs/perception.md).
  - Checked: the full unit suite on the laptop, including the cv2/numpy pixel tests (this laptop has cv2 and numpy; they skip where those are missing). The HSV ranges are untuned starting values.
  - Stereo ranging (accuracy track, `5727348`): ZED ranges use the full calibration from `SN*.conf`, covering both eyes, distortion, and the `[STEREO]` rotation and translation. Conventions come from Stereolabs' `zed-opencv-calibration` `saveCalibZED` and `zed-open-capture` `initCalibration`. `cv2.stereoRectify` runs once per camera and eye size, on the first frame, and each frame rectifies only the blob centers. Without a file or without OpenCV, a per-eye pinhole fallback is used and its ranges are marked `stereo_uncalibrated`; they are badly wrong past a few meters and must not be scored. Each observation has `range_m`, the straight-line distance from the lens, and replay scores it against the labeled range (previously optical depth). Checked on synthetic projections through a realistic calibration only: within 2 % with off-center points, a 40° off-axis buoy in replay, and 4–8 px principal-point offsets.
  - Latency track (`36168b3`): the ZED export defaults to every captured frame, raw `bgr24` (`--zed-export-fps 0`, `--zed-export-encoding raw|jpeg`). This changes the server's default export for anyone running `--zed-frame-dir`; no unit flags changed. Perception runs one thread per camera polling every 1 ms, publishes the map right after each frame, detects both eyes at once on a two-thread pool per ZED, and has an optional CUDA detector with a permanent CPU fallback.
  - Merged on `buoy-detection`: `pipeline.process_stereo(sbs_bgr, camera, model, mount, config, *, rectifier=None, executor=None)`. `live.py` gets the rectifier from `ModelSource.stereo(...)` and passes both. The bench now uses the same rectifier, so it reports `stereo_uncalibrated` without a calibration file.
  - Laptop bench (`python -m roboat.perception.bench`, 50 iterations, Windows, OpenCV 5.1.0, CPU backend; not the Jetson): HD720 side by side raw file to observations 19.9 ms median, 22.3 ms p95 (50 frames/s on one camera); both eyes at once 17.1 ms against 22.7 ms one after the other; JPEG path 25.5 ms. VGA raw path 4.0 ms median (252 frames/s). 3 of 3 synthetic buoys found and stereo-ranged at both sizes.
  - Needs the Jetson: the test suite and `roboat.perception.bench` there; live capture-to-map latency against 0.1 s; CPU and memory-bandwidth load of the full-rate raw export from both ZEDs with the preview (two cameras at 60 fps HD720 is about 660 MB/s to `/run`); whether its OpenCV has CUDA (the GPU path is tested only with a CPU stand-in) and `cv2.undistortPointsIter`; the `cv2.setNumThreads` setting.
  - Needs hardware: real `SN*.conf` files (which TY/TZ key name they use; rows agreeing to about 1 px catches gross errors only), then tape-measured ranges at two or more distances from 2 to 15 m including off-axis buoys, which is the real acceptance check for the RX/CV/RZ convention; until a calibration file is passed, uncalibrated ZED stereo ranges stay off the map; recorded and labeled video for the 98 % color, 10 % range and 0.1 s latency targets; the OAK preview's real update rate, field of view and lens distortion (still ignored). Deploying the unit and the roboat-live drop-in change needs the owner's OK. Once deployed, the map shows stale or unavailable whenever perception isn't writing.

- **Deployed and checked on the boat (2026-12-04 evening):**
  - **Uno monitor mode:** in Simulation, Pilot keeps the Uno port open and sends only STOP and neutral U92 frames. `/api/status` `uno` reads connected, monitor, disarmed, 0/0.
  - **Servo labels:** "Actuator" is now "Servo" in the operator UI. API keys still use `actuator`.
  - **ZED 2i IMUs:** read over HID without the SDK (`roboat-zed-imu.service`). Measured 412 and 392 Hz, and |a| 9.79 and 9.85 m/s² at rest.
  - **ZED video:** the profile ladder lands at VGA 1344×376 @ 15 fps on the shared USB 2 bus.
  - **GPS:** set to 10 Hz with UBX-CFG-RATE in RAM. It's indoors with no fix, so the delivered rate is unverified.
  - **SSH:** key-only, and port 22 is allowed only on `end0`, `tailscale0` and `lo` (`roboat-ssh-guard.service`). The first install hit a boot-order cycle with `ssh.socket`; it was fixed in `main` and re-applied.
- **Settings → Cameras and sampling** (`sensor-settings.json` in the Pilot state dir):
  - The ZEDs apply changes live in Pilot. The OAK preview, ZED IMU and recorder services follow the file.
  - Everything defaults to "max". "max" means the CLI defaults in each unit, then each sensor's own fallback ladder.
  - Not yet exercised from the browser on the boat.
- **Go to point (Automation tab):**
  - It's a Pilot drive source, so it uses the armed operator lease, a separate 1 s operator heartbeat, the normal mixer and its limits, STOP and manual override.
  - Run gates: GPS age < 1 s and accuracy < 5 m, a 200 m range, an optional geofence, a 5 min cap, and a Real-time confirmation that the props are clear and someone is at the kill switch.
  - Proven in tests only (a sim boat reaching a point 30 m away). Not yet clicked through on the boat, and nobody has armed it.
  - Before the first water run: isolate propulsion power and check steering and gyro sign, then use 10 % thrust, a nearby target and a spotter on the kill switch. [Ground Control guide](docs/ground-control.md#go-to-point)
- **Official sensor suite (2026-12-04):** front ZED, rear ZED, right OAK and a NEO-M9N at the front. Requested: a second OAK (left), a 360° LiDAR, RTK with a correction source, and an 802.3at PoE+ switch. See [docs/future-sensors.md](docs/future-sensors.md). Mount IDs are now `zed_front` and `zed_rear`: front (+34, 0, +4) in, rear (−41.5, 0, +3) in with yaw 180°, GPS (+26, 0, −10) in. Saved as live v4 and deployed in release `2388137`. Which USB port, 2.1 or 4.1.1, holds the front camera hasn't been confirmed. Check it against the Sensors previews.
- **OAK-D Pro W:** it runs from USB power on the Jackery until a PoE supply arrives.
  - At 1280×800 @ 60 fps (and also at 30) it crashed ("ping was missed", "Device crashed") and then dropped off the network until power-cycled.
  - The unit now starts at 640×400 @ 15 fps, depth 5 fps, IMU 100 Hz.
  - After a power cycle at 22:30 UTC it still crashed within a minute at those settings. The `6bba2ad` code that ran earlier crashed too, 3 times in 70 s, so this is the power supply, not the software. The OAK needs a real PoE supply.
  - Its IMU reads |a| ≈ 7.96 m/s² at rest, against 9.8 on both ZEDs. That looks like the sensor or its calibration; it's unexplained.

## Blocked (needs the boat or sensors)

- **Both Minn Kota MD30C motor drivers are fried (reported 2026-12-05).** No water runs until replacements are bought next semester. Find the cause before buying (per-driver fusing, reversed polarity or missing flyback protection, stall current, PWM pins floating without the 10 kΩ pull-downs) so the new pair doesn't fail the same way. Software work continues in simulation (Phases 3–4).
- **OAK** needs a proper PoE supply. Then raise its rates in Settings and find the steady ceiling.
- **ZED video** is capped by USB 2 until USB 3 cables arrive. The ladder steps up on its own.
- **No GPS fix indoors.** Outdoor checks: fix accuracy, the 10 Hz delivered rate, the satellite tile cache, and Go to point.
- **Water-test checks** from 2026-12-03 are still open: steering direction, motor selector, U92 neutral and signal loss, balance values, servo travel. The boat is being rewired; see [docs/hardware.md](docs/hardware.md) for the pinout.
- **The Jetson clock isn't synchronized** (no internet uplink for NTP). The split Gazebo layout needs it within about 50 ms of the laptop.
- **Wiring to fix:** separate 5 V UBEC for the servo, and 10 kΩ pull-downs on the MD30C PWM inputs. See [docs/future-sensors.md](docs/future-sensors.md).

## Next

1. Fix the slalom approach in Gazebo and complete Gate → Slalom → Return there with zero contacts (details in [PROGRESS.md](PROGRESS.md)).
2. With indy's OK: deploy current `main` to the Jetson, install ROS 2 Jazzy there, sync its clock, and run the split Gazebo session over the hotspot.
3. Record and label ZED buoy video and verify Phase 2 range, timing and color in the field. Confirm hull dimensions and the ZED yaw sign, measure applied thrust against speed (replaces the placeholder thrust table and Gazebo drag), and configure the measured course and return corridor.
4. Once the MD30C drivers are replaced and their failure cause is found: the open water-test checks, magnetometer calibration, Go to point with a spotter, and supervised Gate → Slalom runs toward 9 of 10 clean.
5. Check which physical ZED is "front" (port 2.1, `ROBOAT_ZED1`) and swap the ports in `/etc/roboat/hardware.env` if the previews are reversed.

## Decisions

- **Claude Code only (2026-12-07, indy).** No Codex from now on. The project rules moved from AGENTS.md to CLAUDE.md and `.codex/` was removed.
- **The Linux laptop is the Roboat workstation (2026-12-07, indy).** Gazebo, VRX, ROS 2 and Ground Control in the browser all run there; Windows/WSL2 is no longer the main path.
- **Gazebo hull drag follows the mission's thrust scale (2026-12-07).** A mission's thrust fraction is Minn Kota plus U92 PWM per side over 255, so the drag is set for the thrust table's 1.8 m/s per unit on that scale (`test_hull_dynamics_match_the_mission_thrust_and_turn_models`). With all motors, keep mission power at or below 50 % until the thrust table is measured, because the per-side fraction saturates there.
- **Gazebo is the only simulator (2026-12-06, owner).** Supersedes the earlier "pure-Python simulator stays for tests" decision and the AGENTS.md gate-simulation entry point. Simulation with no Gazebo is "No simulator connected" with zero output. Tests use fakes under `tests/`.
- **2027 competition plan (2026-12-05, indy).** One autonomy stack, GPS-free by default. Race suite: 2 ZED, 2 OAK, LiDAR, 2 forward FLIRs and a BNO085. No GPS aboard on scored runs (the M9N is practice only), no radar, no third or fourth ZED, and the RTK purchase is cancelled. Go to point stays as a practice tool with no new features. AIMM's December 2 reply confirmed the published scoring forms, judging rubrics and safety checklist; whether the bonuses stack is still open. Points, software phases, electrical plan, $5,000 whole-boat budget and timeline: [AIMM 2027 game plan](docs/aimm-2027-competition-plan.md).

- **Mount file in JSON, not YAML.** The standard library reads it, and atomic, versioned saves need no new dependency. Saved versions go to `/var/lib/roboat-gcs/` on the Jetson.
- **Host aliases.** The server accepts only listener IPs and the configured aliases (`--host-alias` or `ROBOAT_HOST_ALIASES`). DNS-rebinding protection is unchanged for any other name.
- **roboat.local is published only on the hotspot interface (`end0`).** Avahi sets `allow-interfaces=end0`, so clients never get the uplink, Tailscale or Docker address. Off the hotspot, use Tailscale (`roboat-jetson`).
- **Port 443** is an iptables redirect to 8443 (`roboat-https-443.service`). Pilot itself still listens on 8443 without extra privileges.
- **Fonts.** Inter for everything, with tabular figures on live readouts (indy's decision, 2026-12-05; IBM Plex and JetBrains Mono were tried and dropped). The family is named only in `--font-ui` and `--font-mono` in `web/gcs-shell.css`.
- **No `apt autoremove`.** It would have removed `python3-serial` and TensorRT 10. Those packages are now marked manual.
- **Branch name.** The remote already has a `claude` branch, so a `claude/...` branch can't be pushed. Session branches use dashes.

## Unchanged from earlier

- **Uno firmware** is the `ea0491e` sketch, flashed 2026-12-03: 6,580 bytes, hex SHA-256 `f92a3aa7351a12dc64aa4ac4c893fcc14c6a1729222a02c6bdfeb74134f0aa2a`. Read-back backups are in `~/firmware-backups/` on the Jetson. Pilot `7cafe34` still speaks the `S1 U1` reply. Don't flash without the owner's OK.
- **Earlier Jetson tuning from 2026-12-04 morning:**
  - Desktop target off (`multi-user.target`).
  - Disabled: `gnome-remote-desktop`, `iperf3`, `kerneloops`, `ModemManager`, `bluetooth`, `switcheroo-control`. The before-state is in `~/roboat-gcs/backups/slim-20261203151352/`.
  - Journal is persistent.
  - The 8082 LAN Monitor was removed.
- **Pilot behavior:**
  - Motor selector and balance.
  - Minn Kota inversion.
  - U92 on D10/D11 at 1500 µs ±400 µs.
  - Xbox X makes one servo move.
  - Arming survives tab switches, with a neutral link pause.
  
  See [docs/ground-control.md](docs/ground-control.md) and [docs/hardware.md](docs/hardware.md).

## Rollback

- **Pilot release:** `bash ~/roboat-gcs/current/deploy/install-gcs.sh --rollback` uses the release at `~/roboat-gcs/previous`. The updated installer also requires its saved unit snapshot at `~/roboat-gcs/previous-units`. The earlier hand-made drop-ins are archived in `~/roboat-gcs/backups/install-20261204063730/`.
- **roboat.local:** the backup is in `/etc/roboat/easy-name-20261204T113751Z.fTiBuM/`. The rollback commands are in [docs/jetson-wifi.md](docs/jetson-wifi.md#ground-control-easy-name). Also restore `avahi-daemon.conf` from the same backup.
- **MAXN:** `sudo nvpmodel -m 2` sets 30 W again. It needs a reboot.
- **Debloat:** the package selections, manual list, purge log and the list of disabled units are in `~/roboat-gcs/backups/debloat-20261204T011617Z/`. Re-enable a unit with `sudo systemctl enable --now <unit>`. Reinstall packages with `apt install`; that needs internet.

## Test evidence

- **Linux workstation, 2026-12-07, working tree on `4b45061`.** Host (Debian, Python 3.14.10): `python3 -m unittest discover -s tests` ran 758 tests, OK with 35 skips (ROS and OpenCV). `roboat-noble` container (Ubuntu 24.04, Python 3.12.3, ROS 2 Jazzy): 758 tests OK with no skips; `tests/ros_smoke.py` OK. New tests: the Gazebo hull against the thrust and turn models, a blue buoy on VRX-colored water, Pilot's clean SIGTERM exit with the ROS bridge on (failed with −6 before the fix), and the split-layout units. Gazebo runs: see [docs/gazebo.md](docs/gazebo.md#linux-evidence-2026-12-07).
- **Integration follow-ups, worktree branch `worktree-agent-a2641440e1a6cfe65` (base `521186b`), Windows, Python 3.15.2, 2026-12-06.** `python -m unittest discover -s tests` ran 749 tests, OK with 5 skips, three times (197 s, about 180 s, 178 s). `git diff --check` and `bash -n deploy/install-gcs.sh` passed, and the changed Python files parse with the 3.12 grammar (no 3.12 interpreter here). The allocation equivalence tests compare Pilot's PWM with the earlier inline mixer over about 30,000 cases, and fail when split mode is deliberately miswired. The Gazebo link test fails with the old two-exchange path. The seeded harness with hold limits capped at 2 m / 0.5 rad gave Gate, Slalom and full course 100/100 each (minimum clearance 1.163, 0.768 and 0.739 m, zero contacts), the same as before. Not run: Jetson deploy, Gazebo or `rclpy`, a Jazzy colcon build. [Pilot allocation tests](tests/test_pilot_allocation.py) · [Course match](tests/test_course_consistency.py) · [Unit tests](tests/test_deploy_units.py)
- **Phases 3–4 wiring, worktree branch `worktree-agent-a575ec677bcfb06bd` (base `f46a1a0`), Windows, Python 3.15.2, 2026-12-06.** Seeded harness with the EKF and repository tuning, seeds 0–99: Gate 100/100 (minimum clearance 1.163 m), Slalom 100/100 (0.768 m), full course 100/100 with return within 1.25 m (0.739 m), zero contacts; the unit suite runs the same 300 seeds plus a determinism check. Before the bias-prior and landmark-freeze decisions the full course was 87/100. `python -m unittest discover -s tests` ran 723 tests, OK with 5 skips, three times (162 s, 146 s, 142 s). `git diff --check` passed, and the changed Python files parse with the 3.12 grammar (no 3.12 interpreter on this laptop). Not run: a ROS Jazzy colcon build and node launch, Python 3.12 execution, water trials. [Mission tuning tests](tests/test_mission_tuning.py) · [Allocation tests](tests/test_allocation.py) · [ROS adapter tests](tests/test_ros_autonomy.py)
- **Simulator switch, run `gazebo-only-windows-20261206` on branch `worktree-agent-ae813a7ba26eb2bf1` (base `f46a1a0`).** `python -m unittest discover -s tests` passed three consecutive times, 697 tests with 4 skips each, on Windows with Python 3.15.2. `git diff --check` and `bash -n deploy/install-jetson.sh` passed, and the changed Python modules parse with the 3.11 grammar. Ported safety coverage: STOP, lease, manual override, 0.35 s lapse, 60 s idle disarm, motor-link and Uno monitor neutral frames now run against `GazeboLink` with `tests/fake_gazebo.py`. The removed gate-run lapse test became an autonomy-run lapse test. New tests cover zero output with no simulator, network-loss and session-change disarm, Real time never constructing the Gazebo link, preview and map selection by mode, and every ROS 2 command-gate rule. A local `server.py --simulate --simulation-only` with a fake file bridge (no ROS) was checked in the browser pane at 1440×900 and 375×812: the connection text, the four Gazebo camera cards, Gazebo detections on **Map**, Go-to-point position and heading, no Run gate control, no page scroll, and no script errors. No Gazebo, ROS or hardware run was made.
- **GPS-free phases 3 and 4, run `phase3-4-full-0` and seeded suites on the working tree at `44d000e`.** `python -m roboat.simulation.autonomy --scenario <gate|slalom|full> --count 100` completed 100 of 100 per scenario with full-hull passage and zero contacts. Minimum hull clearance was 1.174 m for Gate, 0.760 m for Slalom and 0.724 m for the full course. Full-course seed 0 ended neutral at 229.6 s and returned to the start vicinity. Its JSONL scored through `roboat.competition.scoring`, with three completed tasks, five skips, three command sources and zero points from unconfirmed event candidates. Offline Pilot tests exercised the virtual course, HTTP origin and password checks, STOP and manual override, motor and operator lease loss, separate mission-heartbeat expiry, stale perception and gyro loss, and GNSS refusal. [Mission tests](tests/test_gps_free_mission.py) · [Simulation procedure](docs/autonomy.md#software-simulation)
  - `python -m unittest discover -s tests` and `python -m unittest discover -s tests -v` each ran 640 tests on Windows with Python 3.15.2, with 611 passed and 29 optional or environment-dependent skips. The Git Bash rollback fixture hit its 15 s limit on this runner. The offline fixture now allows 45 s and checks the same rollback outcomes. `git diff --check`, `bash -n deploy/install-jetson.sh` and a Python 3.12 syntax parse of the changed Python files passed.

- **Phase 2 track merge on `buoy-detection` (accuracy `5727348` + latency `36168b3`), Windows laptop, 2026-12-05.** `python -m unittest discover -s tests` passed 613 tests, including the cv2/numpy pixel and rectification tests. `bash -n deploy/install-gcs.sh` and `git diff --check main` passed. `python -m roboat.perception.bench` (CPU backend) found and stereo-ranged 3 of 3 synthetic buoys at VGA and HD720 (`stereo_uncalibrated`, no calibration file); HD720 raw path 19.9 ms median. Not run on the Jetson, on real `SN*.conf` files, or on real frames. [Guide](docs/perception.md) · [Bench tests](tests/test_perception_bench.py) · [Rectification tests](tests/test_perception_rectify.py)

- **One-click servo and final safety review, run `safety-final-servo-20261205` on the working tree at `49eb922`.** Both `python -m unittest discover -s tests` and `python -m unittest discover -s tests -v` passed 423 tests. `git diff --check`, `git diff 68c105f --check`, `node --check web/app.js`, and `bash -n deploy/install-gcs.sh` passed. The position request uses the Pilot password and same-origin checks, queues one Uno move, and keeps the servo lease separate from the drive lease. The old servo arm API stays available. Fake serial and HTTP tests cover a competing request, lease expiry and virtual Down, delayed commands across STOP, mode changes, a failed propulsion STOP write, and neutral-only physical monitor frames during simulated moves. A Node check with mocked browser input covered Up and Down, T and X, Xbox B priority, and stale status ordering. Headless Edge's GPU process failed, so desktop and phone rendering are pending along with live servo travel and STOP timing. Field GST checks remain open, including the existing one-navigation-period matching tolerance. [Servo tests](tests/test_actuator.py) · [Serial tests](tests/test_link_mode.py) · [Simulation monitor tests](tests/test_uno_monitor.py)

- **Third-round review and self-audit, run `safety-final-windows-20261205` on the working tree based on `3ec7c34`.** Both `python -m unittest discover -s tests` and `python -m unittest discover -s tests -v` passed 418 tests. `bash -n deploy/install-gcs.sh`, `git diff --check`, and `git diff 68c105f --check` passed. The HTTP matrix covers both propulsion STOP routes and strict same-origin writes. Fake navigation and serial cover distinct GPS epochs, the 40% heading acquisition cap, camera-bound calibration, disarm and deadline interlocks, compass freshness, independent command generations, STOP ordering, neutral propulsion replies, port ownership, and the GST epoch, configuration reply and recency gates. The stubbed installer covers manual and automatic rollback, including restoring local drop-ins and removing new units. The suite covers restoring settings after a failed file replace or partial two-camera apply and controlled JSON responses for malformed manifests. Live STOP timing, outdoor GST, compass alignment, and Jetson rollback remain open. [HTTP](tests/test_gcs_gateway.py) · [Navigation](tests/test_goto.py) · [Compass](tests/test_compass.py) · [Serial](tests/test_link_mode.py) · [Rollback](tests/test_deploy_units.py)

- **Remaining review fixes, run `review-2-windows-20261205` on the `claude/fix-review-2` working tree based on `cb6fee7`.** Both Python discovery commands passed 393 tests. Fake serial checked neutral U92 after STOP or a target change during the B1 reply and an `X` frame after STOP during servo dispatch. Offline tests checked RAM-only USB GST configuration and HDOP fallback, Host and Origin checks including both Pilot STOP paths, release restoration after simulated OAK and ZED IMU restart failures, explicit and measured ZED capture-rate limits, and unchanged settings files after apply errors. Both changed installers passed `bash -n`, and `git diff --check` passed. Jetson deployment, live STOP timing, and outdoor GST reception still need verification. [Ground Control behavior](docs/ground-control.md) · [Serial tests](tests/test_link_mode.py) · [Rollback tests](tests/test_deploy_units.py)

- **Balanced sensor profiles, run `cam-profiles-windows-20261204` on working tree based on `65ede32`.** Both Python discovery commands passed 323 tests. Fakes cover ZED USB profile selection, measured fallback, left-eye sizing, preview caps while capture runs faster, OAK startup and measured depth fallback, rotation, calibrated and raw IMU reports, distinct sample counts and gravity units, fresh camera status sidecars, and the systemd flags. `node --check web/gcs-sensors.js`, both MJPEG/JPEG JavaScript tests, and `git diff --check` passed. Desktop and phone rendering remain unchecked because headless Edge did not expose its debugging endpoint and the computer-use browser host was unavailable. [ZED and HTTP tests](tests/test_gcs_camera.py) · [OAK tests](tests/test_oak_preview.py) · [Unit flags](tests/test_deploy_units.py)

- **Merge working tree (`bfe4c3d` + `10055d1`).** The combined recorder tests cover 20 Hz polling, ACK-only deduplication, warning and reason changes, the 0.5 s heartbeat, and Uno capture time and provenance. `git diff --check` passed. Python discovery is pending because the local sandbox denied access to the installed Python. [Recorder tests](tests/test_gcs_experiments.py) · [Fake serial tests](tests/test_uno_monitor.py)
- **Uno monitor, run `uno-monitor-windows-20261204`:** Both Python discovery commands passed 303 tests. Fake serial verified neutral-only monitor frames, separate Pilot and Uno state, retry and reconnect, STOP and close before opening the drive link, and live motor and safety observations with monitor provenance. The JavaScript readout check passed for monitor, drive, and disconnected states. Desktop and phone layout and real Uno reset, PWM, and watchdog behavior remain pending. [Fake serial tests](tests/test_uno_monitor.py)
- Offline run `rates-servo-windows-20261204` on the working tree based on `849f4f8` passed 302 tests with both Python discovery commands. The tests cover ZED fallback and reported fps, rate flag wiring, UBX command bytes and binary filtering, 20 Hz motor and safety polling with deduplication, and Servo text with the existing API and binding keys. The two Node camera browser tests passed. Desktop and phone rendering remains unchecked because sandboxed Edge could not start its renderer and the computer-use browser host was unavailable. Bench checks remain for both ZEDs on the shared USB hub, OAK rates, GPS rate acceptance and traffic, and live Uno cadence.
- `python -m unittest discover -s tests` passed 295 tests on the Windows laptop at `152da2c`.
- **Local mock check:** run `python server.py --simulate --simulation-only` on 127.0.0.1:8099. All tabs rendered with no page scroll at 1440×900 and at a 375×812 phone. Inter and JetBrains Mono loaded. `/mobile` redirected to `/#pilot`. An Automation plan, start and stop worked through the page origin with `motor_output: false`, while Pilot stayed disarmed with PWM 0/0. The restyle agent also captured 24 screenshots: 6 tabs at 4 sizes, with no box-shadows, gradients, blur or pill shapes.
- **Jetson, after the MAXN reboot:**
  - Power and boot: hostname `roboat`, `NV Power Mode: MAXN`, 12 cores at 2.2016 GHz, no failed units, boot 23.7 s.
  - Services active: `roboat-live`, `roboat-propulsion-lab`, `roboat-oak-preview`, `roboat-max-clocks`, `roboat-https-443`, `avahi-daemon`, `tailscaled`, `NetworkManager`.
  - Pilot: Simulation, disarmed, PWM 0/0. `/api/arm` without the password returned 401.
  - From a hotspot client (the laptop), with the new CA: `https://roboat.local/`, `/api/gcs/health`, `/api/gcs/cameras` and `/api/gcs/automation/state` returned 200, and a foreign Host header returned 403.
  - Resolution: a raw mDNS query on the hotspot returned only `10.42.43.1`.
- **Not verified:** a phone on the hotspot, real camera rates, OAK depth, GPS, and serial STOP on an actual service stop with the Uno in Real time.
