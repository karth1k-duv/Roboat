# Roboat progress

The short handoff between Claude sessions: the current state, the blockers and the exact next step, then a log of recent sessions, newest first. `/handoff` rewrites the top and adds a log entry; keep the file under about 80 lines and move older entries to [docs/development-handoff.md](docs/development-handoff.md). Deploy records, rollback and boat-check evidence stay in [HANDOFF_STATUS.md](HANDOFF_STATUS.md).

## State (2026-12-07)

- **Code:** `main` on GitHub has everything below. The Jetson still runs release `e042e29` (2026-12-05); nothing from 2026-12-07 is deployed there.
- **Laptop:** the Linux laptop (Debian host, `roboat-noble` distrobox) is the workstation for Gazebo + VRX, ROS 2 Jazzy and Ground Control in the browser. Gazebo renders on the RTX 5060 at real-time factor 1.00.
- **Phases** (plan: [competition plan §5](docs/aimm-2027-competition-plan.md#5-software-roadmap)):

| Phase | Status |
| --- | --- |
| 1 Ground Control and safety | Done in software and deployed (`e042e29`). Water checks are listed in HANDOFF_STATUS.md and wait on the motor drivers. |
| 2 Buoy detection | Pipeline, replay and ROS node exist and run in Gazebo. Acceptance (98 % held-out color accuracy, range error under 10 % from 2 to 15 m) is unmeasured: no labeled real buoy video yet. |
| 3 Local navigation | The slalom weaves parallel to the buoy line and the gate is driven by pursuit, without stopping. Seeded harness, seeds 0–299: gate, slalom and full mission each 300/300, zero contacts (gate 14.9 s, slalom 48.7 s). |
| 4 Mission runner | Ten seeded Gazebo missions scored against truth: 10/10, zero contacts, 142.8 s mean (gate 15 s, slalom 57 s, return 70 s), 0.51 m mean from the dock. Not yet: the ROS autonomy path end to end, applied PWM in the estimator, network-drop checks. |

## Blockers

- Both MD30C motor drivers are fried: no motor, bench-drive or water checks until they are replaced.
- No recorded and labeled buoy video, so Phase 2 acceptance cannot be measured.
- The Jetson's clock is not synced, which the split Gazebo layout needs ([docs/gazebo.md](docs/gazebo.md#laptop-hosts-gazebo-and-the-jetson-runs-the-stack)).

## Next step

Run the full mission through the ROS autonomy node and Pilot's command gate in Gazebo (`bringup.launch.py use_sim:=true enable_localization:=true enable_autonomy:=true`, then a ROS drive in Pilot), and fix what differs from the in-process runner. Before that, publish the applied PWM in `PilotState` (`int16[2] applied_pwm`, `float64 applied_capture_seconds`) so the autonomy and localization nodes predict from what the motors got, not the command; rebuild `roboat_msgs` in the container and update [docs/ros2.md](docs/ros2.md).

After that: the heading drift (2–7° in Gazebo, because the gyro bias is learned only on the return leg and the heading sigma is overconfident; try a stationary bias calibration before the start, then EKF-SLAM with landmark states), EKF timing on the Jetson, a Label tab in Ground Control, and network-drop checks in Gazebo.

## Log

### 2026-12-07 · Gazebo batches scored; slalom weave and speed

- `sim.gazebo.mission_batch` runs seeded Gazebo missions and scores them against truth (`88a6934`). First batch: 7/10, 228 s; seeds 3 and 5 aborted at the slalom staging angle, seed 8 lost the estimate on a gyro gap.
- The slalom now weaves on a half-cosine path beside each buoy and commits the next buoy while passing; the gate uses pursuit; tasks have their own cruise thrust; Return follows a lane beside the mapped slalom line; Search no longer backtracks into mapped buoys (`b9ae7f9`, `e679308`, `ac3a252`, `dcfb0e0`, `17109b3`).
- Second batch: 10/10, zero contacts, 142.8 s mean, minimum clearance 0.72 m. Estimate error up to 2.3 m and 4.2°: heading drift from a late-learned gyro bias is the next estimator fix (bearing-space association was tried and reverted).
- Tests: host 773 OK (35 skipped), container 773 OK.

### 2026-12-07 · Estimator matched to Gazebo; first full Gazebo mission

- Root causes of the slalom abort and multi-meter estimate errors, each checked against Gazebo truth: the EKF thrust lag was 0.1 s (hull 0.92 s); gyro noise was several times the ZED 2i datasheet, so buoy bearings bent the heading; buoy range sigma was fixed while Gazebo stereo error grows with range squared (0.24 m at 10 m, 1 m at 16 m). Fixed in `config/ekf.json`, `config/thrust-speed.json` and `course_memory.py` (range-weighted tracks, merging). Slalom targets need five sightings on the buoy line.
- The seeded harness now models the hull lags, gyro noise and bias, and range-squared stereo noise, and scores the estimate against truth. Gazebo's ZED IMUs add gyro noise and bias.
- Gazebo: Gate → Slalom → Return complete in 228 s, 0.7 m from the dock, estimate error median 0.2–0.4 m, max 0.8 m (was 5.6 m).
- Possible fix for random "Gazebo disconnected" stops: the link reader rejected a status stamped just after its clock.
- Tests: host 761 OK (35 skipped), container 761 OK, ROS smoke OK. Commits `f9ffa2c`, `a3420f1`.

### 2026-12-07 · Linux workstation, Gazebo in real time, Jetson split layout

- Installed ROS 2 Jazzy, Gazebo Harmonic 8.15 and VRX (`7609d1b`) in the `roboat-noble` distrobox (`deploy/sim-distrobox.sh`, `deploy/install-ros-jazzy.sh`). One command runs a session: `deploy/sim-session.sh`.
- Fixed from Gazebo runs: hull drag now matches the mission's thrust scale (linear 8.1, angular 2.05); the blue buoy hue starts at 103 so VRX water stops reading as blue; Pilot no longer aborts with status 134 when stopped with the ROS bridge on.
- Split layout ready to apply: `sim-session.sh --jetson ADDR` on the laptop, `deploy/write-ros-env.sh` and the opt-in `roboat-gazebo-client` service on the Jetson. Verified on one machine only.
- Claude Code is now the only coding agent; `.codex/` was removed and CLAUDE.md holds the rules.
- Tests: host 758 OK (35 skipped), container 758 OK with no skips, `tests/ros_smoke.py` OK.
- GitHub CI is green on `08a8bfb` (unit tests, ROS smoke, Uno compile). It had failed on every `main` push since at least 2026-12-05; the unit tests now run on Python 3.12, the Jetson's version.
- Review: [Phase 1–4 readiness](https://claude.ai/artifact/RGDKMsxZSs7PfuGZg4bxBe). Not ready to move on yet: Phase 2 has no measured numbers, and Phases 3–4 still need a full Gazebo pass.
