# Roboat

Purdue's autonomous boat for the AIMM ICC 2027 (course April 17, 2027; report April 2). A Jetson AGX Orin runs Pilot (`server.py`, the Ground Control web app at `https://roboat.local`) and the ROS 2 stack. An Arduino Uno (`BoatController/`) drives two Minn Kota motors through MD30C drivers, two ApisQueen U92 thrusters and a two-position servo. The boat navigates GPS-free in a local frame from cameras and the ZED gyro.

Claude Code is the only coding agent on this project (owner decision, 2026-12-07). Do not use Codex, its config or its review and dispatch skills.

## Every session

1. Run `/pickup`. It reads [PROGRESS.md](PROGRESS.md), which holds the current state and the exact next step, then only the docs that step needs.
2. Search narrowly and read only the files, diffs and logs the task needs. Open a doc from the map below when the task touches it. [HANDOFF_STATUS.md](HANDOFF_STATUS.md) is the long deploy and evidence record: read the section you need.
3. Run `/handoff` before you stop. It updates PROGRESS.md, and HANDOFF_STATUS.md when deploy state, a decision or a pending check changed.

## Rules

- **Evidence.** Verify behavior from code or a test, hardware claims from bench evidence, scoring claims from organizer sources. Report the actual commands and results. Claim a check passed only with evidence, and mark assumptions and pending checks.
- **Simulation is Gazebo + VRX only** ([guide](docs/gazebo.md)). There is no Python simulator. With Gazebo unreachable, Pilot's Simulation mode shows "No simulator connected" with zero output. Tests use small deterministic fakes under `tests/`.
- **Keep simulation, replay, scoring and research independent of live motor output.** Real time never drives Gazebo. Simulation never drives the Uno. Autonomy is only ever a Pilot drive source, under the lease, heartbeat and STOP rules.
- **Keep entry points stable:** `server.py`, `BoatController/BoatController.ino`, the ROS launch files and the topic contracts below.
- **Records.** Extend the shared record format for new sensors and mission evidence. Keep source, sequence, capture time, validity and software revision.
- **Rules files.** Scored eligibility and points live in a versioned rules file. Historical rules are practice inputs until the organizers confirm 2027.
- **Look.** Purdue black and gold, Inter for all text, tabular figures on readouts (bundled in `web/fonts`). Green, amber and red mean hardware state only. The shell stays locked to the viewport. Check desktop and phone.
- **Jetson.** Ask the owner before deploying, rebooting or installing anything on it. Deploy only through `deploy/install-gcs.sh` (below).
- **Git.** The owner works on `main`. A collaborator works on `claude` and merges through a pull request. The remote has a `claude` branch, so name session branches with dashes (`claude-topic`), never `claude/...`. Commit each verified change on its own. Keep run output and local artifacts out of commits.
- **One writer per checkout.** Use subagents or worktrees only when the owner asks.

## Commands

Linux laptop (Debian host). ROS 2 Jazzy, Gazebo Harmonic and VRX live in the `roboat-noble` distrobox (Ubuntu 24.04, NVIDIA passthrough); home, `/tmp` and the network are shared with the host.

```bash
python3 -m unittest discover -s tests                     # host: ROS and OpenCV tests skip
distrobox enter roboat-noble -- bash -c 'cd ~/Roboat && source deploy/ros-env.sh && python3 -m unittest discover -s tests'   # full suite, nothing skips
distrobox enter roboat-noble -- bash -c 'cd ~/Roboat && source deploy/ros-env.sh && python3 tests/ros_smoke.py'
git diff --check && bash -n deploy/*.sh
deploy/sim-session.sh [--headless] [--seed N]             # Gazebo + bridge + perception + Pilot at http://127.0.0.1:8080
pw=~/.config/roboat/sim-pilot-password                    # Simulation-only Pilot password, made on first use
python3 -m sim.gazebo.pilot_operator --password-file $pw drive --forward 0.5 --seconds 6
python3 -m sim.gazebo.pilot_operator --password-file $pw mission --timeout 300
deploy/sim-session.sh --jetson ADDR                       # split layout: Gazebo here, stack on the Jetson
```

The Uno compile (`arduino-cli compile --fqbn arduino:avr:uno BoatController`) and the JavaScript syntax checks run in CI (`.github/workflows/tests.yml`); neither tool is installed on the laptop. Run the unit tests before calling a change complete, and say which hardware checks remain unverified.

Deploy (owner's OK first): `git archive --format=tar.gz -o RELEASE.tgz COMMIT`, copy it to the Jetson, run `deploy/install-gcs.sh RELEASE.tgz COMMIT`, and roll back with `deploy/install-gcs.sh --rollback`.

## ROS topic contracts

Domain 42, local discovery (static peers for the split layout). Every top-level `roboat_msgs` message carries a header, run ID, source, sequence, validity and software revision. Detail: [docs/ros2.md](docs/ros2.md).

| Topic | Type | Who | QoS |
| --- | --- | --- | --- |
| `/roboat/sim/{zed_front,zed_rear}/left/image`, `/roboat/sim/oak/image` | `sensor_msgs/Image` | Gazebo bridge → perception | best-effort, depth 1 |
| `/roboat/sim/zed_front/imu` (boat: `/zed_front/zed_node/imu/data`) | `sensor_msgs/Imu` | → localization, autonomy | best-effort, 50 |
| `/roboat/boat_map` | `BoatMap` | perception → | reliable, 10 |
| `/roboat/local_state` | `LocalState` | localization → (20 Hz) | reliable, 10 |
| `/roboat/mission_status` | `MissionStatus` | autonomy → (10 Hz) | reliable, 10 |
| `/roboat/cmd_vel` | `VelocityCommand` | autonomy → Pilot | reliable, depth 1 |
| `/roboat/pilot_state` | `PilotState` | Pilot → (5 Hz) | reliable, 10 |
| `/roboat/provenance` | `ProvenanceEvent` | contract only, no publisher yet | reliable, 10 |

Boat maps are in `base_link` at the top-deck center: `ahead_m` is +X, `starboard_m` is −Y. Commands are forward surge and counterclockwise yaw rate, stamped with Unix wall time. Pilot accepts `/roboat/cmd_vel` only while armed, with no STOP, under an operator-started ROS drive (`drive_source == "ros"`).

## Fixed facts

- **Both MD30C motor drivers are fried** (December 2026). No motor, bench-drive or water tests until they are replaced. Work in Gazebo and on recordings.
- **Estimator limits:** the mission holds when position σ exceeds 2 m or heading σ exceeds 0.5 rad (`config/autonomy-course.json`); the EKF marks the estimate invalid at the same values (`config/ekf.json`).
- **Thrust scale:** a mission's thrust fraction is Minn Kota plus U92 PWM per side over 255 (`roboat/missions/runner.py`). The thrust table (`config/thrust-speed.json`, 1.8 m/s at 1.0) and the Gazebo drag (`config/course-gazebo-vehicle.json`) are placeholders until measured.
- **Jetson:** release `e042e29` (2026-12-05) is deployed. `~/roboat-gcs/current` is the live release. Tailscale name `roboat-jetson`.

## Where the detail lives

| Need | Read |
| --- | --- |
| Phases, scoring, timeline | [docs/aimm-2027-competition-plan.md](docs/aimm-2027-competition-plan.md) §5 and §8 |
| Acceptance criteria per milestone | [docs/software-plan.md](docs/software-plan.md) |
| Gazebo, VRX, split layout with the Jetson | [docs/gazebo.md](docs/gazebo.md) |
| ROS packages and topics | [docs/ros2.md](docs/ros2.md) |
| Local navigation and the mission runner | [docs/autonomy.md](docs/autonomy.md) |
| Buoy detection, recording and labeling | [docs/perception.md](docs/perception.md) |
| Pilot, Ground Control, safety | [docs/ground-control.md](docs/ground-control.md) |
| Deploy record, rollback, open boat checks | [HANDOFF_STATUS.md](HANDOFF_STATUS.md) |
| Dated decisions and evidence | [docs/development-handoff.md](docs/development-handoff.md) |
| Git workflow for two computers | [docs/solo-development.md](docs/solo-development.md) |
