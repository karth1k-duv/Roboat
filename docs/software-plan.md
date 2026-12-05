# Roboat 2027 software plan

Use this plan when adding or reviewing Roboat code. The phase order for the 2027 season (buoy detection next, then local navigation, the mission runner, task behaviors and the IR profile) is in the [AIMM 2027 game plan](aimm-2027-competition-plan.md#5-software-roadmap). Complete each milestone through the regular entry points, exercise failure cases without hardware, and record the hardware, dataset, and rule checks separately.

The [offline simulation guide](offline-simulation.md) documents the Gate and Slalom simulator, dock receiver, ROS replay, and disconnected Launch fixture. The [competition requirements and inventory](competition-requirements.md) describe where evidence comes from and what still needs bench or organizer review.

## Delivery order

| Milestone | Code and acceptance evidence |
| --- | --- |
| Pilot and bench servo | Browser, Jetson serial bridge, and Uno share a one-move arm. STOP, heartbeat timeout, and reconnect invalidate it. Verify all existing gate regressions and bench-test the detached D9 servo with propulsion power off. |
| Pilot Wi-Fi controller access | Serve the same pilot sessions and controls over trusted HTTPS on the private Jetson hotspot. Check for an Xbox input in Simulation with the SSH tunnel closed. |
| Boat-relative dashboard map | Plot the simulated gate buoys relative to the bow. In Real time, plot only recent, valid snapshots from the perception process. Keep the map independent of command output. |
| Core contracts and CI | Keep the current pilot and gate entry points. Add shared observation types, versioned configuration where rules or calibration vary, typed event recording, replay, and hardware-independent tests. |
| Sensor acquisition | Inventory exact devices, JetPack and SDK versions, and mounting and calibration data. Record both ZED streams independently, then available GPS, IMU, LiDAR, and radar. Record capture time, sequence and validity. Measure dropped observations and one-hour recording stability. |
| Localization | Replay SVO recordings through ZED positional tracking. Compare camera poses and calibrated gyro heading in offline ROS 2, then validate camera-to-hull geometry and a shared clock. Survey the GPS origin, verify outdoor fixes, and record tracking loss and relocalization evidence before using the estimate on the boat. See the [localization guide](localization.md). |
| GPS-free local navigation and mission (Phases 3 and 4) | **Software verified.** Use raw ZED gyro, applied thrust and remembered boat-map landmarks for Gate, Slalom and Return. Run the configured task sequence through the Pilot drive-source interlocks. Contact-free seeded regressions and evidence replay are complete. Measured calibration and supervised water verification remain. See the [autonomy guide](autonomy.md). |
| Propulsion Lab | Record supervised trials with GPS ground speed, requested and applied PWM, optional ZED IMU, and future per-asset electrical data. Replay sealed runs and compare matched configurations. Verify that sensor or recorder failures leave Pilot STOP responsive. See the [Propulsion Lab guide](propulsion-testing.md). |
| Ground Control | Serve Pilot, Testing, Sensors, Logs, and Settings at one address. Use independent acquisition and recording, authenticated run access, shared camera previews, and offline GPS track and map display. Verify tab changes send neutral without disarming, a 0.35 s link lapse holds all motors at zero, and 60 s without packets disarms. See the [Ground Control guide](ground-control.md). |
| ESP32 and perception | Validate and record environmental packets with reconnect handling. Build labeled recordings of red, green, purple, orange, yellow, blue, zebra, and background across glare, waves, occlusion, and light conditions. Compare OpenCV and a small learned classifier on held-out runs with precision, recall, false detections, and latency. Recording, labeling, replay and tuning: [perception guide](perception.md). |
| Competition tracking and replay | Keep scoring rules versioned and configurable. Capture eligible points and penalties, recoverable evidence, timing and software version. Replay exactly what a test used. Integrate only measured results into the dashboard and technical report. |
| Integration and review | Complete challenge fixtures, sensor fault checks, replay of representative failures, and faculty-reviewed hardware acceptance. Record reviewed competition configuration, build version, and operator instructions. |

## Ownership and data flow

| Area | Boundary |
| --- | --- |
| `BoatController/` | Uno propulsion outputs, servo pulse limits, and serial watchdogs. |
| `server.py`, `actuator.py`, `web/` | Pilot sessions, serial bridge, actuator authorization, input bindings, and dashboard. |
| `gate.py` | Simulation entry point until a tested package migration preserves its callers. |
| `roboat/sensors/`, `roboat/core/` | Device-specific readers publish timestamped, unit-labeled observations. Treat missing data as missing and track sensor health separately. |
| `roboat/perception/`, `roboat/research/` | Recorded imagery, calibration, classification and offline AprilTag experiments. |
| `roboat/simulation/`, `roboat/missions/` | Synthetic or replayed observations, challenge state, and test results. |
| `roboat/competition/`, `roboat/telemetry/` | Rules, evidence, results, recording, and health. Replay consumes the same record format the recorder emits. |
| `firmware/esp32_sensor/`, `config/`, `datasets/` | Environmental hardware code, versioned settings, and dataset manifests. Introduce each directory with its first working component. |

Keep simulated courses isolated from serial propulsion. Use Python and the existing JavaScript app as defaults. Introduce C++, ROS 2, or TensorRT when the Jetson configuration and measured latency justify them. Keep camera and research dependencies optional for pilot and CI use.

## Boat-relative dashboard map

The live map reads the latest shared JSONL record with `kind` set to `boat_map`. Use Unix seconds for `capture_seconds` in this feed. Set `valid` only after ranging and transforming observations into the boat frame. Positive `starboard_m` is to the right of the boat and positive `ahead_m` is forward. The origin is the boat center. The perception process publishes every snapshot, including an empty object list when appropriate, and replaces the file atomically.

```json
{"schema_version":1,"run_id":"lake-test","source":"bow-perception","sequence":1,"capture_seconds":1796227200.0,"revision":"example","kind":"boat_map","valid":true,"data":{"objects":[{"kind":"buoy","label":"Green buoy","starboard_m":-2.0,"ahead_m":6.0},{"kind":"drop_zone","label":"Sensor drop zone","starboard_m":3.0,"ahead_m":8.0}]}}
```

Supported marker kinds are `buoy`, `drop_zone`, and `drop_off`. For a previously recorded sensor drop-off, reproject its position using a current boat pose and publish it in the current snapshot. The dashboard expires live snapshots after two seconds and clears their markers when the feed goes stale. This view is local to the boat. Course-scale history requires a shared world pose and recorded observations.

Record and replay a deterministic gate trial without starting the pilot service. Use the checkout's Git revision for a reproducible record.

```sh
python -m roboat.simulation.gate_log record gate.jsonl --run-id gate-practice-01 --revision YOUR_GIT_SHA
python -m roboat.simulation.gate_log replay gate.jsonl
```

## Challenge modules

| Challenge | Software acceptance |
| --- | --- |
| 1 — Gate | Regression replay covers missing pairs, narrow gates, and full hull clearance. |
| 2 — Dodge | Simulated buoy course, clearance annotations, and recorded contact events. |
| 3 — Evade | Judge-event entry and mock scoring. |
| 4 — Identify | Configurable purple, orange, yellow, or blue selection and held-out classification results. |
| 5 — Deploy | Environmental sensor readiness and simulated deployment status. |
| 6 — Launch | Disconnected mock and inspection status. |
| 7 — Recover | Case-recognition dataset and simulated collection status. |
| 8 — Receive | Validated ESP32 readings and a judge-facing display with sensor health. |
| 9 — Return | Finish-event recording and simulation replay. |

## Evidence and scoring

Track base completion, autonomy, GPS-agnostic and IR/radar guidance, transitions, random color, individual gate time, overall timing, buoy contact, remote intervention, and waterline validation. For each event retain run ID, task, timestamp, origin, validity, Git revision, and evidence or judge confirmation. Store raw times and compare rule-defined totals separately from provisional estimates. AIMM confirmed the published scoresheet and score log for 2027. Confirm eligibility, award combinations, and retry policy with the organizers before using a 2027 rules file. [AIMM competition plan](aimm-2027-competition-plan.md#organizer-decisions-pending) · [AIMM rules and documents](https://www.trine.edu/innovation-one/aimm/rules.aspx)

The included [2025 practice scoring file](../config/competition-2025-practice.json) provides a bonus and penalty subtotal for confirmed events. It excludes base task points and the overall time award. Judge events use `kind: "judge_event"` and a payload with `event_id`, `event`, `task`, and `confirmed`. Give each award or penalty a stable event ID so repeated records cannot count twice. Use `null` for a run-wide event such as waterline validation. An example JSONL row follows.

```json
{"schema_version":1,"run_id":"practice-01","source":"judge-log","sequence":1,"capture_seconds":12.5,"revision":"replace-with-git-sha","kind":"judge_event","valid":true,"data":{"event_id":"gate-1","event":"task_autonomous","task":1,"confirmed":true}}
```

```sh
python -m roboat.competition.scoring config/competition-2025-practice.json run.jsonl practice-01
```

Initial engineering targets are 98% held-out four-color accuracy, 99% valid acquisition in controlled tests, 99% ESP32 delivery on the bench, and one hour of uninterrupted recording. Report actual measurement conditions and results alongside these targets.

## Review and deployment

Keep the default branch deployable. Put independent work into small reviewable changes with a summary, test commands and results, known limitations, configuration changes, and bench dependencies. Run hardware-free tests with `python -m unittest discover -s tests -v`. Give real hardware runs and prerecorded datasets independent identifiers so another team member can reproduce each result.
