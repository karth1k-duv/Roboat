# GPS-free autonomy

The local mission controller starts at the dock with position (0, 0) and heading 0°. Positive x is right of the start heading. Positive y is forward from the dock. The controller consumes ZED yaw, optional relative magnetic heading, the perception process's `boat_map`, and applied propulsion feedback. The GPS-free flag is required. The mission rejects input record kinds outside those four, including GNSS and geographic poses. Go to point is still available separately for practice.

## Estimate and course memory

The ZED sidecar writes a rolling `zed1-yaw.json` or `zed2-yaw.json` alongside its dashboard windows. It retains each distinct raw report for 0.65 s and publishes the buffer at 20 Hz, independently of the dashboard setting. Pilot deduplicates by stream and sequence, integrates at the device sample interval, and uses host capture time to align the map. The heading is bound to one camera stream per mission. A missing sample sequence, a gap over 0.15 s, or a stream restart invalidates the estimate. If enabled, a calibration for that camera gives a small correction relative to its heading at launch using the local magnetic reference.

The estimate is the [local EKF](localization-ekf.md#mission-integration): it predicts with every gyro sample and the thrust model in `config/thrust-speed.json`, fused at capture time with rewinds for late maps. Course memory matches buoys of the same color within `association_gate_m` (1.15 m), averages a track's first ten sightings and then freezes it, and confirms it after three distinct snapshots. Re-observing a confirmed buoy is a range/bearing EKF update, once per camera frame. The dock and confirmed tracks persist for the run, including on the return leg. Perception validity is checked against the capture time. An empty valid map allows bounded search or navigation from memory. With a map over 0.5 s old or a gyro sample over 0.25 s old, Pilot requests neutral.

Behaviors use the estimator's uncertainty. When the EKF reports its own estimate invalid (no position correction for 12 s, or 1-sigma above 2 m or 0.5 rad) the mission caps thrust at `estimator_slow_thrust`. Above `estimator_hold_position_sigma_m` (3 m) or `estimator_hold_heading_sigma_rad` (0.8 rad) it holds neutral, and Pilot's existing validity check neutralizes too. Maps keep updating the estimate during a hold.

Gate aims at the midpoint of a red/green pair and then 3 m along the gate normal. It checks approach, aperture and stern clearance with the reported hull dimensions. Slalom approaches each buoy on its configured side, checks the hull's lateral envelope as it passes, and clears the stern before turning to the next buoy. The mission can use a heading for a timed transition or target a point on that heading at a configured distance. If the next marker is out of view, it follows an expanding square search with reduced forward thrust. Every state is bounded: tasks by `timeout_s`, search by `search_timeout_s`, holds for fresh or certain inputs by `input_hold_timeout_s` (then the task fallback), and the run by `mission_timeout_s`. The mission is advanced by a fixed-rate caller and never sleeps or blocks in its tick. Hold and slow messages are logged at most every 5 s; full-rate data goes to the evidence records. Return follows the configured corridor to the stored dock origin. The dock success radius measures the center of the boat. Dock contact, mooring and recovery are separate water checks.

## Configuration

| File | What to set |
| --- | --- |
| [autonomy-course.json](../config/autonomy-course.json) | Version, task order, colors, widths and gate exit distance, slalom heading and boat-side sequence, buoy radius, hull clearance allowance, transition legs, search spacing and timeout, thrust caps, association distance, estimator slow/hold limits, hold and mission timeouts, fallback and return waypoints. The newer top-level keys are optional in field files and default to the bundled values. `starboard` means the boat passes to the right of the buoy along the configured slalom heading. Phase 5 behaviors are explicit skips. |
| [autonomy-speed.json](../config/autonomy-speed.json) | Versioned forward thrust/speed points and the calibration flag. Real time requires `practice_measured` here and in `thrust-speed.json`; Pilot reports the combined flag. |
| [thrust-speed.json](../config/thrust-speed.json) | The estimator's signed thrust-to-surge table and lag, and the allocation layer's inverse. The bundled values reproduce the offline test hull. |
| [guidance.json](../config/guidance.json) | Heading controller gains, derivative low-pass, speed shaping, Go-to-point limits and the allocation model (yaw rate at full differential, deadbands). |
| [ekf.json](../config/ekf.json) | Estimator noise, gates and validity limits. See the [EKF guide](localization-ekf.md). |
| [roboat-hull-reported.json](../config/roboat-hull-reported.json) | Reported overall length and beam. The simulator treats the hull as a centered rectangle. |

The bundled course is a simulation fixture. For water trials, survey and enter the course geometry, return corridor and buoy radii, and mark the course `practice_measured`. Pass field files to Pilot with `--mission-course` and `--mission-speed-table`. The live input paths are `--zed-imu-dir` and `--map-observations`. Bump the versions when values change. **Settings → Autonomy, Guidance and EKF** edit the same values without changing the files: fields marked live (thrust caps, estimator limits, controller gains) apply within about a second during a mission, and the rest wait for the next mission. Task fields apply only to the course with the bundled `course_id`; top-level overrides apply to any course. The practice task order and slalom sides are configurable. Confirm the competition course and applicable rules separately.

## Software simulation

The standalone simulator uses the existing virtual hull motion model and [course clearance checks](../roboat/simulation/course.py). It feeds the same mission and estimator interfaces as Pilot, with 400 Hz synthetic gyro and 10 Hz boat maps. The camera model has finite field of view and range, noise, whole-frame and per-marker dropouts, and occasional false positives. Seeds vary start pose, lateral current and observations. The harness uses ground truth to check the actual crossing side, stern clearance, hull contact and return to the vicinity of the start.

```sh
python -m roboat.simulation.autonomy --scenario full --seed 0 --revision YOUR_GIT_SHA --evidence mission-0.jsonl
python -m roboat.simulation.autonomy --scenario gate --count 100
python -m roboat.simulation.autonomy --scenario slalom --count 100
python -m roboat.simulation.autonomy --scenario full --count 100 --workers 8
python -m roboat.competition.scoring config/competition-2025-practice.json mission-0.jsonl phase3-4-full-0
```

The full fixture runs Gate → Slalom → Challenge 3 → Identify → Deploy → Launch → Recover → Return. Gate, Slalom and Return execute, and the other five tasks log a skip. The standalone simulator applies commands to the virtual hull in-process. It uses the repository tuning only, so results do not depend on a local `tuning.json`. With the EKF (2026-12-06, seeds 0–99, repository defaults): Gate 100/100 (minimum clearance 1.163 m), Slalom 100/100 (0.768 m), full course 100/100 including return within 1.25 m of the start (0.739 m), no contacts. The unit tests run the same 300 seeds in parallel processes, and a same-seed determinism check.

## Planner output and allocation

Guidance turns a heading error into a body-velocity request: surge in m/s and yaw rate in rad/s (REP 103, counterclockwise positive). The derivative term acts on a low-passed error (`derivative_filter_s`). [allocation.py](../roboat/autonomy/allocation.py) is the one place that maps that request to Pilot's forward/turn fractions (inverting the thrust table, with deadbands) and to PWM pairs through `drive_math.mix`, including split mode (U92s drive, Minn Kotas steer). Mission commands carry both the fractions and the velocity request, and evidence records both. The offline harness and the ROS autonomy node use the allocation module. Pilot's own `_apply_drive` still has the same split logic inline and should call `allocate()` when `server.py` is next edited.

## Pilot API

The Automation tab has dedicated virtual-waypoint and Go-to-point controls, so operating the local mission uses the API. The four routes are under `/api/gcs/mission/`.

| Method and route | Request and result |
| --- | --- |
| `POST start` | Send JSON `{"gps_free": true}` and `X-Pilot-Lease`. The operator's neutral Pilot drive packets must already be flowing. Returns a run ID and `heartbeat_token`. Real time requires `"confirm_real_time": true` and both measured practice configs. |
| `POST heartbeat` | Send `{"heartbeat_token": "<token from start>"}` several times per second. Keep sending neutral Pilot drive packets separately. |
| `GET state` | Returns run, task, phase, local pose, mode, outcome, mixer targets and evidence filename when available. |
| `POST stop` | Uses the normal Pilot STOP path and disarms. |

Writes require `X-Pilot-Password` and use Go to point's Host/Origin checks, including its STOP exception for missing browser metadata. State uses the same Host check as Go to point. A 0.35 s operator-link lapse neutralizes the drive and ends the mission. At 60 s without drive packets Pilot disarms. The 1 s mission-heartbeat and 0.3 s guidance deadlines separately end the mission. STOP, lease loss, motor-link loss and manual input take priority. The same mixer applies the operator power, PWM, current budget, motor selection and trim. Simulation feeds virtual feedback through that path.

Evidence goes to `mission-evidence/<run_id>.jsonl` under the Pilot state directory, or `--mission-evidence-dir`. Command records include run ID, timestamp, sequence, validity, software revision, local pose, requested command, mixer targets, and contributing source references and sequence ranges. Task records include starts, phases and outcomes. The simulator records contacts from hull geometry. Pilot records STOP and manual overrides and needs external contact evidence for live scoring. Automatic judge-event candidates are unconfirmed. The scorer summarizes the run and awards practice points only from confirmed judge events.

## Water and hardware checks pending

Measure the hull and reference-point offset, buoy radii and actual clearances. Check ZED yaw sign, bias, real capture cadence and clock alignment against the map, magnetic interference if enabled, and stereo ranges and latency on labeled lake video. Measure speed against applied PWM for the chosen motor configuration and water conditions. Then check physical neutral/STOP timing, lease loss and the kill switch under supervision. Use water trials to tune the course, verify return and docking, and establish the roadmap's 9 of 10 clean Gate → Slalom result with the actual hull and sensors.
