# GPS-free autonomy

The local mission controller starts at the dock with position (0, 0) and heading 0°. Positive x is right of the start heading. Positive y is forward from the dock. The controller consumes ZED yaw, optional relative magnetic heading, the perception process's `boat_map`, and applied propulsion feedback. The GPS-free flag is required. The mission rejects input record kinds outside those four, including GNSS and geographic poses. Go to point is still available separately for practice.

## Estimate and course memory

The ZED sidecar writes a rolling `zed1-yaw.json` or `zed2-yaw.json` alongside its dashboard windows. It retains each distinct raw report for 0.65 s and publishes the buffer at 20 Hz, independently of the dashboard setting. Pilot deduplicates by stream and sequence, integrates at the device sample interval, and uses host capture time to align the map. The heading is bound to one camera stream per mission. A missing sample sequence, a gap over 0.15 s, or a stream restart invalidates the estimate. If enabled, a calibration for that camera gives a small correction relative to its heading at launch using the local magnetic reference.

The thrust table interpolates speed from signed, applied PWM. A recent pose history lets the estimator position each map in the local frame at its timestamp. Course memory matches buoys of the same color within 1.15 m, averages positions, and confirms a track after three distinct snapshots. Re-observing confirmed buoys corrects translation. The dock and confirmed tracks persist for the run, including on the return leg. Perception validity is checked against the capture time. An empty valid map allows bounded search or navigation from memory. With a map over 0.5 s old or a gyro sample over 0.25 s old, Pilot requests neutral.

Gate aims at the midpoint of a red/green pair and then 3 m along the gate normal. It checks approach, aperture and stern clearance with the reported hull dimensions. Slalom approaches each buoy on its configured side, checks the hull's lateral envelope as it passes, and clears the stern before turning to the next buoy. The mission can use a heading for a timed transition or target a point on that heading at a configured distance. If the next marker is out of view, it follows an expanding square search with reduced forward thrust. Task and mission time limits bound the search. Return follows the configured corridor to the stored dock origin. The dock success radius measures the center of the boat. Dock contact, mooring and recovery are separate water checks.

## Configuration

| File | What to set |
| --- | --- |
| [autonomy-course.json](../config/autonomy-course.json) | Version, task order, colors, widths and gate exit distance, slalom heading and boat-side sequence, buoy radius, hull clearance allowance, transition legs, search spacing, thrust caps, timeouts, fallback and return waypoints. `starboard` means the boat passes to the right of the buoy along the configured slalom heading. Phase 5 behaviors are explicit skips. |
| [autonomy-speed.json](../config/autonomy-speed.json) | Versioned signed thrust lookup using nonnegative thrust/speed points. The bundled values reproduce the test harness hull. Fill from measured practice runs and mark `practice_measured`. |
| [roboat-hull-reported.json](../config/roboat-hull-reported.json) | Reported overall length and beam. The test harness and Gazebo collision box treat the hull as a centered rectangle. |

The bundled course is a simulation fixture. For water trials, survey and enter the course geometry, return corridor and buoy radii, and mark the course `practice_measured`. Pass field files to Pilot with `--mission-course` and `--mission-speed-table`. The live input paths are `--zed-imu-dir` and `--map-observations`. Bump the versions when values change. The practice task order and slalom sides are configurable. Confirm the competition course and applicable rules separately.

## Simulation

[Gazebo + VRX](gazebo.md) is the simulator. In Ground Control's **Simulation** mode, the mission reads Gazebo's ZED yaw windows (`imu/zed1-yaw.json`, `imu/zed2-yaw.json`) and the perception map that `--perception` writes from Gazebo's cameras (`boat-map.jsonl`), in the same formats as the boat's sidecars. Pilot sends its approved mixer output to Gazebo's thrusters. With no simulator connected, the mission sees no inputs and every output stays zero. Run seeded headless Gate, Slalom and full-course batches with the [acceptance runner](gazebo.md#acceptance-runner). The Gazebo world comes from `config/course-gazebo-practice.json`. Check that it matches the mission's `autonomy-course.json` before trusting results.

Fast regressions run in the unit suite without Gazebo. `tests/mission_harness.py` is a deterministic test double (kinematic hull, synthetic 400 Hz gyro and 10 Hz boat maps with field of view, range, noise, dropouts and false positives). It checks crossing side, stern clearance, contacts and return with 100 seeds per behavior. It is not a user-facing simulator.

```sh
python -m unittest discover -s tests -p "test_gps_free_mission.py" -v
python -m roboat.competition.scoring config/competition-2025-practice.json mission-evidence/RUN_ID.jsonl RUN_ID
```

The full course runs Gate → Slalom → Challenge 3 → Identify → Deploy → Launch → Recover → Return. Gate, Slalom and Return execute, and the other five tasks log a skip.

## Pilot API

The Automation tab has Go-to-point controls only, so operating the local mission uses the API. The four routes are under `/api/gcs/mission/`.

| Method and route | Request and result |
| --- | --- |
| `POST start` | Send JSON `{"gps_free": true}` and `X-Pilot-Lease`. The operator's neutral Pilot drive packets must already be flowing. Returns a run ID and `heartbeat_token`. Real time requires `"confirm_real_time": true` and both measured practice configs. |
| `POST heartbeat` | Send `{"heartbeat_token": "<token from start>"}` several times per second. Keep sending neutral Pilot drive packets separately. |
| `GET state` | Returns run, task, phase, local pose, mode, outcome, mixer targets and evidence filename when available. |
| `POST stop` | Uses the normal Pilot STOP path and disarms. |

Writes require `X-Pilot-Password` and use Go to point's Host/Origin checks, including its STOP exception for missing browser metadata. State uses the same Host check as Go to point. A 0.35 s operator-link lapse neutralizes the drive and ends the mission. At 60 s without drive packets Pilot disarms. The 1 s mission-heartbeat and 0.3 s guidance deadlines separately end the mission. STOP, lease loss, motor-link loss and manual input take priority. The same mixer applies the operator power, PWM, current budget, motor selection and trim. In Simulation that path drives Gazebo, and Pilot's applied output is the thrust feedback (`gazebo-mixer`).

Evidence goes to `mission-evidence/<run_id>.jsonl` under the Pilot state directory, or `--mission-evidence-dir`. Command records include run ID, timestamp, sequence, validity, software revision, local pose, requested command, mixer targets, and contributing source references and sequence ranges. Task records include starts, phases and outcomes. Gazebo acceptance runs record contact pairs from the simulator. Pilot records STOP and manual overrides and needs external contact evidence for live scoring. Automatic judge-event candidates are unconfirmed. The scorer summarizes the run and awards practice points only from confirmed judge events.

## Water and hardware checks pending

Measure the hull and reference-point offset, buoy radii and actual clearances. Check ZED yaw sign, bias, real capture cadence and clock alignment against the map, magnetic interference if enabled, and stereo ranges and latency on labeled lake video. Measure speed against applied PWM for the chosen motor configuration and water conditions. Then check physical neutral/STOP timing, lease loss and the kill switch under supervision. Use water trials to tune the course, verify return and docking, and establish the roadmap's 9 of 10 clean Gate → Slalom result with the actual hull and sensors.
