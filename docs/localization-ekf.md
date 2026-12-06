# GPS-free local state

`LocalEKF` tracks `[x_m, y_m, heading_rad, surge_speed_mps, gyro_yaw_bias_radps]`. The start pose is the origin and zero heading, X points forward at the start, and Y points left. Yaw and yaw rate are positive counterclockwise viewed from above. Heading wraps to `[-pi, pi)`. Surge is signed along the boat's current forward axis.

## Prediction and correction

Call `initialize(capture_seconds)` at the start pose. Optional initial surge and gyro bias default to zero. Call `predict(capture_seconds, gyro_yaw_rate_radps, thrust_fraction)` once per gyro sample with the effective signed thrust over the interval. The model subtracts the estimated bias from the gyro rate, uses the midpoint heading for displacement, and integrates a first-order surge response toward the piecewise-linear thrust table. Bias follows a random walk. Process covariance adds each configured variance rate multiplied by elapsed seconds.

After advancing to a measurement's capture epoch, call any applicable update. Updates return `True` only when accepted.

- `update_buoy(..., starboard_m=..., ahead_m=..., landmark_m=(x, y))` converts the horizontal boat-map coordinates to range and CCW bearing with `hypot(starboard, ahead)` and `atan2(-starboard, ahead)`. `update_boat_map_buoy(record, index, landmark_m=(x, y))` is a convenience adapter for a time-aligned `boat_map` record. Course memory provides the association and landmark position. Optional `landmark_sigma_m` is the landmark's isotropic 1-sigma. It is added to the measurement noise through the landmark Jacobian (the negative of the position columns), so a mapped buoy that shares earlier pose errors does not make the covariance overconfident. Use established landmarks and avoid correcting with a landmark just computed from the same observation and pose.
- `update_heading(capture_seconds, heading_rad)` expects a calibrated compass in the same frame, with the start heading already subtracted. `update_speed(capture_seconds, surge_speed_mps)` expects signed surge through the water.

Range/bearing, heading and speed each have a squared Mahalanobis gate. Bearing and heading residuals wrap before gating. Covariance uses Joseph form after corrections, is symmetrized after each step, and is checked by Cholesky factorization before the posterior is saved. An arithmetic failure raises `ArithmeticError` and leaves the preceding posterior intact.

## Mission integration

`roboat.localization.local_state.LocalState` is the adapter the mission, Pilot and the ROS nodes use. Its public API is unchanged (`pose`, `pose_at`, `speed_mps`, `thrust`, `last`, `lost`, `valid`, `gyro`, `magnetometer`) and it converts between the mission frame (x right, y forward, clockwise degrees) and the EKF frame.

- **Gyro at full rate.** Every distinct `zed_yaw` sample is one prediction with the trapezoidal rate of its interval, after the existing stream, sequence and gap checks. The filter epoch advances on the device clock and is re-anchored to host capture time when they differ by more than 50 ms. Records are clockwise-positive degrees per second, so the adapter negates and converts them.
- **Thrust model.** `set_thrust(fraction, capture)` records applied thrust from Pilot's mixer feedback with its capture time. Each prediction interval uses the thrust in effect at its start.
- **Capture-time alignment.** The adapter keeps a checkpoint after every gyro sample for 1 s. A measurement older than the newest sample restores the checkpoint before its capture time, splits the interval there, applies the update and replays the later samples. A late thrust record replays the same way. A measurement newer than the newest sample waits for the gyro. A measurement older than the window is counted as `late` and dropped.
- **Buoy re-observations.** Course memory associates detections by color within `association_gate_m`. Only confirmed tracks (three sightings) correct the EKF, each once per camera frame: the key is the buoy and the contributing `(camera, sequence)` inputs, or the map record when inputs are absent, so a republished frame counts as a `duplicate`. A single-camera object uses that camera's capture time. A track averages its first ten sightings and then freezes; re-estimating landmarks from the current pose let map and pose drift together. Its `landmark_sigma_m` is the mean estimator position variance over those sightings plus the range variance divided by the sightings.
- **Magnetometer.** Optional. The first reading within 0.25 s of launch sets the zero, and later readings are relative heading updates gated by the EKF.
- **Validity for behaviors.** `status(now)` reports `fresh` (gyro current, filter running), the EKF's own `valid`, and `hold` when the position or heading 1-sigma exceeds the mission's hold limits (`estimator_hold_position_sigma_m`, `estimator_hold_heading_sigma_rad`). `slow` means fresh, not held, but EKF-invalid. `valid(now)` is `not hold`, so Pilot neutralizes on hold through the existing check. Boat maps are ingested whenever the gyro is fresh, because re-observations are how an uncertain estimate recovers.
- **Failure.** An `ArithmeticError` or out-of-order prediction marks the estimator lost with a reason, and the mission aborts as before.

## Version 1 defaults

| Setting | Starting value |
| --- | --- |
| Start 1-sigma | 0.20 m on each axis, 0.08 rad heading, 0.20 m/s surge, 0.01 rad/s bias |
| Process standard deviations per square root second | 0.035 m on each axis, 0.016 rad yaw from gyro noise, 0.12 m/s surge, 0.0003 rad/s bias |
| Measurement 1-sigma | 0.25 m buoy range, 0.06 rad buoy bearing, 0.10 rad compass, 0.15 m/s speed |
| Squared Mahalanobis gates | 13.8155 for buoy range/bearing (2 degrees of freedom), 10.8276 each for compass and speed (1 degree of freedom), all at 99.9% |
| Buoy range floor | 0.15 m for both observed and predicted range |
| Prediction and validity limits | 0.25 s max prediction step and age, 12 s max age since a position reference, 2 m position sigma, 0.5 rad heading sigma |
| Thrust model | `config/thrust-speed.json`: 0.1 s lag and 1.8 m/s at full thrust, reproducing the offline test hull (`placeholder_simulation_only`) |

The bias settings were tightened from 0.04 rad/s and 0.003 rad/s/√s on 2026-12-06. With the looser values, sparse re-observations at the far end of the full course pushed a spurious bias into the estimate and 13 of 100 seeded full-course runs missed the dock. The EKF unit and NEES tests pin the earlier values so tuning the file cannot weaken them. `config/ekf.json` and `config/thrust-speed.json` load with schema validation and are edited in **Settings → EKF** (applied at the next mission). The thrust points are placeholders. Replace with practice data and tune noise and validity thresholds from replay and water trials before relying on the estimate. The planar model assumes displacement along the hull's forward axis. Lateral slip and current can limit dead-reckoning accuracy and need field validation.

## Offline verification

Run `ekf-windows-20261205` used the EKF working tree based on `61b7a6d`. Three runs of `python -m unittest discover -s tests` and one run with `-v` each completed with 624 tests and 29 skips. `git diff --check` and whitespace checks on the new files passed. The nine EKF tests passed. They cover finite-difference Jacobians, convergence and bias estimation on a turning track with buoys, outliers, angle wrapping, config validation, freshness, reset, record conversion, and positive-definite covariance through 12,000 prediction steps at simulated 400 Hz. Mean terminal NEES over 240 consecutive seeded runs was 5.200 within the two-sided 95% interval of 4.608–5.408. This simulation checks consistency under the modeled noise.

Windows runs used an existing Python 3.15.2 interpreter. The four new Python files also passed a Python 3.12 grammar check. Execution on Python 3.12, ROS integration, and water validation remain pending.
