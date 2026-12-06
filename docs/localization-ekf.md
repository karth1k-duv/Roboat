# GPS-free local state

`LocalEKF` tracks `[x_m, y_m, heading_rad, surge_speed_mps, gyro_yaw_bias_radps]`. The start pose is the origin and zero heading, X points forward at the start, and Y points left. Yaw and yaw rate are positive counterclockwise viewed from above. Heading wraps to `[-pi, pi)`. Surge is signed along the boat's current forward axis.

## Prediction and correction

Call `initialize(capture_seconds)` at the start pose. Optional initial surge and gyro bias default to zero. Call `predict(capture_seconds, gyro_yaw_rate_radps, thrust_fraction)` once per gyro sample with the effective signed thrust over the interval. The model subtracts the estimated bias from the gyro rate, uses the midpoint heading for displacement, and integrates a first-order surge response toward the piecewise-linear thrust table. Bias follows a random walk. Process covariance adds each configured variance rate multiplied by elapsed seconds.

After advancing to a measurement's capture epoch, call any applicable update. Updates return `True` only when accepted.

- `update_buoy(..., starboard_m=..., ahead_m=..., landmark_m=(x, y))` converts the horizontal boat-map coordinates to range and CCW bearing with `hypot(starboard, ahead)` and `atan2(-starboard, ahead)`. `update_boat_map_buoy(record, index, landmark_m=(x, y))` is a convenience adapter for a time-aligned `boat_map` record. Course memory provides the association and landmark position. The filter treats that position as fixed, so use established landmarks and avoid correcting with a landmark just computed from the same observation and pose. Reusing map positions that share pose errors can make the covariance overconfident.
- `update_heading(capture_seconds, heading_rad)` expects a calibrated compass in the same frame, with the start heading already subtracted. `update_speed(capture_seconds, surge_speed_mps)` expects signed surge through the water.

Range/bearing, heading and speed each have a squared Mahalanobis gate. Bearing and heading residuals wrap before gating. Covariance uses Joseph form after corrections, is symmetrized after each step, and is checked by Cholesky factorization before the posterior is saved. An arithmetic failure raises `ArithmeticError` and leaves the preceding posterior intact.

## Timing and behavior integration

Use one capture clock and process observations in capture order. Rotate gyro samples into the hull frame and convert degrees per second to radians per second where needed. Buffer incoming streams and split prediction intervals at measurement capture epochs as needed. Duplicate or backward predictions and gaps larger than `max_predict_step_s` raise `ValueError`. A missing gyro interval beyond that limit requires estimator recovery before continuing. `reset()` clears the estimator and `initialize()` establishes a new start frame, so a mission restart must also clear or rebase course memory. Corrections at any other epoch return `False`.

The current live `boat_map` stamp is the oldest contributing camera frame, and the map can republish the same detection. The adapter should use single-frame observations with their actual capture times or form time-aligned maps. Deduplicate observations by original capture identity before dispatching updates. Store input provenance in the adapter alongside the fused output.

`estimate(now_seconds)` returns `None` before initialization and otherwise reports the immutable state and 5 × 5 covariance in state order. Position 1-sigma is the semimajor axis of the covariance ellipse. Heading 1-sigma comes from the yaw variance. The report includes prediction age and elapsed time since any accepted correction and since an accepted buoy correction. The two correction ages start as `None`. Validity requires fresh prediction, position correction within its age limit (with an initial grace period starting at initialization), and both uncertainty limits. Heading and speed corrections cannot refresh position age. Raise a hold through the existing behavior interface on missing or invalid state or estimator failure. `LocalEstimate.to_record()` produces a `local_state` record with run ID, source, sequence, capture time, revision and validity for shared logging or ROS conversion.

## Version 1 defaults

| Setting | Starting value |
| --- | --- |
| Start 1-sigma | 0.20 m on each axis, 0.08 rad heading, 0.20 m/s surge, 0.04 rad/s bias |
| Process standard deviations per square root second | 0.035 m on each axis, 0.016 rad yaw from gyro noise, 0.12 m/s surge, 0.003 rad/s bias |
| Measurement 1-sigma | 0.25 m buoy range, 0.06 rad buoy bearing, 0.10 rad compass, 0.15 m/s speed |
| Squared Mahalanobis gates | 13.8155 for buoy range/bearing (2 degrees of freedom), 10.8276 each for compass and speed (1 degree of freedom), all at 99.9% |
| Buoy range floor | 0.15 m for both observed and predicted range |
| Prediction and validity limits | 0.25 s max prediction step and age, 12 s max age since a position reference, 2 m position sigma, 0.5 rad heading sigma |
| Thrust model | 1.2 s lag, signed command fraction in `[-1, 1]`, signed speed in m/s |

`config/ekf.json` and `config/thrust-speed.json` load with schema validation. The thrust points are placeholders. Replace with practice data and tune noise and validity thresholds from replay and water trials before relying on the estimate. Time alignment, landmark association, settings persistence and the behavior and ROS wiring belong to their respective adapters. The planar model assumes displacement along the hull's forward axis. Lateral slip and current can limit dead-reckoning accuracy and need field validation.

## Offline verification

Run `ekf-windows-20261205` used the EKF working tree based on `61b7a6d`. Three runs of `python -m unittest discover -s tests` and one run with `-v` each completed with 624 tests and 29 skips. `git diff --check` and whitespace checks on the new files passed. The nine EKF tests passed. They cover finite-difference Jacobians, convergence and bias estimation on a turning track with buoys, outliers, angle wrapping, config validation, freshness, reset, record conversion, and positive-definite covariance through 12,000 prediction steps at simulated 400 Hz. Mean terminal NEES over 240 consecutive seeded runs was 5.200 within the two-sided 95% interval of 4.608–5.408. This simulation checks consistency under the modeled noise.

Windows runs used an existing Python 3.15.2 interpreter. The four new Python files also passed a Python 3.12 grammar check. Execution on Python 3.12, ROS integration, and water validation remain pending.
