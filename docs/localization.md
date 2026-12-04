# Localization: ZED pose tracking and planar fusion

This is the first offline localization slice. It records ZED SDK positional tracking from SVO files and fuses the pose with an optional independent gyro. It can also replay either stream to ROS 2 Jazzy. None of these commands open a live camera, use GPS, publish TF, or send control output.

## Commands

The sample and fusion run on any host with Python 3.11 or newer. They do not need the ZED SDK or ROS:

```powershell
python -m roboat.localization.fixture runs/loc-sample --revision (git rev-parse HEAD)
python -m roboat.localization.planar_fusion runs/loc-sample/zed_pose.jsonl runs/loc-sample/fused.jsonl `
  --revision (git rev-parse HEAD) --gyro runs/loc-sample/gyro.jsonl
python -m roboat.simulation.ros_replay runs/loc-sample/fused.jsonl --dry-run
```

To record pose from an SVO file, run this on a host with the ZED SDK and `pyzed` installed. It has not yet been run with the real SDK:

```bash
python3 -m roboat.localization.zed_svo trial.svo2 trial-pose.jsonl --run-id bench-01 --revision "$(git rev-parse HEAD)"
```

`--no-imu-fusion` turns off the SDK's IMU fusion. The ZED's own IMU then counts as independent of the visual pose. `--max-frames N` stops the recording early.

`--settings-dir DIR` reads offline calibration files, for example when a recording's camera has never been connected to this host. `--tracking-mode gen3` (the default) runs without SDK depth but needs the SDK's downloadable positional tracking model. `--tracking-mode gen1` uses classical `PERFORMANCE` depth; the [original ZED](https://www.stereolabs.com/docs/positional-tracking/) supports only GEN_1. Each record stores `tracking_mode` and `depth_mode`.

With Jazzy sourced, the replay publishes valid poses on `/roboat/sim/zed_pose` or `/roboat/sim/fused_pose`. Add `--wait-for-topic zed_pose` or `--wait-for-topic fused_pose` to wait for a subscriber first.

## `pose_tracking` records (`roboat.pose_tracking.v1`)

Each record holds one grabbed SVO frame. The record uses the shared envelope: run ID, source `zed_pose:<serial>`, per-source sequence, capture time, software revision, kind, and validity.

| Field | Meaning |
| --- | --- |
| `convention` | `ros_rep103_x_forward_y_left_z_up_yaw_ccw`. Units are meters and radians, and yaw is positive counterclockwise. The SDK is opened with `RIGHT_HANDED_Z_UP_X_FWD` and `UNIT.METER`. |
| `frame` / `body_frame` | `zed_odom` is the tracking origin where the SVO starts. `zed_left_camera_flu` is the SDK pose reference point, the left camera, with ROS axes. |
| `position_m`, `orientation_xyzw`, `yaw_rad` | Pose in `frame`. They are null when tracking is not `OK`. |
| `position_valid`, `heading_valid`, `confidence` | Validity flags. `confidence` is the SDK's 0–100 pose confidence scaled to 0–1, or null. |
| `clock`, `time_source` | `zed:<serial>:sdk`. Capture time is the SDK pose timestamp in seconds. Repeated or zero timestamps are dropped. |
| `sdk_imu_fusion`, `imu_id` | Whether the SDK already fused the camera IMU (`zed:<serial>`). |
| `area_memory` | Always `false`. Spatial memory is off, so the output has no loop closure, relocalization, or map. |
| `hull_calibrated` | Always `false`. This is a camera pose, not a hull pose. |

**Camera-body alignment:** this is pending. The pose follows the left camera, not the hull reference point. Converting it requires a measured camera-to-hull translation and rotation for each mount, plus a level and heading-offset check. Until then, the pose shows ZED motion only. A pitched or rolled mount also couples into yaw.

## `planar_pose` records (`roboat.planar_pose.v1`)

`planar_fusion` writes one output record for each pose record. The output uses the same frame, body frame, and clock as its input.

- **Visual only:** this is the default with no `--gyro`. Each output copies the current visual position and yaw. When visual tracking is invalid, the output is invalid. Nothing is held or extrapolated.
- **Visual + gyro:** the gyro predicts yaw by holding its latest rate. A one-state filter corrects that prediction with each valid visual yaw, and wraps every angle to [-π, π). When visual tracking drops out for up to `max_prediction_s`, heading comes from `gyro_prediction`. Position stays invalid, so the record's `valid` is false. A gyro gap longer than `max_gyro_gap_s` breaks continuity, and the next valid visual yaw restarts the filter.
- `heading_source` is one of `visual`, `visual_gyro`, `gyro_prediction`, or `none`. `fused` is true only when a gyro sample contributed to the heading. `provenance` holds the input pose record and the last gyro record used, along with any gyro declarations and the filter parameters.
- Gyro input must be `imu` records with `yaw_rate_rad_s` or `yaw_rate_dps`. Its `clock` and `body_frame` must equal the pose stream's. It also needs an `imu_id`. If the pose used SDK IMU fusion, that ID must differ from the pose's `imu_id`. This keeps the same gyro from being counted twice. Records from `roboat.sensors.zed_imu` do not state a clock or body frame. `--gyro-clock`, `--gyro-body-frame`, and `--gyro-imu-id` declare values a record omits, but they never override a value the record states. Declare them only after checking that the clocks are the same and that the axes are aligned. Invalid samples, non-finite samples, and samples marked `calibrated: false` count as gaps.
- The default filter noise and gap limits in `FusionConfig` are uncalibrated placeholders (`calibrated: false`). Supply measured values with `--config params.json`.
- GPS is pending outdoor tests. A later version will add GPS as an observation once the local frame has an explicitly surveyed origin and heading. Until then, the fusion ignores GPS records and reports `gps: not_used`.

## ROS replay

The replay keeps the existing topics. It adds `geometry_msgs/msg/PoseStamped` on `/roboat/sim/zed_pose` and `/roboat/sim/fused_pose`, published only for records whose position and heading are both valid. `header.frame_id` is the record's `frame`. A ZED pose publishes its full position and unit quaternion. A fused pose publishes z = 0 and a yaw-only quaternion. Each record is also published unchanged on `/roboat/sim/record`.

As on the other topics, `header.stamp` is playback time. The original capture time is in the JSON copy. The replay publishes no twist, covariance, TF, or command topics. GitHub CI runs the replay in a Jazzy container and checks the subscriber output.

## Sensor mounting geometry

The repo default is [`config/sensor-mounts.json`](../config/sensor-mounts.json). The pilot server saves the active copy at `~/roboat-gcs/config/sensor-mounts.json` unless you set `--mounts PATH` or `ROBOAT_MOUNTS`. Each save archives the previous version beside the active file as `sensor-mounts.v<N>.json`. Edit the geometry in Ground Control under **Settings → Sensor positions**. Saving requires the pilot password.

The boat frame starts at `top_deck_center`, with X forward, Y left (port), and Z up. `position_m` holds the sensor housing reference point in meters. The optical center can be offset from that point. `rpy_deg` stores roll, pitch, and yaw in degrees. The 4×4 transform maps sensor-frame points into the boat frame using intrinsic Z-Y-X rotation, `Rz(yaw) @ Ry(pitch) @ Rx(roll)`, with angles converted to radians. Each ZED keeps its factory intrinsics. The two ZEDs operate as independent cameras, each with its own stereo pair.

## Remaining work

- On the Jetson, with the user-scoped ZED SDK 5.6.0 Python runtime, `zed_svo` at `da4b6db` read the official Stereolabs indoor wall sample (original ZED, vendor calibration via `--settings-dir`, `--no-imu-fusion`). `--tracking-mode gen1` wrote 1138 pose records, all valid, over 18.95 s of capture time. The SDK warns that `PERFORMANCE` depth is deprecated. `--tracking-mode gen3` failed with `Could not enable positional tracking: FAILURE` because the SDK expects `positional_tracking_2.3.model2` under the system path `/usr/local/zed/resources`, which was not installed. Record a ZED 2i SVO to check GEN_3 and SDK IMU fusion, and compare the confidence values with the [official API reference](https://www.stereolabs.com/docs/api/python/classpyzed_1_1sl_1_1Pose.html).
- Measure the camera-to-hull transform, then calibrate visual yaw noise, gyro noise, and gyro bias.
- Identify an independent IMU with a shared clock, or record tracking with `--no-imu-fusion`.
- Add GPS after outdoor tests and a surveyed origin.
- Evaluate loop closure and spatial memory separately once they are actually run.
