# Roboat ROS 2 workspace

The workspace targets ROS 2 Jazzy on Ubuntu 24.04, with Gazebo Harmonic and the Jazzy/Harmonic VRX release for simulation. Run Ground Control, ROS perception, and the future localization and autonomy nodes on the Jetson. For simulation, run Gazebo and its ROS bridge on the Linux laptop by default. A single Ubuntu machine can run both ends for development. [ROS Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html) · [Gazebo and ROS pairing](https://gazebosim.org/docs/harmonic/ros_installation/) · [VRX releases](https://github.com/osrf/vrx/releases)

```text
Real drivers or Gazebo + ros_gz -> Image -> roboat_perception -> BoatMap
IMU + BoatMap -> localization -> LocalState -> autonomy -> VelocityCommand
VelocityCommand -> Pilot drive-source bridge -> Pilot safety and mixer -> Uno (Real time)
                                                  |                    -> Gazebo (Simulation)
                                                  +-> PilotState
ROS evidence topics -> rosbag2 -> JSONL run records
```

The Pilot server remains the only Uno gateway. Its ROS 2 command gate (`roboat/ros/pilot_bridge.py`, `--ros-bridge auto|on|off`, imported lazily) accepts a `VelocityCommand` on `/roboat/cmd_vel` only during an operator-started ROS drive run (`/api/gcs/ros/start` with the armed lease, then browser heartbeats). STOP and manual override take precedence. Pilot retains the 0.35 s link-lapse and 60 s idle-disarm checks, holds neutral after 0.3 s without a fresh command, and the Uno retains its 300 ms watchdog. Pilot publishes `/roboat/pilot_state` at 5 Hz. Without `rclpy` and `roboat_msgs`, the gate does not start and Pilot behaves as before. ROS command reliability is transport behavior. Pilot owns authorization, freshness, and the selected actuator backend (the Uno in Real time, Gazebo in Simulation). [Rules and routes](ground-control.md#ros-2-command-gate)

## Packages and integration

| Package | Entry point and status |
| --- | --- |
| `roboat_msgs` | Seven generated interfaces. Every top-level message carries a ROS header, run ID, source, sequence, validity, and software revision. Each buoy inherits its enclosing map metadata. |
| `roboat_perception` | `perception` wraps the existing color detector, ranging, transforms, and fusion. The shared Python code lives under `roboat/`. |
| `roboat_bringup` | `bringup.launch.py` starts perception. `record.launch.py` starts the bag recorder. |
| `roboat_localization` | `localization`, enabled with `enable_localization:=true`. Subscribes to the IMU (`imu_topic`, default `/roboat/sim/zed_front/imu` in simulation and `/zed_front/zed_node/imu/data` on the boat), `/roboat/boat_map`, `/roboat/mission_status`, `/roboat/pilot_state` and `/roboat/cmd_vel`. Publishes `/roboat/local_state` at `rate_hz` (20) stamped with the estimate's capture time. A new mission ID starts a new local frame so the estimate matches the mission's. |
| `roboat_autonomy` | `autonomy`, enabled with `enable_autonomy:=true`. Start and stop with the `std_srvs/Trigger` services `/roboat/mission/start` and `/roboat/mission/stop`. A fixed-rate timer (`rate_hz`, 10) steps the mission and publishes `/roboat/cmd_vel` and `/roboat/mission_status`. Commands are `valid` only while the mission is driving; holds publish an invalid zero. A disarmed or STOP-latched PilotState ends the mission. Evidence goes to `<state_dir>/mission-evidence/<run_id>.jsonl` from a separate timer. |

The simulated image inputs match the Gazebo bridge's left-eye and OAK topics. Both new nodes are thin wrappers: the estimator, mission state machine and conversions live in `roboat/ros/localization.py`, `roboat/ros/autonomy.py`, `roboat/localization` and `roboat/missions`, which import no ROS module and are tested on Windows. The autonomy node runs the mission's own estimator on the same IMU and map inputs; `/roboat/local_state` is the published copy for monitoring and recording. PilotState carries the applied PWM per side (Minn Kota plus U92, clamped to ±255) and the Unix wall time of that motor feedback (`applied_pwm`, `applied_capture_seconds`; zero when Pilot has none). While it is under 0.5 s old, both nodes predict from it, moved to the node clock with its age (`roboat.ros.localization.applied_thrust`), and any nonzero PWM restarts their gyro calibration window. Without fresh applied PWM they fall back to the commanded surge, only while Pilot reports `armed`, no STOP and `drive_source == "ros"` (`ROS_DRIVE_SOURCE` in `roboat/ros/pilot_bridge.py`, the value Pilot reports during an operator-started ROS drive), and zero otherwise. The IMU yaw rate is read from `angular_velocity.z`, assuming the IMU frame's Z is the hull's up axis. Pilot ingests `/roboat/cmd_vel` only under its lease, heartbeat, STOP and manual-override rules, and publishes `/roboat/pilot_state` (`roboat/ros/pilot_bridge.py`). The autonomy node stamps each VelocityCommand with Unix wall time, even on `use_sim_time`, because Pilot checks command age against its wall clock.

## Topics and QoS

All profiles below use volatile durability and keep-last history. State and command rows include the contract for pending publishers.

| Topic | Type | Profile |
| --- | --- | --- |
| `/roboat/sim/zed_front/left/image`, `/roboat/sim/zed_rear/left/image`, `/roboat/sim/oak/image` | `sensor_msgs/msg/Image` | Best-effort, depth 1 at perception |
| `/zed_front/zed_node/rgb/color/rect/image`, `/zed_rear/zed_node/rgb/color/rect/image`, `/oak/rgb/image_raw` | `sensor_msgs/msg/Image` | Best-effort, depth 1 at perception |
| `/clock` | `rosgraph_msgs/msg/Clock` | Best-effort, depth 1 at perception |
| `/roboat/boat_map` | `roboat_msgs/msg/BoatMap` | Reliable, depth 10 |
| `/roboat/local_state` | `roboat_msgs/msg/LocalState` | Reliable, depth 10 |
| `/roboat/mission_status` | `roboat_msgs/msg/MissionStatus` | Reliable, depth 10 |
| `/roboat/cmd_vel` | `roboat_msgs/msg/VelocityCommand` | Reliable, latest only, depth 1 (Pilot subscribes) |
| `/roboat/provenance` | `roboat_msgs/msg/ProvenanceEvent` | Reliable, depth 10 |
| `/roboat/pilot_state` | `roboat_msgs/msg/PilotState` | Reliable, depth 10 (Pilot publishes at 5 Hz) |

Boat maps use `base_link` at the top-deck center. Positive `ahead_m` is +X and positive `starboard_m` is −Y. Commands use forward surge and positive counterclockwise yaw rate. The dock-local EKF covariance is a 5×5 row-major matrix in the message's documented order. All evidence uses capture time in `header.stamp`. A fused map uses the oldest contributing frame, so a consumer should check both age and validity, and account for overlapping observations across consecutive maps. With no fresh image, the node publishes an invalid empty map. A valid empty map means processing succeeded and produced no ranged buoys.

Perception starts with checkout defaults under `config/`. It reloads `sensor-mounts.json` from the shared state directory, normally `/var/lib/roboat-gcs` or the service's `STATE_DIRECTORY`. When the Ground Control tuning schema is present, the node uses the shared tuning watcher and reads the Perception section of `tuning.json` from that directory. Set `ROBOAT_TUNING` in both processes if they use a custom store path. Saves update the detector, ranging, fusion, freshness and heartbeat settings. The ROS node receives images through subscriptions, so the file-reader poll interval applies only to the file pipeline.

In a standalone checkout without the tuning schema, the node uses `buoy-colors.json` from state or checkout defaults, and the runtime values in `perception-ros.json`. The latter also controls ROS topic wiring, image layout and calibration paths in either checkout. Pass a versioned copy via `perception_config:=/path/to/perception-ros.json` and restart after edits to that file. A rejected state edit keeps the previous validated settings.

The node accepts BGR, RGB, BGRA, and RGBA 8-bit raw images, including padded rows. Default streams are mono color. The default color config leaves buoy heights unset, so a mono stream needs measured `height_m` values or a measured `deck_above_water_m` for water-plane ranging. For ZED stereo, configure an unrectified side-by-side source and its factory calibration under `zed_calibration`. Uncalibrated stereo results stay out of the map. See the [perception guide](perception.md) for ranging limitations.

## Build and run

On each Ubuntu 24.04 machine running Roboat ROS packages, follow the Jazzy apt repository setup first, then run the following from the Roboat checkout. Use the system Python for compatibility with the Jazzy binaries. NumPy and OpenCV are needed for image processing. The plain-Python converter logic and offline unit tests can run without them.

```bash
sudo apt install ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep python3-numpy python3-opencv
source /opt/ros/jazzy/setup.bash
sudo rosdep init  # once per host if rosdep has never been initialized
rosdep update
cd ros2_ws
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
source install/setup.bash
cd ..
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
```

Repeat the setup sourcing and `PYTHONPATH` export in each new shell. On the Gazebo laptop, install `ros-jazzy-ros-gz` and follow the VRX instructions for its Jazzy/Harmonic revision. Start the course and bridge from the Gazebo workstream. For split-host simulation, set the same `ROS_DOMAIN_ID` and DDS middleware on both hosts. Same-subnet DDS discovery can use multicast. Where multicast is unavailable, configure `ROS_STATIC_PEERS` on each side with the other host's reachable address and allow DDS traffic between them. Use a separate domain for real operation. Confirm the clock and camera graph before enabling other packages. [VRX setup](https://github.com/osrf/vrx/wiki) · [Jazzy discovery settings](https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html)

```bash
export ROS_DOMAIN_ID=42
ros2 launch roboat_bringup bringup.launch.py use_sim:=true run_id:=sim-001 revision:="$(git rev-parse --short HEAD)"
# From another sourced shell in the same domain
ros2 topic list
ros2 topic info --verbose /roboat/sim/zed_front/left/image
ros2 topic echo /roboat/boat_map
```

On the Jetson, bring up the ROS graph for real sensor topics with `use_sim:=false`. This selects ROS inputs and clock mode. The Pilot operating mode is controlled separately in Ground Control. Each optional driver requires its own installed package plus an explicit enable flag. Confirm image topic names for the installed driver versions, and coordinate device ownership with Pilot before starting a ROS driver that uses the same camera.

| Driver | Launch options and setup |
| --- | --- |
| ZED | `enable_zed_front:=true zed_front_serial:=SERIAL` or the corresponding rear options. Default `zed_model:=zed2i`. The RGB topic defaults target the wrapper's v5.1+ naming. [Stereolabs wrapper](https://github.com/stereolabs/zed-ros2-wrapper) |
| OAK | `enable_oak:=true` starts the Jazzy DepthAI ROS v3 driver. Verify the RGB topic for the installed OAK profile. [Luxonis ROS driver](https://docs.luxonis.com/software-v3/depthai/ros/driver) |
| Ouster | `enable_ouster:=true ouster_hostname:=HOST`. [Ouster ROS driver](https://github.com/ouster-lidar/ouster-ros) |
| Boson | `enable_boson:=true boson_params:=/path/to/boson.yaml`. Supply a `usb_cam` ROS parameter file for `/roboat/boson` with the actual UVC device and pixel format. [usb_cam](https://github.com/ros-drivers/usb_cam) |

The Ouster and Boson entries start their drivers. LiDAR clustering, thermal detection and driver-specific calibration remain integration work.

## Bag recording and JSONL

```bash
ros2 launch roboat_bringup record.launch.py use_sim:=false output:=lake-001
# Optional arguments for recording the configured color images and additional topics
ros2 launch roboat_bringup record.launch.py use_sim:=true output:=sim-001 record_images:=true
ros2 bag info lake-001
python3 -m roboat.ros.bag_records bag-to-jsonl lake-001 lake-001.jsonl
python3 -m roboat.ros.bag_records jsonl-to-bag lake-001.jsonl lake-001-archive
```

Stop recording with Ctrl+C so rosbag2 can finalize metadata. The recorder uses MCAP by default and rosbag2's publisher-adaptive QoS. Pass `extra_topics:='/driver/imu /driver/points'` for additional sensors, using their actual ROS names. For custom camera wiring, pass the same `perception_config` to bringup and recording. Image and point-cloud data can consume substantial disk space. Set `use_sim:=true` when recording Gazebo so the bag includes `/clock` and follows simulation time. [Jazzy rosbag2 recorder options](https://github.com/ros2/rosbag2/blob/jazzy/ros2bag/ros2bag/verb/record.py)

Bag-to-JSONL projects typed Roboat messages into schema-v1 run records and preserves the source, sequence, capture time, validity and revision. Native images, clouds, IMU, and clock messages stay in the bag. A provenance event records what ran and its inputs. Scoring still uses the existing confirmed `judge_event` records.

JSONL-to-bag archives every record kind as a serialized `std_msgs/msg/String` on `/roboat/archive/run_records`. This preserves arbitrary payloads and row order, including practice scoring evidence. Bag timing is monotonic for archive playback. The original capture time stays in the record. The archive emits no live command messages. Store field bags as evidence and isolate the ROS domain if playing back any sensor topics. Conversion creates new outputs. If an archive write fails, discard the incomplete bag directory before retrying.

Run `python -m unittest discover -s tests -p 'test_ros*.py' -v` from the checkout root. The launch, graph, MCAP and node-import tests require a sourced Jazzy overlay; the adapter tests in `test_ros_autonomy.py` run anywhere. Acceptance on Ubuntu still requires a colcon build, driver topic checks, the split-host camera flow, and a recorded bag round trip.
