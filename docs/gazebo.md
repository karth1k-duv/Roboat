# Gazebo simulation

Roboat uses ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), and the VRX Jazzy branch on Ubuntu 24.04. The supported layout puts Gazebo and its watchdog on the Linux RTX 5060 laptop and Ground Control, perception, and autonomy on the Jetson. The Jetson can also run the entire stack headless. [VRX system requirements](https://github.com/osrf/vrx/wiki/system_requirements) · [Gazebo and ROS pairing](https://gazebosim.org/docs/harmonic/ros_installation/)

## Install on Ubuntu 24.04

Run the ROS steps on both machines, using amd64 Ubuntu on the laptop and arm64 Noble on the Jetson. Check the Jetson's Ubuntu release and NVIDIA BSP before installing. L4T r39.2 is based on Ubuntu 24.04. Headless Gazebo still needs working OGRE2/EGL to produce images. [ROS 2 Jazzy binary installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [NVIDIA r39.2 release notes](https://docs.nvidia.com/jetson/archives/r39.2/ReleaseNotes/Jetson_Linux_Release_Notes_r39.2.pdf) · [Gazebo EGL headless rendering](https://gazebosim.org/api/sim/8/headless_rendering.html)

```bash
. /etc/os-release
test "$VERSION_CODENAME" = noble
sudo apt update
sudo apt install -y curl ca-certificates software-properties-common
sudo add-apt-repository -y universe
ROS_APT_SOURCE_VERSION=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
  awk -F'"' '/"tag_name"/ {print $4; exit}')
test -n "$ROS_APT_SOURCE_VERSION"
curl -fL -o /tmp/roboat-ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${VERSION_CODENAME}_all.deb"
sudo apt install -y /tmp/roboat-ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-jazzy-ros-gz-interfaces
source /opt/ros/jazzy/setup.bash
```

For the receiving Jetson in the split layout, the packages above suffice for the bridge. Add `python3-opencv python3-numpy` where running `--perception` or `--oak-jpeg`. Use Ubuntu's `python3` (3.12) with the Jazzy environment sourced so `rclpy` loads with its matching ABI.

On each host that will run Gazebo, install Harmonic and build VRX. These steps use the OSRF Harmonic development packages because the VRX Jazzy build directly discovers versioned Gazebo CMake packages. On arm64, check the package candidates before apt installs them. If the ARM packages or EGL runtime are unavailable on that Jetson image, use the laptop host layout. [Harmonic binary installation](https://gazebosim.org/docs/harmonic/install_ubuntu/) · [OSRF Noble arm64 index](https://packages.osrfoundation.org/gazebo/ubuntu-stable/dists/noble/main/binary-arm64/) · [VRX build instructions](https://github.com/osrf/vrx/wiki/installation_tutorial) · [VRX CMake dependencies](https://github.com/osrf/vrx/blob/jazzy/vrx_gz/CMakeLists.txt)

```bash
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" |
  sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update
apt-cache policy gz-harmonic libgz-sim8-dev python3-sdformat14
sudo apt install -y git build-essential ros-dev-tools libeigen3-dev gz-harmonic \
  python3-sdformat14 ros-jazzy-xacro ros-jazzy-ros-gz ros-jazzy-joy-teleop
source /opt/ros/jazzy/setup.bash
mkdir -p ~/vrx_ws/src
git clone --branch jazzy https://github.com/osrf/vrx.git ~/vrx_ws/src/vrx
cd ~/vrx_ws
if test ! -f /etc/ros/rosdep/sources.list.d/20-default.list; then sudo rosdep init; fi
rosdep update
rosdep install -i --from-paths src --rosdistro jazzy -y
colcon build --merge-install
source ~/vrx_ws/install/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/vrx_ws/install/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
git -C ~/vrx_ws/src/vrx rev-parse HEAD
gz sim --force-version 8 --version
ros2 pkg prefix ros_gz_bridge
```

Record the printed VRX SHA with validation runs. The launcher expects the sourced ROS and VRX environments in each new simulation-host shell. The world uses VRX wind, wave parameters and polyhedral buoyancy with Harmonic thrusters, a flat water visual, and fixed cylindrical practice buoys. The hull is a 2.4384 × 1.016 m collision box. Mass, drag, thrust scaling, propulsor offsets, camera optics and waterline are provisional. The ZEDs each have two cameras and one IMU. The OAK is RGB, the chase camera follows the hull, and LiDAR is an SDF mount frame. There are no downloaded scenery assets. [VRX world reference](https://github.com/osrf/vrx/blob/jazzy/vrx_gz/worlds/sydney_regatta.sdf) · [Harmonic thruster system](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1Thruster.html)

## Launch

Run commands from the Roboat repository root. Use a dedicated ROS domain per simulation and a private output directory shared with local simulation consumers. Each output directory supports one bridge writer. Supply the same mount and vehicle settings on the two machines. Replace the default synthetic course origin with your practice origin if the Ground Control map needs to align with a particular lake.

### Laptop hosts Gazebo and the Jetson runs the stack

Set `JETSON_PEER` to the Jetson hotspot or Tailscale address on the laptop. Set `GAZEBO_PEER` to the laptop address on the Jetson. Both must be mutually reachable over the same network. Use matching middleware, domain and synchronized system clocks. Commands and heartbeat use Unix time to reject delayed messages. Leave `use_sim_time` disabled for these two bridge processes. ROS consumers that need physics time can use `/clock`.

Laptop:

```bash
source /opt/ros/jazzy/setup.bash
source ~/vrx_ws/install/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/vrx_ws/install/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_STATIC_PEERS="$JETSON_PEER"
unset ROS_LOCALHOST_ONLY
python3 -m roboat.simulation.gazebo --host-only --course config/course-gazebo-practice.json
```

Jetson:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_STATIC_PEERS="$GAZEBO_PEER"
unset ROS_LOCALHOST_ONLY
python3 -m roboat.simulation.gazebo --gazebo-host "$GAZEBO_PEER" \
  --output-dir "${XDG_RUNTIME_DIR:-/tmp}/roboat-gazebo" --perception
```

The launcher adds `--gazebo-host` to the client bridge's static peers. Pass the same ROS environment to Ground Control when it starts its command publisher. For hotspot multicast discovery, both can use `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` on the same subnet. For Tailscale, start with reciprocal static peers and allow bidirectional DDS discovery and data over the tailnet. Check that the middleware advertises reachable addresses on both ends. If pose works but images stall, lower the camera size or frame rate on the host and use the matching vehicle configuration on the receiver. The defaults emit about 45 MB/s of RGB payload across all six camera topics before DDS overhead. [ROS discovery options and peer combinations](https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html)

### All on the Jetson, or a laptop-only session

Source both environments as above. Use `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, unset `ROS_STATIC_PEERS` and `ROS_LOCALHOST_ONLY`, then run:

```bash
export ROS_DOMAIN_ID=42
python3 -m roboat.simulation.gazebo --headless --perception \
  --course config/course-gazebo-practice.json --output-dir "${XDG_RUNTIME_DIR:-/tmp}/roboat-gazebo"
```

On the graphical Linux laptop, omit `--headless` for the GUI. The launcher starts Gazebo, `ros_gz_bridge`, the host watchdog, and the sensor file bridge. `--perception` also starts the existing perception CLI with its generated pinhole calibration, OAK JPEG and geometry. Ground Control and the mission runner have separate entry points. Use the existing Ground Control browser address after its simulator integration is in place.

To inspect a generated course without ROS, or check the file on a simulation host:

```bash
python3 -m sim.gazebo.course --course config/course-gazebo-practice.json --seed 5 --output /tmp/roboat-course.sdf
gz sdf --force-version 14 -k /tmp/roboat-course.sdf
```

Course positions are east and north in meters. Spawn yaw is counterclockwise from east. Slalom `pass_side` is the vessel's side of the buoy in the direction of travel. Omit the seed for the nominal course. A seed jitters each buoy within the configured bounds and also seeds Gazebo and the VRX wind plugin. Physics and transport timing can vary by machine.

## ROS topics and integration

| Source | Topic | ROS type / direction |
| --- | --- | --- |
| Gazebo Cameras | `/roboat/sim/zed_{front,rear}/{left,right}/image`, `/roboat/sim/{oak,gazebo_view}/image` | `sensor_msgs/msg/Image` to ROS |
| Gazebo ZED IMUs | `/roboat/sim/zed_{front,rear}/imu` | `sensor_msgs/msg/Imu` to ROS |
| Pose, GPS and contacts | `/roboat/sim/{odometry,gps,contacts}` | `nav_msgs/msg/Odometry`, `sensor_msgs/msg/NavSatFix`, `ros_gz_interfaces/msg/Contacts` to ROS |
| Simulation time | `/clock` | `rosgraph_msgs/msg/Clock` to ROS |
| Host health | `/roboat/sim/host_heartbeat` | `std_msgs/msg/String`, best effort |
| Pilot-approved PWM | `/roboat/sim/drive_pwm` | `sensor_msgs/msg/Joy`, reliable, depth 1 |
| Host output | `/model/roboat/joint/<name>_joint/cmd_thrust` | `std_msgs/msg/Float64` to Gazebo as `gz.msgs.Double` in newtons |

The bridge config is generated from the same topic names as the model. The four Gazebo joints are `minn_left`, `minn_right`, `u92_left` and `u92_right` (with the `_joint` suffix). Existing Pilot allocation supplies the Minn Kota and U92 pairs, including split drive. Use vessel-direction signed PWM before any physical motor inversion. Camera pairs join only at identical simulator stamps and write `frames/zed_front.rbf` and `frames/zed_rear.rbf` as raw BGR24 side-by-side rows. `frames/oak.rbf` and `frames/gazebo_view.rbf` are mono RGB-camera views in the same BGR24 container. The bridge uses best-effort keep-last-one sensor subscriptions and reliable contact delivery. [ros_gz_bridge message mappings](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge)

Simulation sidecars are `imu/zed1-imu.json` (front), `imu/zed2-imu.json` (rear), and the latest `pose.jsonl`, `gps.jsonl`, `contacts.jsonl`. The ZED aliases match the legacy navigation readers. Legacy file age uses the receiving host's Unix time. `sim_stamp_ns` retains the physics time for data alignment. GPS uses simulated provenance and leaves accuracy unset when ROS gives no covariance. Contacts are unique collision pairs for the host session. The Gazebo contact bridge can provide a zero top-level timestamp even when pairs are present. Sensor files may remain on disk after disconnect. Consumers must check their freshness and the bridge status.

Ground Control should use `read_link(output_dir)` for display and to gate simulation output. With an active Pilot lease in Simulation, create `drive_publisher(node)` and call `publish_drive(publisher, DrivePwm.from_pairs(target, u92_target), link)` at the Pilot tick. Pass a neutral update on STOP and after a newly connected session before permitting a fresh drive. Stop refreshing commands on stale input and require the existing Pilot re-arm/lease checks on reconnect. Read simulated GPS and pose only in Simulation and use the existing preview path to JPEG-encode the simulated RBF files. Display `gazebo_view` as the optional chase preview. Keep the live telemetry and Real-time Uno command path separate. GPS-free navigation must consume the IMU and perception outputs and keep simulator truth for telemetry and acceptance evidence.

The host watchdog uses a monotonic timer. Lost command traffic zeros the four forces after 0.35 s plus at most one nominal 30 Hz watchdog tick, while the host and its local bridge are healthy. An expired echoed heartbeat or a command from a prior host session is refused. A link interruption either way therefore expires the command stream. Ground Control's status becomes **No simulator connected** when its heartbeat or pose stops advancing. A fresh neutral command is required after watchdog expiry. Paused worlds expire the pose heartbeat. Restart the launcher to reset the course and the session cleanly. The launcher stops Gazebo if one of its host processes exits. This mechanism controls simulated forces only.

For a future real ROS sensor path, subscribe to the approved `zed-ros2-wrapper`, `depthai-ros`, `ouster-ros` and FLIR driver topics with a separate adapter. Reuse the image/IMU conversion primitives after validating each driver's axes, timestamps and encodings. Write real sidecars with their own provenance and existing real sensor identities. Add a typed scan or point-cloud contract for LiDAR before enabling it. Keep live readers until they have matching replay and on-boat evidence.

## Acceptance runner

```bash
python3 -m roboat.simulation.gazebo accept --perception --runs 10 --seed 20 \
  --course config/course-gazebo-practice.json --driver my_mission_adapter:make_driver
```

The factory receives `RunInputs(output_dir, course_path, seed)`. Return a driver with a nonblocking `tick() -> MissionTick` and `close()`. The tick returns a post-allocation `DrivePwm` plus one of `running`, `passed` or `failed`. The adapter owns Gate/Slalom passage and any mission completion checks. The harness supplies neutral at startup, publishes commands through the same ROS watchdog, and checks session health, contact pairs, pose sample gaps, and minimum sampled rectangle-to-buoy clearance. It writes one `result.json` per seed with pass/fail, contacts, minimum clearance, sample count, and simulation and wall durations. Use a dedicated domain without another drive publisher. A failed seed makes the batch exit nonzero.

## Verification

Windows evidence for the Gazebo working tree based on `61b7a6d` (2026-12-05). `python -m unittest discover -s tests` passed twice and `python -m unittest discover -s tests -v` passed once, each with 629 tests and 29 skips. The 14 Gazebo tests cover SDF generation, seeded layout, bridge mappings, legacy frame and IMU reads, telemetry conversion, watchdog faults, and acceptance evidence. One earlier full run hit a file-sharing error in the existing perception heartbeat test. The Python 3.12 grammar check, the course generator CLI and `git diff --check` also passed.

### Pending on Linux

Bring-up should confirm Harmonic finds the VRX plugins, the SDF floats near the intended waterline, both ZED pairs produce matched frames with useful buoy disparity, IMU gravity and turn signs are correct, and each motor turns the vessel in the expected direction. Check GPS and ENU alignment, deliberately contact a practice buoy, then drop each network direction and confirm zero force and reconnect neutral behavior. Measure camera throughput and real-time factor on the RTX 5060 and Jetson headless. Run the seeded acceptance once the mission adapter is available. These are simulation validation checks. Motor scale, drag, inertia, camera calibration and buoy dimensions need real measurements before they can support performance claims.
