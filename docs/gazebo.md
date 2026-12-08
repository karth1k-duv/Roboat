# Gazebo simulation

Gazebo + VRX is Roboat's only simulator (owner decision, 2026-12-06). Ground Control's **Simulation** mode drives the Gazebo vessel, and with no Gazebo connected it is "No simulator connected" with zero output. The built-in Python simulator, the Run gate practice and the virtual Automation vessel were removed. Unit tests use small fakes under `tests/` instead.

Roboat uses ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), and the VRX Jazzy branch on Ubuntu 24.04. The supported layout puts Gazebo and its watchdog on the Linux RTX 5060 laptop and Ground Control, perception, and autonomy on the Jetson. The Jetson can also run the entire stack headless. [VRX system requirements](https://github.com/osrf/vrx/wiki/system_requirements) · [Gazebo and ROS pairing](https://gazebosim.org/docs/harmonic/ros_installation/)

## Quick start on the Linux laptop

The scripted path installs everything and runs a whole session with one command. It was verified on 2026-12-07 on the Razer laptop (Debian forky, RTX 5060 Laptop GPU, NVIDIA 620 driver).

```bash
deploy/sim-distrobox.sh        # not Ubuntu 24.04: builds the roboat-noble Ubuntu 24.04 distrobox (needs podman, distrobox)
deploy/install-ros-jazzy.sh --gazebo   # on Ubuntu 24.04 itself: ROS 2 Jazzy, Harmonic, VRX and ros2_ws
deploy/sim-session.sh          # Gazebo window, ROS bridge, perception and Ground Control at http://127.0.0.1:8080
```

`sim-distrobox.sh` runs `install-ros-jazzy.sh --gazebo` inside the container, and `sim-session.sh` re-runs itself there on a non-Ubuntu host. `deploy/ros-env.sh` is the one environment file (Jazzy, VRX, `ros2_ws`, `ROS_DOMAIN_ID=42`, and NVIDIA PRIME offload on hybrid laptops so Gazebo renders on the discrete GPU). `sim-session.sh --headless` skips the Gazebo window, `--seed N` jitters the course, and Ctrl+C stops every process. The Simulation-only Pilot password is created on first use in `~/.config/roboat/sim-pilot-password` (mode 600). `python3 -m sim.gazebo.pilot_operator --password-file PATH drive|mission` drives Pilot's own HTTP routes from a script, the way the browser does, for repeatable checks.

## Install on Ubuntu 24.04

The manual steps below are what `deploy/install-ros-jazzy.sh` automates. Run the ROS steps on both machines, using amd64 Ubuntu on the laptop and arm64 Noble on the Jetson. Check the Jetson's Ubuntu release and NVIDIA BSP before installing. L4T r39.2 is based on Ubuntu 24.04. Headless Gazebo still needs working OGRE2/EGL to produce images. [ROS 2 Jazzy binary installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [NVIDIA r39.2 release notes](https://docs.nvidia.com/jetson/archives/r39.2/ReleaseNotes/Jetson_Linux_Release_Notes_r39.2.pdf) · [Gazebo EGL headless rendering](https://gazebosim.org/api/sim/8/headless_rendering.html)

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

## Run on Windows with WSL2

Native Windows is not supported: VRX targets Ubuntu, Gazebo's Windows build is experimental, and `ros_gz` does not run there. On Windows 11, run the Ubuntu steps above inside WSL2 instead. Gazebo's window then opens like a normal Windows app (WSLg).

1. In an administrator PowerShell, install WSL2 with Ubuntu 24.04, then restart if asked:

   ```powershell
   wsl --install -d Ubuntu-24.04
   ```

2. Keep the NVIDIA Windows driver current. Do not install an NVIDIA Linux driver inside WSL; WSL uses the Windows driver. In Ubuntu, `nvidia-smi` should list the GPU. If Gazebo renders with the CPU (`glxinfo -B` shows `llvmpipe`), update the Windows driver and run `wsl --update`.
3. Inside Ubuntu, follow [Install on Ubuntu 24.04](#install-on-ubuntu-2404) and the launch steps below unchanged. Clone the repository into the Linux home folder (`~/Roboat`), not `/mnt/c`, because builds and file polling are much slower across the Windows boundary.
4. Networking:
   - **Ground Control in the same WSL session:** open `https://localhost:8443` (or the port you start it on) in a Windows browser. WSL forwards localhost.
   - **Gazebo in WSL, stack on the Jetson:** ROS 2 discovery uses multicast, which WSL's default NAT network blocks. Turn on mirrored networking by adding the following to `%UserProfile%\.wslconfig`, then run `wsl --shutdown`:

     ```ini
     [wsl2]
     networkingMode=mirrored
     ```

     Use the same `ROS_DOMAIN_ID` on both machines. If discovery still fails, use a Fast DDS discovery server or Zenoh. Windows Firewall must allow the ROS 2 UDP ports on the hotspot network.
5. Resources: give WSL enough memory for Gazebo with `memory=12GB` (or more) under `[wsl2]` in the same file.

Not yet verified on this laptop: GPU rendering in WSLg, mirrored-network ROS discovery with the Jetson, and real-time factor.

## Launch

Run commands from the Roboat repository root. Use a dedicated ROS domain per simulation and a private output directory shared with local simulation consumers. Each output directory supports one bridge writer. Supply the same mount and vehicle settings on the two machines. Replace the default synthetic course origin with your practice origin if the Ground Control map needs to align with a particular lake.

### Laptop hosts Gazebo and the Jetson runs the stack

The laptop runs Gazebo, the ROS bridge and the command watchdog. The Jetson runs the file bridge, perception and Ground Control (`roboat-live`), so the boat's own Pilot drives the simulated hull. Both machines must reach each other (Roboat hotspot or Tailscale), use ROS domain 42, and have clocks within about 50 ms: commands older than 0.25 s or more than 0.05 s in the future are refused. The Jetson has no NTP uplink, so sync it to the laptop first (for example chrony on the laptop with `allow 10.42.43.0/24` and `local stratum 10`, and `server LAPTOP_IP iburst` on the Jetson; installing chrony on the Jetson needs the owner's OK).

One-time Jetson setup (owner's OK required for each step on the Jetson):

```bash
deploy/install-ros-jazzy.sh             # ROS 2 Jazzy base, no Gazebo; rclpy and sensor_msgs for Pilot and the bridge
sudo deploy/write-ros-env.sh            # /etc/roboat/ros.env, read by roboat-live and roboat-gazebo-client
# Add to /etc/roboat/hardware.env (the installer never overwrites that file):
#   ROBOAT_GAZEBO_HOST=<laptop address on the hotspot or tailnet>
#   ROBOAT_GAZEBO_OUTPUT=/run/roboat-gazebo
deploy/install-gcs.sh RELEASE.tgz COMMIT   # installs 65-ros.conf and roboat-gazebo-client.service
```

Each session:

```bash
# Laptop
deploy/sim-session.sh --jetson <Jetson address>      # add --headless to skip the window
# Jetson
sudo systemctl start roboat-gazebo-client
```

Then open Ground Control on the Jetson (`https://roboat.local`). It shows **Simulation · Gazebo** once the bridge heartbeat is fresh. Stop with `sudo systemctl stop roboat-gazebo-client` and Ctrl+C on the laptop. `roboat-gazebo-client` has no `[Install]` section, so it never starts at boot, and it opens no serial or camera device. `65-ros.conf` loads `/etc/roboat/ros.env` only when the file exists. Clearing the two `hardware.env` keys and restarting `roboat-live` returns Pilot to **No simulator connected**.

Both sides use LOCALHOST discovery with static peers: `sim-session.sh --jetson` adds the Jetson to the laptop's `ROS_STATIC_PEERS`, and the bridge and Pilot add `ROBOAT_GAZEBO_HOST` on the Jetson. For Tailscale, allow bidirectional DDS discovery and data over the tailnet. If pose works but images stall, lower the camera size or frame rate on the host and use the matching vehicle configuration on the receiver. The defaults emit about 45 MB/s of RGB payload across all six camera topics before DDS overhead. Leave `use_sim_time` disabled for the two bridge processes; ROS consumers that need physics time can use `/clock`. [ROS discovery options and peer combinations](https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html)

### All on the Jetson, or a laptop-only session

Source both environments as above. Use `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, unset `ROS_STATIC_PEERS` and `ROS_LOCALHOST_ONLY`, then run:

```bash
export ROS_DOMAIN_ID=42
python3 -m roboat.simulation.gazebo --headless --perception \
  --course config/course-gazebo-practice.json --output-dir "${XDG_RUNTIME_DIR:-/tmp}/roboat-gazebo"
```

On the graphical Linux laptop, omit `--headless` for the GUI. The launcher starts Gazebo, `ros_gz_bridge`, the host watchdog, and the sensor file bridge. `--perception` also starts the existing perception CLI with its generated pinhole calibration, OAK JPEG and geometry. `--preview-jpeg` (needs OpenCV and NumPy) also writes `frames/{zed_front,zed_rear,oak,gazebo_view}.jpg` for the Ground Control camera cards.

### Ground Control on the Gazebo laptop

In a third shell with the same ROS environment and domain, start Ground Control in Simulation against the same output directory, then open [Ground Control](http://127.0.0.1:8080/) in a browser.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROBOAT_GAZEBO_OUTPUT="${XDG_RUNTIME_DIR:-/tmp}/roboat-gazebo"
python3 -m roboat.simulation.gazebo --headless --perception --preview-jpeg \
  --course config/course-gazebo-practice.json --output-dir "$ROBOAT_GAZEBO_OUTPUT" &
python3 server.py --simulate --simulation-only --pilot-password-file PATH
```

The Pilot connection text changes from **Simulation · No simulator connected** to **Simulation · Gazebo** once the bridge heartbeat is fresh. Arm after that. Manual drive, Go to point (Automation tab) and missions (`/api/gcs/mission/`) then move the Gazebo hull. The Sensors page shows **Gazebo ZED front**, **Gazebo ZED rear**, **Gazebo OAK** and the third-person **Gazebo view** cards. The GPS map and Go to point use Gazebo GPS with the pose heading, the ZED IMU cards and missions read Gazebo's IMU and yaw windows, and **Map** shows the perception map from Gazebo's cameras. **Simulation · Gazebo, no commands** means Pilot could not import `rclpy`, so it sends nothing and shows zero output.

For the split layout, Ground Control on the Jetson reads the client bridge's `/run/roboat-gazebo` (see [the split layout](#laptop-hosts-gazebo-and-the-jetson-runs-the-stack)). `roboat-live` has a private `/tmp`, so the bridge's default output is invisible to it; the managed drop-in `60-gazebo.conf` creates `/run/roboat-gazebo` (owned by `aimmvip`, kept across Pilot restarts). Both `hardware.env` keys are empty by default, which keeps **No simulator connected**.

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

Ground Control (`roboat/simulation/gazebo_vessel.py` and `GazeboLink` in `server.py`) reads `read_link(output_dir)` and publishes `DrivePwm.from_pairs(target, u92_target)` on every Pilot link cycle in Simulation (about 20 Hz). It publishes neutral whenever Pilot is not armed in the current Gazebo session, so a new session is fed neutral before any drive. A dropped, restarted or newly connected session reports the link disarmed and Pilot drops the lease, so reconnecting needs a fresh ARM. Applied output reads zero unless the update reached a live, armed session that did not need neutral. GPS and pose are read only in Simulation, outside Pilot's lock. Missions use the IMU yaw windows and perception map, not simulator truth. Real time never constructs the Gazebo link. Sidecars also include `imu/zed{1,2}-yaw.json`, rolling 0.65 s yaw windows in the real ZED reader's format, and `measured_rate_hz` in the IMU snapshots.

The host watchdog uses a monotonic timer. Lost command traffic zeros the four forces after 0.35 s plus at most one nominal 30 Hz watchdog tick, while the host and its local bridge are healthy. An expired echoed heartbeat or a command from a prior host session is refused. A link interruption either way therefore expires the command stream. Ground Control's status becomes **No simulator connected** when its heartbeat or pose stops advancing. A fresh neutral command is required after watchdog expiry. Paused worlds expire the pose heartbeat. Restart the launcher to reset the course and the session cleanly. The launcher stops Gazebo if one of its host processes exits. This mechanism controls simulated forces only.

For a future real ROS sensor path, subscribe to the approved `zed-ros2-wrapper`, `depthai-ros`, `ouster-ros` and FLIR driver topics with a separate adapter. Reuse the image/IMU conversion primitives after validating each driver's axes, timestamps and encodings. Write real sidecars with their own provenance and existing real sensor identities. Add a typed scan or point-cloud contract for LiDAR before enabling it. Keep live readers until they have matching replay and on-boat evidence.

## Acceptance runner

```bash
python3 -m roboat.simulation.gazebo accept --perception --runs 10 --seed 20 \
  --course config/course-gazebo-practice.json --driver my_mission_adapter:make_driver
```

The factory receives `RunInputs(output_dir, course_path, seed)`. Return a driver with a nonblocking `tick() -> MissionTick` and `close()`. The tick returns a post-allocation `DrivePwm` plus one of `running`, `passed` or `failed`. The adapter owns Gate/Slalom passage and any mission completion checks. The harness supplies neutral at startup, publishes commands through the same ROS watchdog, and checks session health, contact pairs, pose sample gaps, and minimum sampled rectangle-to-buoy clearance. It writes one `result.json` per seed with pass/fail, contacts, minimum clearance, sample count, and simulation and wall durations. Use a dedicated domain without another drive publisher. A failed seed makes the batch exit nonzero.

## Mission batch scored against truth

The acceptance runner above drives Gazebo directly. To test the mission the way the boat runs it, through Pilot, use the mission batch. Run it in the distrobox with no other Gazebo session open:

```bash
python3 -m sim.gazebo.mission_batch --first-seed 1 --runs 10
```

For each seed it starts a headless `deploy/sim-session.sh --seed N`, arms Pilot and holds neutral until Pilot has read 60 s of quiet gyro for the bias calibration (`--calibrate`, 0 starts at once), runs the GPS-free mission through Pilot's HTTP routes with `sim.gazebo.pilot_operator mission --truth`, stops the session, and scores the run with `sim.gazebo.mission_score`. Gazebo's `pose.jsonl` holds only the latest pose, so the operator samples it in the background (every 20 ms) and writes each new pose to `truth.jsonl`. The scorer reads Pilot's mission evidence, that truth, the seeded course and the session's `contacts.jsonl`, and reports:

- outcome, total time and time per task;
- contacts and the minimum hull clearance from truth (the acceptance runner's rectangle-to-cylinder clearance), against the course minimum;
- the estimate's position and heading error against truth, per task (median, p95, max);
- each true buoy's nearest mapped track, and mapped tracks more than 2 m from every true buoy of their color;
- how far from the dock the boat stopped;
- the gyro bias calibration the mission started with.

A run passes when the mission completes with no contact, clearance at or above the course minimum, and truth without gaps longer than `max_pose_gap_s`. Each seed writes `runs/gazebo/<batch>/seed-N/` (session log, Gazebo files, Pilot evidence, truth, operator result, `score.json`), and `summary.json` holds one row per seed and the averages. Score a single run by hand with `python3 -m sim.gazebo.mission_score --evidence RUN.jsonl --truth truth.jsonl --seed N --contacts contacts.jsonl`.

## Verification

Windows evidence for the Gazebo working tree based on `61b7a6d` (2026-12-05). `python -m unittest discover -s tests` passed twice and `python -m unittest discover -s tests -v` passed once, each with 629 tests and 29 skips. The 14 Gazebo tests cover SDF generation, seeded layout, bridge mappings, legacy frame and IMU reads, telemetry conversion, watchdog faults, and acceptance evidence. One earlier full run hit a file-sharing error in the existing perception heartbeat test. The Python 3.12 grammar check, the course generator CLI and `git diff --check` also passed.

### Linux evidence (2026-12-07)

Razer laptop, Debian forky with the `roboat-noble` Ubuntu 24.04 distrobox, ROS 2 Jazzy, Gazebo Sim 8.15.0, VRX `jazzy` at `7609d1bd90ce7edb29d040a082f949e8b089c864`, RTX 5060 Laptop GPU on NVIDIA 620.70.10.

- **Rendering and rate.** `nvidia-smi` listed both `gz sim server` (headless EGL) and `gz sim gui` on the RTX 5060. Real-time factor stayed at 1.00 with the window, all six cameras, perception and JPEG previews. Perception latency p95 was about 5 ms per frame.
- **World.** `gz sdf -k` accepts the generated world after the hull's collision and visual got distinct names. The hull floats, the gate buoys are detected and stereo-ranged (9.1 m measured against 9.22 m true), and the ZED IMUs write at about 390 Hz with |a| 9.80 m/s².
- **Pilot drive.** Through Pilot's HTTP routes: forward 0.5 at 50 % power gave PWM 63 on all four thrusters and 0.88 m/s, which the thrust table predicts. Positive turn yaws to starboard. No contacts on straight runs.
- **Hull calibration.** A mission's thrust fraction is Minn Kota plus U92 PWM per side over 255 (`runner.thrust_record`), so with all motors 1.0 is both pairs at half PWM. The drag in `config/course-gazebo-vehicle.json` (linear 8.1, angular 2.05) makes Gazebo match the thrust table and the allocation's 1.6 rad/s per unit turn on that scale (`test_hull_dynamics_match_the_mission_thrust_and_turn_models`). Before this, Gazebo moved at half the predicted speed and the GPS-free estimator drifted 4.6 m and went invalid in the slalom. All four thrusters at full PWM now reach 3.6 m/s, where the mission's fraction saturates at 1.0; keep mission power at or below 50 % with all motors until the thrust table is measured.
- **Mission through Pilot** (`sim.gazebo.pilot_operator mission`, GPS-free, default course). After the hull calibration and matching the estimator to the hull lag and gyro (the lag had bent the slalom approach into the clearance abort), Gate → Slalom → Return completes with zero contacts in about 228 s (gate 22–23 s, slalom 97–100 s, return 108–111 s). Two scored runs of seed 1 with `sim.gazebo.mission_batch` before the far-range change ended 2.5 m and 0.9 m from the dock, with estimate errors up to 2.8 m and 1.4 m; the recorded boat maps showed far stereo ranges biased for seconds at a time, which led to the 12 m bearing-only limit in [localization-ekf.md](localization-ekf.md). Earlier runs found that the default blue HSV range took in VRX's teal water (H 98), so blue buoys merged into the water; blue now starts at H 103.
- **Seeded mission batches** (`sim.gazebo.mission_batch --first-seed 1 --runs 10`, scored against Gazebo truth). Batch `20261207-175918` (staged slalom, cruise 0.36): 7 of 10 passed, zero contacts, 228 s mean (gate 23 s, slalom 97 s, return 107 s). Seeds 3 and 5 aborted when the hull reached a slalom staging point turned 40–55° and its widened envelope tripped the clearance check; seed 8 lost the estimate on a gap in the Gazebo gyro stream (the loss reason now says which check failed). Batch `20261207-185305` (weaving slalom, gate pursuit, per-task speeds, return lane): 10 of 10 passed, zero contacts, 142.8 s mean (gate 15.2 s, slalom 56.7 s, return 70.1 s), minimum hull clearance 0.72 m, 0.51 m mean from the dock (0.83 m worst), estimate error up to 2.3 m and 4.2° against truth.
- **Split layout on one machine.** `sim-session.sh --jetson 127.0.0.1` with a stand-in for the Jetson side (client bridge, perception and Pilot on port 8081 with `--gazebo 127.0.0.1`) drove the hull at 0.88 m/s through static ROS peers.
- **ROS.** `ros2 launch roboat_bringup bringup.launch.py use_sim:=true enable_localization:=true enable_autonomy:=true` against Gazebo published `/roboat/boat_map` (31 Hz), `/roboat/local_state` (20 Hz), `/roboat/mission_status` (10 Hz) and Pilot's `/roboat/pilot_state` (5 Hz). `tests/ros_smoke.py` passed.

### Pending

On the Jetson: the split session over the hotspot (clock sync first), headless Gazebo on the Orin if wanted, and camera throughput over DDS. In Gazebo: a deliberate buoy contact, dropping each network direction during a drive, and the acceptance runner once a mission adapter exists. Mass, drag, inertia, thrust scale, camera calibration and buoy dimensions are placeholders until measured, so Gazebo results are not performance claims.
