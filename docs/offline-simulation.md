# Replay Roboat data without hardware

[Gazebo + VRX](gazebo.md) is Roboat's only simulator. Use it for Gate, Slalom, Go to point, missions and acceptance runs, and in Ground Control's **Simulation** mode. The built-in Python course simulator, its rehearsal and report commands, and the Run gate practice were removed on 2026-12-06 (owner decision). This page covers what still runs on a plain Python install: simulated ESP32 dock telemetry and ROS 2 replay of recorded JSONL runs. Unit tests use small deterministic fakes under `tests/` (`fake_gazebo.py`, `mission_harness.py`), not a user-facing simulator.

## Simulate wireless sensor reception

This exercise sends fake light sensor packets between two programs on your computer. Start the dock receiver in one terminal and the ESP32 simulator in another.

```powershell
python -m roboat.telemetry.dock runs/dock-demo.jsonl --run-id dock-demo --revision local
```

```powershell
python -m roboat.simulation.esp32 --count 60 --skip 10 --invalid 20
```

Open the [local dock dashboard](http://127.0.0.1:8090/) for the lux chart, missing sequence count, reading age, and CSV export. This example skips packet 10 and sends an invalid reading for packet 20. Use `--boot-id NAME` to simulate a reboot. The append-only JSONL log lets the receiver recognize duplicate packets after restart. Use a separate unsealed path for each receiver run.

For a future physical adapter, send one version-1 JSON sample per request to `POST /api/v1/samples`. The validator in `roboat/sensors/environment.py` is also usable for a future USB parser. Set `lux` to null for an invalid measurement. Sequence numbers increase within a boot. Capture uptime and transmit uptime use the same device clock. Wall-clock receive time belongs to the dock. Reported sample age adds elapsed dock time to capture-to-send delay. Measure network delay separately during commissioning.

```json
{"schema_version":1,"device_id":"simulated-light","boot_id":"boot-01","sequence":0,"uptime_ms":1000,"transmit_uptime_ms":1000,"lux":550,"valid":true}
```

The receiver defaults to loopback. For the EAP225 test, use a stable dock IP on the private test LAN and explicitly bind to that IP after verifying reachability. Use the ESP32 as a 2.4 GHz client. Keep Wi‑Fi configuration and board-specific pin assignments outside the shared packet schema. Bench checks still include actual light calibration, application latency, enclosure behavior, and expected dock range.

## Replay in ROS 2 Jazzy

ROS lets another program subscribe to a recorded run and receive updates as it plays. The replay reads `course_tick` poses, ZED and fused localization poses, light readings and any other JSONL record. `--dry-run` checks the recording's timeline and ROS message data. You can do this on Windows with plain Python. `RUN.jsonl` below stands for your recorded file.

```powershell
python -m roboat.simulation.ros_replay RUN.jsonl --dry-run
```

To see messages arrive, open two terminals in the checkout on a machine with Jazzy installed. Start the subscriber in the first terminal. The discovery setting in these examples keeps messages on the same computer.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /roboat/sim/pose geometry_msgs/msg/PoseStamped
```

Play the recorded run in the second terminal.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m roboat.simulation.ros_replay RUN.jsonl \
  --wait-for-subscriber 10 --wait-for-topic pose
```

| Topic | What it carries |
| --- | --- |
| `/roboat/sim/pose` | `geometry_msgs/msg/PoseStamped` for each valid course pose. ROS uses positive X forward and positive Y left. |
| `/roboat/sim/illuminance` | `sensor_msgs/msg/Illuminance` for each valid light reading, in lux. Replay a dock log such as `runs/dock-demo.jsonl` with `--wait-for-topic illuminance` to see it. |
| `/roboat/sim/zed_pose`, `/roboat/sim/fused_pose` | `geometry_msgs/msg/PoseStamped` for each valid ZED or fused localization pose. See the [localization guide](localization.md). |
| `/roboat/sim/record` | `std_msgs/msg/String` carrying the original JSON, including source, sequence, capture time, software revision, and validity. Invalid observations still appear here. |

The wait option gives ROS up to 10 seconds to match a subscriber before playback begins. With no `--wait-for-topic`, it waits for the raw record topic. You can repeat `--wait-for-topic` to wait for several subscribers.

For lux, use `ros2 topic echo /roboat/sim/illuminance sensor_msgs/msg/Illuminance` in the first terminal. Replay the dock log in the second terminal.

```bash
python3 -m roboat.simulation.ros_replay runs/dock-demo.jsonl \
  --wait-for-subscriber 10 --wait-for-topic illuminance
```

ROS message headers use publish time. The JSON record keeps the original capture time. For a dock log with multiple devices or resets, select one `--source` and `--boot` per replay. For example, select `--source esp32:simulated-light --boot bench-fixture` for the sample stream above. Delayed light readings replay in device capture order. Older `gate_tick` files recorded before the built-in simulator was removed also publish poses.

All topics publish observation data. The replay does not subscribe to commands or interact with the boat.

## Verification and remaining work

- The standard Python suite exercises the dock HTTP interface, mock scoring, archive checksums and ROS coordinate conversion. Mission Gate and Slalom regressions run against the deterministic test harness in `tests/mission_harness.py`.
- GitHub CI runs the actual replay command in a Jazzy process and checks the received pose, lux, and JSON messages in a separate subscriber process. Windows can run the pure-Python checks and dry run.
- The physical Uno, cameras, ESP32, AP range, launcher inspection, and competition eligibility need separate evidence. Optional GNSS, radar, thermal, extra cameras, and additional mechanisms remain inventory or field work.
