# Run Roboat without hardware

Open PowerShell in the Roboat checkout and use Python 3.11 or newer. The simulator runs a practice course and saves one observation per line in JSONL files. You can open those files as an interactive browser report or replay them as ROS messages. The Python simulator, browser report, and dock receiver run without ROS, the pilot service, or a connection to the boat.

## Generate a rehearsal and replay it

The rehearsal runs Gate and then Slalom. It uses the hull dimensions in the profile and labels the output with the current Git revision so you know which code produced it. Pick a new run ID for each rehearsal and use it in all of the commands.

```powershell
$revision = git rev-parse --short HEAD
python -m roboat.simulation.demo runs rehearsal-01 --revision $revision --profile config/roboat-hull-reported.json
python -m roboat.simulation.course report runs/rehearsal-01/boat/gate.jsonl runs/rehearsal-01/gate.html
python -m roboat.simulation.course report runs/rehearsal-01/boat/slalom.jsonl runs/rehearsal-01/slalom.html
Start-Process runs/rehearsal-01/slalom.html
```

| Output under `runs/rehearsal-01/` | What to look at |
| --- | --- |
| `boat/gate.jsonl` and `boat/slalom.jsonl` | Recorded poses, course phases, and simulated observations. The report and ROS replay read these files. |
| `boat/mission.jsonl` | The mission timeline and the tasks that still need datasets, field evidence, or judge review. |
| `dock/rehearsal.json`, `dock/illuminance.csv`, and `dock/launch.jsonl` | The rehearsal summary, synthetic light readings, and the disconnected Launch scoring fixture. |
| `gate.html` and `slalom.html` | Browser reports created by the report commands. Scrub the timeline to see the boat track, simulated motor commands, hull clearance, and buoy observations. |

The rehearsal seals the `boat` and `dock` folders independently by writing a manifest of file checksums. Keep generated reports beside those folders so the archived inputs still verify.

Add `--gate-case missing_buoys`, `--gate-case narrow_gate`, or `--gate-case invalid_range` to the rehearsal command to practice a stop. A Gate fault ends that rehearsal before Slalom starts. Use the suite commands to check many expected outcomes and the verify commands to check the files from one archived run.

```powershell
python -m roboat.simulation.course suite --course gate --count 100 --profile config/roboat-hull-reported.json
python -m roboat.simulation.course suite --course slalom --count 100 --profile config/roboat-hull-reported.json
python -m roboat.core.run_manifest verify runs rehearsal-01 boat
python -m roboat.core.run_manifest verify runs rehearsal-01 dock
```

The suites exercise a deterministic differential-thrust model and a rectangular hull envelope. The reported hull profile uses 96 × 40 in. Replace it with measured loaded geometry once available. Drag, wind, depth errors, sensor timing, and stopping distance still need comparison with recorded trials.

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

ROS lets another program subscribe to the simulation and receive updates as the recording plays. `--dry-run` checks the recording's timeline and ROS message data. You can do this on Windows with plain Python.

```powershell
python -m roboat.simulation.ros_replay runs/rehearsal-01/boat/slalom.jsonl --dry-run
```

To see messages arrive, open two terminals in the checkout on a machine with Jazzy installed. Start the subscriber in the first terminal. The discovery setting in these examples keeps messages on the same computer.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /roboat/sim/pose geometry_msgs/msg/PoseStamped
```

Play the saved Slalom run in the second terminal.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m roboat.simulation.ros_replay runs/rehearsal-01/boat/slalom.jsonl \
  --wait-for-subscriber 10 --wait-for-topic pose
```

| Topic | What it carries |
| --- | --- |
| `/roboat/sim/pose` | `geometry_msgs/msg/PoseStamped` for each valid course pose. ROS uses positive X forward and positive Y left. |
| `/roboat/sim/illuminance` | `sensor_msgs/msg/Illuminance` for each valid light reading, in lux. Replay `runs/rehearsal-01/dock/illuminance.jsonl` with `--wait-for-topic illuminance` to see it. |
| `/roboat/sim/zed_pose`, `/roboat/sim/fused_pose` | `geometry_msgs/msg/PoseStamped` for each valid ZED or fused localization pose. See the [localization guide](localization.md). |
| `/roboat/sim/record` | `std_msgs/msg/String` carrying the original JSON, including source, sequence, capture time, software revision, and validity. Invalid observations still appear here. |

The wait option gives ROS up to 10 seconds to match a subscriber before playback begins. With no `--wait-for-topic`, it waits for the raw record topic. You can repeat `--wait-for-topic` to wait for several subscribers.

For lux, use `ros2 topic echo /roboat/sim/illuminance sensor_msgs/msg/Illuminance` in the first terminal. Replay the dock log in the second terminal.

```bash
python3 -m roboat.simulation.ros_replay runs/rehearsal-01/dock/illuminance.jsonl \
  --wait-for-subscriber 10 --wait-for-topic illuminance
```

ROS message headers use publish time. The JSON record keeps the original capture time. For a dock log with multiple devices or resets, select one `--source` and `--boot` per replay. For example, select `--source esp32:simulated-light --boot bench-fixture` for the sample stream above. Delayed light readings replay in device capture order. Earlier Gate files produced by `roboat.simulation.gate_log` also publish poses.

All topics publish observation data. The replay does not subscribe to commands or interact with the boat.

## Verification and remaining work

- The standard Python suite exercises gate and slalom regression cases, the dock HTTP interface, mock scoring, archive checksums, and ROS coordinate conversion.
- GitHub CI runs the actual replay command in a Jazzy process and checks the received pose, lux, and JSON messages in a separate subscriber process. Windows can run the pure-Python checks and dry run.
- The physical Uno, cameras, ESP32, AP range, launcher inspection, and competition eligibility need separate evidence. Optional GNSS, radar, thermal, extra cameras, and additional mechanisms remain inventory or field work.
