# Run Roboat without hardware

From the checkout, use Python 3.11 or newer. The simulator, dock receiver, and report generator use the standard library. They run without the pilot service or a connection to the boat.

## Generate a rehearsal and replay it

Run from PowerShell with a new run ID each time.

```powershell
$revision = git rev-parse --short HEAD
python -m roboat.simulation.demo runs rehearsal-01 --revision $revision --profile config/roboat-hull-reported.json
python -m roboat.simulation.course report runs/rehearsal-01/boat/gate.jsonl runs/rehearsal-01/gate.html
python -m roboat.simulation.course report runs/rehearsal-01/boat/slalom.jsonl runs/rehearsal-01/slalom.html
Start-Process runs/rehearsal-01/slalom.html
```

The report opens offline. Scrub the timeline, replay the boat track, or jump to a phase change. It shows simulated PWM, hull clearance, range validity, and visible buoys. The boat and dock folders are sealed independently. Store generated reports beside the sealed folders to preserve checksums.

Use `--gate-case missing_buoys`, `narrow_gate`, or `invalid_range` to rehearse a stop. A Gate fault prevents the transition into Slalom. The mission log flags other tasks that still need datasets, field evidence, or judge review. The Launch fixture and its practice subtotal are synthetic.

```powershell
python -m roboat.simulation.course suite --course gate --count 100 --profile config/roboat-hull-reported.json
python -m roboat.simulation.course suite --course slalom --count 100 --profile config/roboat-hull-reported.json
python -m roboat.core.run_manifest verify runs rehearsal-01 boat
python -m roboat.core.run_manifest verify runs rehearsal-01 dock
```

The suites exercise a deterministic differential-thrust model and a rectangular hull envelope. The reported hull profile uses 96 × 40 in. Replace it with measured loaded geometry once available. Drag, wind, depth errors, sensor timing, and stopping distance still need comparison with recorded trials.

## Simulate wireless sensor reception

Start the dock receiver in one terminal and the ESP32 simulator in another.

```powershell
python -m roboat.telemetry.dock runs/dock-demo.jsonl --run-id dock-demo --revision local
```

```powershell
python -m roboat.simulation.esp32 --count 60 --skip 10 --invalid 20
```

Open the [local dock dashboard](http://127.0.0.1:8090/) for the lux chart, missing sequence count, age, and CSV. Use `--boot-id NAME` to simulate a reboot. The append-only JSONL log is the source for duplicate detection after receiver restart. Use a separate unsealed path for each live ingest run.

For a future physical adapter, send one version-1 JSON sample per request to `POST /api/v1/samples`. The validator in `roboat/sensors/environment.py` is also usable for a future USB parser. Set `lux` to null for an invalid measurement. Sequence numbers increase within a boot. Capture uptime and transmit uptime use the same device clock. Wall-clock receive time belongs to the dock. Reported sample age adds elapsed dock time to capture-to-send delay. Measure network delay separately during commissioning.

```json
{"schema_version":1,"device_id":"simulated-light","boot_id":"boot-01","sequence":0,"uptime_ms":1000,"transmit_uptime_ms":1000,"lux":550,"valid":true}
```

The receiver defaults to loopback. For the EAP225 test, use a stable dock IP on the private test LAN and explicitly bind to that IP after verifying reachability. Use the ESP32 as a 2.4 GHz client. Keep Wi‑Fi configuration and board-specific pin assignments outside the shared packet schema. Bench checks still include actual light calibration, application latency, enclosure behavior, and expected dock range.

## Replay in ROS 2 Jazzy

Validate a recording without installing ROS.

```powershell
python -m roboat.simulation.ros_replay runs/rehearsal-01/boat/slalom.jsonl --dry-run
```

On a Jazzy machine, source the ROS setup and run the same command without `--dry-run`. The replay publishes `/roboat/sim/pose`, `/roboat/sim/record`, and `/roboat/sim/illuminance`. Pose uses ROS forward/left coordinates. Headers use publish time and the record topic preserves original capture time and validity. For dock logs with multiple devices or resets, select one `--source` and `--boot` per replay. These topics have no command subscriber.

## Verification and remaining work

- The standard Python suite exercises gate and slalom regression cases, the dock HTTP interface, mock scoring, archive checksums, and ROS coordinate conversion.
- GitHub CI includes a Jazzy publish/subscribe smoke test. The Windows development environment has no native ROS runtime.
- The physical Uno, cameras, ESP32, AP range, launcher inspection, and competition eligibility need separate evidence. Optional GNSS, radar, thermal, extra cameras, and additional mechanisms remain inventory or field work.
