# Roboat Ground Control

Ground Control brings Pilot, Testing, Sensors, Logs, and Settings into the same website. Pilot remains the control process. A separate loopback recorder handles experiment data, so sensor or archive work cannot hold the Uno command lock.

## Run the local preview

From the repository root:

```powershell
python -m roboat.simulation.gcs_preview
```

Open [Ground Control](http://127.0.0.1:8090/) and enter the preview password `preview` for Testing, Logs, and GPS position. The preview binds only to this computer and rejects Real time requests. Its recorder listens on loopback port 8091. It writes to `runs/gcs-preview/` and labels synthetic observations as simulated.

1. In **Pilot**, use the existing Map, Cameras, Telemetry, and control bindings. The top navigation keeps Pilot status, recording state, and **E-STOP** visible. Leaving Pilot ends its local drive or actuator session.
2. In **Testing**, choose a category, experiment, and sources. Start recording, add event markers, then stop recording. Recording commands go to the recorder. Motor and actuator commands stay in Pilot.
3. In **Sensors**, inspect active and missing sources. JPEG frame status comes from the shared camera provider. **Settings** also controls display units and preferred camera in this browser.
4. In **Logs**, filter recordings, review reports, replay raw observations, compare runs, or export CSV, JSON, and JSONL.

## Data paths

| Source | Data path |
| --- | --- |
| Arduino Uno | Pilot already owns the serial link. The recorder reads requested and applied PWM through Pilot status. |
| ZED cameras | Pilot opens each configured preview once. JPEG routes and camera health are shared with Testing and Sensors. Intentional preview throttling is distinct from dropped capture frames. |
| OAK-D Pro W | The optional `server.py --oak-preview FILE` reads a recent bounded JPEG. The `roboat.sensors.oak_preview` provider owns the camera and publishes the file by atomic replacement. |
| USB GNSS | The recorder keeps receiver ground speed, position, UTC, and host receipt time. GGA can add fix quality, satellites, and HDOP. GST can provide an estimate in meters when the receiver emits it. |
| IMU | The recorder interface accepts sensor-frame measurements. Live orientation, camera sharing, and installation alignment still need validation. |
| Network and computing | The recorder samples measured Pilot loopback HTTP latency and available CPU, memory, and disk capacity. The website measures its own browser round trip. Wi-Fi range, packet loss, GPU load, and thermal values need independent measurement sources. |
| Electrical and radar | Unavailable until corresponding adapters and sensors are validated. Estimated current stays labeled separately from measured current. |

The same-origin REST service forwards only explicitly listed experiment routes. Protected GPS, recordings, and recorder mutations use the existing Pilot password. A small, bounded WebSocket streams public Pilot and recording status. Camera previews use separate JPEG requests, and the safety path does not depend on the WebSocket.

The GPS map works with a local PNG tile directory, `z/x/y.png`. Pass `--offline-tiles PATH` to the preview or Pilot. The map displays the recorded track without a basemap when tiles are absent. Its uncertainty overlay requires a valid receiver estimate. The **Local Sensor View** keeps the existing boat-relative gate and perception observations. Camera coverage, depth, thermal and real radar layers still depend on validated inputs.

## Verify before a future Jetson rollout

```powershell
python -m unittest discover -s tests -v
```

The Pilot serves the GCS and uses `--gcs-lab-port` to reach the independent recorder on loopback. The existing propulsion recorder installer remains the basis for a Jetson deployment. Confirm camera session ownership and serial device identities before enabling hardware sources. For a ZED SDK-only IMU test, run the recorder separately and release the corresponding camera preview first.

The preview and release keep experiment recording independent of the pilot. Validate GPS accuracy fields, camera concurrency, OAK PoE, installed IMU calibration, and physical STOP on the Jetson with propulsion isolated. Radar, FLIR, full Wi-Fi measurements and actual electrical data need their own bench evidence.

## Optional hardware tools

For the OAK provider, identify the camera on the PoE network first. Install DepthAI v3 in an isolated environment that can import OpenCV. The Jetson's prepared interpreter is `~/roboat-gcs/hardware/oak-venv/bin/python`. Run the module with the verified IPv4 address and camera device ID:

```bash
~/roboat-gcs/hardware/oak-venv/bin/python -m roboat.sensors.oak_preview \
  --ip <verified-camera-ip> --device-id <verified-device-id> --output <shared-jpeg>
```

The actual camera address, PoE link and valid live frames still need a bench check. The two ZED previews work through V4L2. This Jetson reports L4T 39.2.2. Stereolabs lists ZED SDK 5.6 for the L4T 39.2 branch. SDK depth and IMU need the matching installer, USB link checks, and a single camera owner. [Stereolabs supported platforms](https://docs.stereolabs.com/docs/development/zed-sdk/supported-platforms)

Exercise the U92 normalized commands offline with `python -m roboat.simulation.u92_control --help`. The fixture covers forward, reverse, differential thrust, STOP, and timeout. Live integration needs the specific ESC model, its configured command type and neutral/failsafe behavior, the controller board and signals, and a supervised neutral/STOP check before energizing propulsion.
