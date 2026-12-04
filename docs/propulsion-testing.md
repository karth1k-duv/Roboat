# Propulsion Lab

The lab records supervised trials and compares their results. Drive the boat with [Pilot](hardware.md), and use the lab to start or stop **recording**. The lab runs in a separate process and has no drive, arm, STOP, servo, or ESC command route.

## Practice offline

Run from the repository root with Python 3.10 or later. Simulation needs no camera, GPS, Arduino, or Pilot connection.

```powershell
python -m roboat.propulsion.lab --simulate
```

Open [Propulsion Lab](http://127.0.0.1:8084/). Pick a configuration and trial, start recording, give the simulated trial time to run, and stop recording. Repeat to compare speed and yaw across trials. Use CSV for spreadsheets, JSON for the report, and `records.jsonl` from the run directory for replay.

## Connect to the Jetson

The Jetson service listens on loopback port 8084. Keep that same local port when forwarding so the lab can validate the browser's origin. From Windows on the Roboat network:

```powershell
ssh -N -L 127.0.0.1:8084:127.0.0.1:8084 aimmvip@10.42.43.1
```

Open [Propulsion Lab](http://127.0.0.1:8084/) while the tunnel is connected. The Jetson uses its existing Python and pySerial. With a verified u-blox USB connection, invoke the installer from an extracted feature checkout as the Jetson pilot user:

```bash
stage=/path/to/extracted/Roboat
bash "$stage/deploy/install-propulsion-lab.sh" "$stage" <revision> /dev/serial/by-id/<u-blox-device>
```

The installer checks the USB vendor before opening the port and starts a separate boot-enabled service. Find the USB device name with `ls -l /dev/serial/by-id/`. Keep the receiver on its own USB path. The lab reads the Uno feedback through Pilot HTTP on the Jetson and the GPS directly through its own serial port. For an optional ZED trial, validate the installed SDK and camera placement, then add `--zed-serial SERIAL` to a standalone lab launch. Verify camera access alongside the preview before relying on concurrent recording.

The recorder checks motor and safety state in the same Pilot status snapshot every 50 ms (20 Hz), matching Pilot's serial period. It records changes on the next successful poll and repeats unchanged values every 0.5 s.

The Jetson recorder requests 10 Hz navigation on the u-blox GPS with `--gps-rate-hz 10`. The setting lives in RAM and is reapplied when the port reopens. Standalone launches leave the receiver rate alone unless you pass the flag. The installed receiver uses native USB, so the serial port's 38400 baud setting does not limit USB throughput. Concurrent-GNSS rate limits vary by M8 model and enabled constellation pair. Confirm the receiver's configuration and delivered navigation cadence on the boat. [u-blox NEO-M8 data sheet](https://content.u-blox.com/sites/default/files/NEO-M8_DataSheet_%28UBX-13003366%29.pdf#page=6)

The Jetson OAK service uses `--color-size 1280x800 --fps 60 --preview-fps 30 --depth-fps 60 --imu-rate max` and writes `oak-imu.json`. The IMU tries accelerometer/gyro rates of 500/400, 250/200, and 200/200 Hz. It uses calibrated reports when supported and includes the active report types, rates measured from distinct reports, and `acceleration_magnitude_mps2` with each window average. Accelerometer readings are already in m/s². Compare a stationary unit's measured magnitude with local gravity, about 9.81 m/s². Calibrated vectors use the Luxonis right-down-forward frame and raw reports use the sensor frame. The recorder polls the latest averaged observation every 0.1 s. [Luxonis IMU documentation](https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/imu)

For standalone use, pass `--imu-output PATH` to `oak_preview.py` and `--oak-imu PATH` to the lab. `--imu-rate` also accepts 25, 50, 100, or 200 Hz and defaults to 100 Hz. Choose one IMU source per lab launch and use hardware sources only outside `--simulate`.

## Record a supervised trial

1. Select the installed configuration and test type. For an individual diagnostic, write the physical motor ID and the channel it is wired to in the notes. Enter conditions and installation changes in the notes, including wind direction, trim, battery state, controller IDs, and hardware swaps.
2. Start recording with Pilot at neutral. Verify sensor health and confirm a usable GPS fix before scoring a speed run. Leave the launcher unloaded and disabled.
3. Conduct the supervised manual trial in Pilot. The lab captures telemetry throughout. Establish the Minn Kota baseline first with matched straight runs in opposite directions, then turning, stopping and individual diagnostics.
4. Return the boat to a supervised neutral state and end the recording. Exclude trials with unresolved sensor gaps or changed conditions from a direct comparison. Record any excluded trial and its reason.

The [configuration inventory](../config/propulsion-tests.json) tracks MK1 and MK2 on the installed left and right channels, MK3 and MK4 as untested spares, and both U92s. The two-U92 and mixed configurations accept recording metadata. Pilot now drives the U92s on D10/D11 (see [HANDOFF_STATUS.md](../HANDOFF_STATUS.md)); their measured neutral and signal-loss behavior, the second battery, and loaded hull weight remain unverified. The [U92 receiver signal check](u92-signal-check.md) covers offline receiver trace analysis. A 100 Ah capacity does not establish a 100 A continuous discharge rating.

## Data and interpretation

| Source | Captured data | Interpretation |
| --- | --- | --- |
| USB u-blox GNSS | Jetson receipt time, receiver UTC, fix and ground speed | The Jetson clock aligns samples with Pilot. Invalid or stale samples produce gaps. |
| Pilot and Uno | Requested PWM, firmware-applied PWM, mode and estimated current | PWM documents commands and controller feedback. Current estimates are labeled. |
| Optional OAK-D Pro W IMU | Host-receive time, window means for gravity-inclusive acceleration (m/s²) and angular velocity (°/s), and gravity-aligned yaw rate | Vectors use the IMU chip frame. Yaw is positive counterclockwise from above and is available when the mean acceleration magnitude is 7.0–12.5 m/s². |
| Optional ZED IMU | Timestamped angular velocity and gravity-inclusive acceleration | Yaw is in the sensor frame until installation alignment is verified. |
| Future electrical and RPM sensors | Voltage, current, RPM and temperature keyed by asset | The measurement interface accepts provenance. Values stay unavailable while the hardware is absent. |
| Lab | Recording start and stop, selected inventory and conditions | A run records the code revision and configuration used. |

Each trial is stored in `runs/<run-id>/boat/` with `records.jsonl` and a checksum-sealed `manifest.json`. The Jetson stores these under `~/roboat-propulsion/`. Keep raw GNSS recordings private and outside Git.

```powershell
python -m roboat.core.run_manifest verify runs <run-id> boat
python -m roboat.propulsion.analysis runs/<run-id>/boat
python -m roboat.propulsion.analysis runs/<run-a>/boat runs/<run-b>/boat
```

Peak and mean speed use valid receiver samples. Sustained speed uses continuous three-second windows. The acceleration statistic comes from speed changes. Stopping metrics estimate the interval from observing a neutral PWM target to a ground speed of at most 0.2 m/s held for a second. Energy calculation requires paired voltage and current for the same asset and labels the data's provenance. Compare like hardware and run conditions before including these results in the technical report.

## Implementation map

| Files | Decision |
| --- | --- |
| `server.py`, `tests/test_link_mode.py`, `tests/test_actuator.py` | Keep serial I/O outside the Pilot state lock, prioritize STOP at the next exchange, match the simulator rest position to the Uno, and expose read-only requested and applied PWM. |
| `deploy/install-live-pilot-https.sh` | Check staged imports and configured dependencies before restarting Pilot. |
| `roboat/sensors/gps.py`, `roboat/sensors/zed_imu.py`, `tests/test_propulsion_sensors.py` | Isolate device parsing and optional imports from the Pilot and recorder. |
| `roboat/propulsion/acquisition.py`, `recording.py`, `lab.py`, `tests/test_propulsion_lab.py` | Keep passive collection, run state, and HTTP handlers in the lab service. Wrap adapter samples in the shared record format before writing archives. |
| `roboat/propulsion/analysis.py`, `tests/test_propulsion_analysis.py` | Run the same metric calculations offline and for the exported live report. |
| `web/gcs-testing.js` (Ground Control **Testing** tab) | Show recording controls, signal provenance, exports, and comparison charts. `web/propulsion-test.html` now only points the recorder's own page to `/#testing`. |
| `config/propulsion-tests.json`, `deploy/install-propulsion-lab.sh` | Version the hardware inventory and install release-tagged software in a separate service. |
