# Roboat Ground Control

Ground Control brings Pilot, Testing, Sensors, Automation, Logs, and Settings into the same website. Pilot remains the control process. A separate loopback recorder handles experiment data, so sensor or archive work cannot hold the Uno command lock.

## Run the local preview

From the repository root:

```powershell
python -m roboat.propulsion.lab --simulate --port 8091 --runs runs/gcs-preview
python server.py --simulate --simulation-only --port 8090 --gcs-lab-port 8091 --pilot-password-file PATH
```

Run the two commands in separate terminals. `PATH` is a private file outside the checkout holding a test password on one line. Open [Ground Control](http://127.0.0.1:8090/). Viewing Testing, Sensors, Automation, Logs, Settings, camera feeds, and GPS needs no password. Use the test password for Pilot controls, Automation commands, saving sensor positions or sampling settings, and saving satellite tiles. `--simulation-only` binds the preview to this computer and rejects Real time requests. The recorder fixture writes to `runs/gcs-preview/` and labels its synthetic observations as simulated.

### Simulation is Gazebo

**Simulation** drives the [Gazebo + VRX](gazebo.md) vessel and nothing else. Pilot's mixer output for both Minn Kotas and both U92s goes to Gazebo's four thrusters over ROS 2, under the same lease, 0.35 s link lapse, 60 s idle disarm and STOP rules as the boat. Gazebo's ZED, OAK and third-person **Gazebo view** cameras appear as Sensors camera cards and Pilot camera previews while Pilot is in Simulation. Gazebo's GPS, pose and IMU feed the GPS map, Go to point, the Sensors IMU cards and the missions, and its perception map feeds **Map**.

| Setting | Effect |
| --- | --- |
| `--gazebo auto` (default) | Read the Gazebo file bridge in `--gazebo-output-dir` (default `ROBOAT_GAZEBO_OUTPUT`, else `roboat-gazebo` in the system temp directory) on this machine. |
| `--gazebo HOST` | Same, and add `HOST` (IP or DNS name) to the ROS 2 static peers for Pilot's command publisher. `ROBOAT_GAZEBO_HOST` sets the default. |
| `--gazebo off` | Simulation has no simulator. |
| `--ros-bridge auto\|on\|off` | Pilot's ROS 2 command gate (below). `auto` starts it only when `rclpy` and `roboat_msgs` import. |

The connection text reads **Simulation · Gazebo** while the bridge heartbeat is fresh, **Simulation · Gazebo, no commands** when ROS 2 isn't sourced for Pilot, and **Simulation · No simulator connected** otherwise. With no simulator, arm, drive and STOP still work and every applied output is zero. If the Gazebo session drops, restarts or first appears while Pilot is armed, Pilot disarms ("Gazebo disconnected. Arm again to drive."), and the Gazebo host watchdog zeros the thrusters within 0.35 s. Real time never constructs the Gazebo link, and in Simulation the Uno only receives STOP and neutral frames. On the Jetson, `roboat-live` keeps starting in Simulation. Its private `/tmp` means it shows **No simulator connected** until it is pointed at a Gazebo bridge directory with `ROBOAT_GAZEBO_OUTPUT`.

### ROS 2 command gate

With the ROS bridge running, Pilot subscribes to `/roboat/cmd_vel` (`roboat_msgs/VelocityCommand`) and publishes `/roboat/pilot_state` (`roboat_msgs/PilotState`) at 5 Hz. A command is only a request. Pilot applies it only during an operator-started ROS drive run with the same rules as a mission:

| Route under `/api/gcs/ros/` | Rule |
| --- | --- |
| `POST start` | Pilot password, same-origin browser, `X-Pilot-Lease`, armed motor link, neutral drive packet, bridge running. Real time requires `"confirm_real_time": true`. Returns `heartbeat_token`. |
| `POST heartbeat` | Send `{"heartbeat_token": ...}` several times per second. The first heartbeat is required before any thrust, and 1 s without one ends the run. |
| `GET state`, `POST stop` | State is open on the listener host. Stop is the normal Pilot STOP and disarms. |

Commands must be valid, finite, stamped in Unix wall time within 0.3 s, and newer than the previous sequence. The first accepted command locks the drive run to its run ID and source, and Pilot ignores every other publisher until the next run. A fresh, in-sequence command from that publisher marked invalid sets neutral at once. Surge and counterclockwise yaw rate map back to forward thrust and a port turn through the same allocation model missions use (the `thrust-speed.json` table and the Guidance yaw rate per unit turn, latched when the run starts), so a ROS-driven mission gets the thrust the in-Pilot mission would apply. The operator's **Thrust command**, budget, motor selection and balance still limit the output. A gap of 0.3 s in commands holds neutral. Manual input, STOP, lease or motor-link loss, the 0.35 s operator-link lapse and the 60 s idle disarm end the run. Without ROS, Pilot behaves exactly as before.

1. In **Pilot**, use the existing Map, Cameras, Telemetry, and control bindings. The top navigation keeps Pilot status, recording state, and **E-STOP** visible. Leaving Pilot keeps the drive session armed but sends neutral, so the motors stop; it ends the servo session. If drive packets stop for 0.35 s the server holds every motor at zero ("Link paused · motors stopped") and thrust resumes only after a neutral packet; after 60 s without packets it disarms. Closing the page, STOP, Esc, Xbox B, a mode change and the Monitor layout still disarm at once.
2. In **Testing**, choose a category, experiment, and sources. Select **Camera** for live previews while testing. Start recording, add event markers, then stop recording. Recording commands go to the recorder. Motor and servo commands stay in Pilot.
3. In **Sensors**, inspect active and missing sources. Camera cards show live previews, timestamps with their time source, and frame age. The OAK depth preview adds distance statistics and the fraction of pixels with valid depth when configured. The two ZED IMU cards show measured sample rate, age, acceleration magnitude, gyro axes, and IMU temperature. The GNSS card distinguishes a valid fix, a connected receiver with no fix, a stale stream, a disconnected receiver, and a receiver that has not reported since the recorder started. It shows satellites used and in view and the data age. Ground speed and position come only from valid, current fixes.
4. In **Logs**, filter recordings, review reports, replay raw observations, compare runs, or export CSV, JSON, and JSONL.
5. In **Settings**, choose display units and a preferred Pilot preview, set sampling under **Cameras and sampling**, or edit and save geometry under **Sensor positions**. See [sensor mounting geometry](localization.md#sensor-mounting-geometry).

## Settings

**Cameras and sampling** has independent capture profiles and preview limits for ZED 1, ZED 2, and OAK color. OAK depth uses a 640×400 stream with a selectable capture rate. OAK IMU selects an accelerometer and gyro rate profile. The ZED IMUs publish windows at 20 Hz by default, with a selectable range of 1–50 Hz. The cameras keep sending about 400 HID samples per second at every publish setting. GPS selects 1, 2, 5, or 10 Hz, with a 10 Hz default on the Jetson.

Enter the Pilot password and select **Save** to apply changes live. **Reset all to Max** sets the draft back to the defaults. Select **Save** to apply that draft. Each changed ZED temporarily pauses its own preview while it opens the new profile. A change to OAK color, depth, or IMU briefly pauses all three OAK feeds while their shared pipeline rebuilds. The **Applied** column updates from live measurements and shows fallback reasons when available. For GPS, an acknowledged navigation rate and the observed RMC cadence are shown separately, including while the receiver searches for a fix. GPS retries slower settings after an explicit rejection and reports when the receiver gives no acknowledgement.

**Max (default)** uses the service's startup flags and existing profile ladders. On the Jetson, the ZEDs start at HD720 60 fps on USB 3 or VGA 30 fps on USB 2. The OAK requests 1280×800 color and 640×400 depth at 60 fps, up to 30 fps color previews, and up to 500 Hz accelerometer and 400 Hz gyro. Selecting a specific profile starts at that entry or the first compatible entry on a known USB link. The service tries lower entries if acquisition fails.

Pilot stores the versioned requests in `$STATE_DIRECTORY/sensor-settings.json` (normally `/var/lib/roboat-gcs/sensor-settings.json`) or `~/roboat-gcs/config/sensor-settings.json` off systemd. `--sensor-settings PATH` overrides the path. To share a different file, pass the same flag to OAK, ZED IMU, and the recorder. Those services check about once per second and keep their current settings if the file becomes unavailable or invalid. Pilot reapplies both saved ZED settings if a live apply or the file replacement fails. A save from an older version requires reloading the editor.

**Magnetometer** collects up to 60 seconds of spin data from one ZED. Calibration stays bound to the USB serial when available and to the ZED source name otherwise. Recalibrate older files that lack the camera identity or reference axis. Disarm drive and servo controls and wait for any pending Uno STOP before calibrating. Arming or starting Go to point cancels collection. At the deadline Pilot fits the collected samples or reports failure, including when the ZED stops reporting. GPS alignment counts distinct fixes above 0.8 m/s during confirmed forward travel.

### Tuning sections

**Perception** exposes blob filtering, each color class's HSV bounds and measured height, and the live process's field of view, nominal lens, water-plane height, camera poll interval, frame age, map heartbeat, and merge distance. Leave a buoy height blank to disable size ranging for that class. Hue uses OpenCV's 0–179 scale. The red class has two ranges so it can span the hue wrap. The detector's configuration version and explanatory note stay in the repository file.

Each field shows its unit, default, limits where applicable, and when it takes effect. Enter the Pilot password and select **Save**. **Reset to defaults** immediately saves that section's defaults. **Reload settings** fetches the latest saved version after a conflict. Perception picks up a valid save or reset within about a second, clears detections from the prior settings, and fills the map with fresh frames. Save detection logs with `--log` to capture the tuning version used for each successful frame.

Pilot saves overrides in `$STATE_DIRECTORY/tuning.json` (normally `/var/lib/roboat-gcs/tuning.json`), and the deployed Perception service reads that same file. Off systemd, both default to `~/roboat-gcs/config/tuning.json`. For a local preview with its own state, give both `server.py` and `python -m roboat.perception.live` the same `--tuning PATH` or `ROBOAT_TUNING`. An explicit runtime flag overrides its saved field, and an explicit custom `--colors` file replaces the detector settings for that process. That lets recording and replay keep using their own color profile. The live watcher retains its last valid configuration during a read failure. Use the Settings reset to remove overrides.

**Autonomy** exposes the mission thrust caps, estimator slow/hold limits, search spacing and timeout, buoy radius and association distance, gate and slalom geometry and clearances, the return dock radius, and the task, hold and mission timeouts. **Guidance** exposes the heading controller gains and derivative filter, speed shaping, Go-to-point limits and the allocation model. **EKF** exposes the estimator's initial uncertainty, process and measurement noise, innovation gates and validity limits. A save is checked with the consumer's own validation, so a value a mission would reject (for example cruise thrust above the thrust limit, or a gate narrower than the hull) is refused with the reason.

Fields marked live apply to a running mission within about a second and are recorded as a `tuning_applied` mission event with the section versions. Other fields take effect at the next mission start, which records the versions in `mission_start`. The estimator safety limits (both hold limits and the degraded-estimate thrust) may only tighten during a run; a looser save waits for the next mission. The hold limits are capped at the EKF's own validity limits (2 m and 0.5 rad by default). Pilot's Settings routes, missions and Go to point share one store: `server.py --tuning PATH`, else `ROBOAT_TUNING`, `STATE_DIRECTORY` or the home default. Go to point uses the **Guidance** section the same way as missions: live gains apply during a run, and the allocation fields wait for the next start. The run threads read the file outside Pilot's lock, at most once a second.

#### Register a section

Add `config/tuning/<section>.schema.json` with the section's `id` (lowercase and dash-separated), `label`, positive integer `version`, and `fields`. The menu discovers deployed schemas when Settings opens. Use a `defaults_file` under `config/` or supply each field's `default` inline. With a defaults file, field `key` paths such as `/controller/kp` or `/classes/0/height_m` select values in that JSON. Array indices refer to slots already present in the defaults file. Use `optional: true` to hide a section until its defaults file exists. The optional **EKF** schema reads defaults from `config/ekf.json`. An explicit `tuning_schema` object in that file takes precedence. Autonomy and Guidance use the same mechanism with `autonomy-course.json` and `guidance.json`.

Each field includes `key`, `label`, `unit` (empty for unitless), `type`, `help`, and boolean `live`. Numeric types are `number` and `integer`, with inclusive `min`, `max`, and a positive `step` measured from `min`. Use `step: "any"` for continuous values. Use `enum` with a list of string choices, `boolean` for flags, or `string` with `max_length` for text. Use `nullable: true` if unset is meaningful and `group` to label related fields. Section-level `ordered` pairs enforce low ≤ high. Bump the schema version when its fields, defaults, or validation rules change, and restart consumers when deploying the new schema. If an existing deployment has incompatible overrides, migrate the affected keys in its state file as part of that schema change.

Consumers read a section through `TuningWatcher(TuningStore(path), section_id)` and turn a snapshot into their native configuration using `watcher.configuration(snapshot)`. For mission-owned settings, capture `start = watcher.mission_start()` when starting the mission and pass it to `watcher.poll(mission_start=start)` during the run. Fields marked `live: false` stay at their mission-start values. If a live change would fail validation when combined with deferred values, the watcher returns the mission-start snapshot. Mission owners and ROS wrappers must use this hook before exposing deferred fields. For example, build `EkfConfig` from the EKF snapshot's fields at estimator initialization, omitting the repository's `version` and `note` metadata.

The API uses `GET /api/gcs/tuning` for section schemas, `GET /api/gcs/tuning/<id>` for current values, and `GET /api/gcs/tuning/<id>/defaults` for defaults. Send `POST /api/gcs/tuning/<id>` with `version`, `schema_version`, and all `values`. Send both versions to `POST /api/gcs/tuning/<id>/reset`. Reads check Host. Writes also require the Pilot password and the Ground Control page's Origin. A stale state or schema version returns 409.

## Data paths

| Source | Data path |
| --- | --- |
| Arduino Uno | Pilot owns the serial link. The recorder polls Pilot status for requested and applied PWM and safety state every 50 ms (20 Hz). It publishes changes and repeats unchanged samples every 0.5 s. |
| ZED cameras | Pilot opens each configured preview once. Testing and Sensors share the RGB feeds and camera health. The host timestamps frames on receive. Intentional preview throttling is distinct from dropped capture frames. ZED depth requires the ZED SDK. |
| OAK-D Pro W | The `roboat.sensors.oak_preview` provider owns the camera. Pilot reads its JPEG via `--oak-preview FILE` and reports the host file write time. With stereo depth enabled, Pilot also serves the depth JPEG and host-receive timestamp from `--oak-depth-dir DIR`. |
| USB GNSS | The recorder keeps receiver ground speed, position, UTC, and host receipt time. GGA can add fix quality, satellites, and HDOP. GST can provide an estimate in meters when the receiver emits it. |
| IMU | The recorder uses OAK IMU measurements on the Jetson. A separate HID publisher supplies the two ZED IMU cards while Pilot owns both V4L2 video devices. |
| Network and computing | The recorder samples measured Pilot loopback HTTP latency and available CPU, memory, and disk capacity. The website measures its own browser round trip. Wi-Fi range, packet loss, GPU load, and thermal values need independent measurement sources. |
| Electrical and radar | Unavailable until corresponding adapters and sensors are validated. Estimated current stays labeled separately from measured current. |

The same-origin REST service forwards only explicitly listed experiment routes.

### ZED 2i IMUs in Sensors

`roboat-zed-imu.service` uses system Python and the ZEDs' Linux `hidraw` interfaces. It identifies ZED 1 by USB port `2.1` and ZED 2 by port `4.1.1`, matching Pilot's V4L2 paths even if the kernel changes device numbers. The publisher reads each stream at the camera's rate and atomically replaces `~/roboat-gcs/hardware/zed1-imu.json` and `zed2-imu.json` about every 50 ms. Pilot reads them from that directory by default. `--zed-imu-dir DIR` can point Pilot to snapshots elsewhere. Sensors marks a window stale after one second and hides its readings until a fresh window arrives.

Each window includes the last valid report's device timestamp and host receive time, the count and rate of fresh samples, and mean acceleration and gyro in the raw sensor frame. Acceleration includes gravity. Yaw rate projects gyro onto estimated up when the acceleration magnitude is near 1 g. Magnetometer and environmental readings appear in windows that receive new values. The publisher reads the firmware release from USB sysfs to scale pressure and relative humidity. If the release is unavailable, it reports raw counts with a note. The USB port and available serial are included in each snapshot. The files are available to a future multi-IMU recorder. The deployed lab's `imu` source remains OAK.

On-boat acceptance is pending. With Pilot showing both V4L2 feeds, confirm approximately 400 Hz for each ZED IMU and approximately 9.8 m/s² while each camera is stationary. Check that unplugging and reconnecting each camera returns fresh readings to the same card and that the other IMU keeps reporting.

## Access on the Roboat network

Join the Roboat Wi-Fi and open `https://roboat.local/` on a phone or laptop after the Jetson easy-name setup. The direct-IP fallback is `https://10.42.43.1:8443/`. Trust the new `/etc/roboat/tls/roboat-pilot-ca.crt` on each device after setup. [Windows CA trust steps](../README.md#set-up-the-easy-name-and-trust-the-ca)

- **Phone Monitor.** A touch screen up to 900 px wide, or up to 500 px tall in landscape, opens the Monitor layout. It shows the map, cameras, telemetry, history, Testing, Sensors, Logs, and Settings. It hides the Pilot password, operating mode, arm controls, E-STOP, and control bindings. A Pilot session that is active when the screen becomes a Monitor is stopped.
- **Laptop Pilot.** A mouse or trackpad screen keeps the full Pilot view. The live Pilot starts in Simulation with propulsion and the servo disarmed.

Old `/mobile` and `/mobile/` bookmarks lead to the Pilot tab of the same website, which opens in Monitor layout on supported touch screens.

Anyone on the Roboat Wi-Fi or the Jetson itself can read Ground Control data without a password, including GPS position, recordings, and exports. They can also start and stop recordings and add markers and notes. These recorder commands do not drive motors or move the servo.

- Arm, drive, mode changes, STOP, servo commands, Automation commands, sensor settings and position saves, and satellite prefetch require the installed Pilot password. Enter it on the Pilot tab before switching to Settings, Automation, or the GPS map tools.
- In Pilot, click **Up** or **Down** to move the servo once. **T** and **X** on an enabled Xbox controller toggle its position. The panel shows the acknowledged command in Real time and the virtual position in Simulation. STOP, disarm, a mode change, or a lost servo heartbeat returns it to **Down**.
- Routes with a Host check accept the listener IP with its port and accept the bare IP on the scheme's default port. Loopback also accepts `localhost` under the same port rules. This blocks DNS-rebinding pages. Use repeatable `--host-alias NAME` or comma-separated `ROBOAT_HOST_ALIASES` to add lowercase DNS names. Each alias is accepted bare, with the listener port, or with the scheme's default port. With an alias configured, an HTTPS listener also accepts its bare IP for port forwarding. Forwarded host headers are ignored, and there is no CORS support.
- Pilot and Go-to-point STOP require an accepted `Host` and the Pilot password. They accept an absent or `null` `Origin` and an absent `Sec-Fetch-Site` or a value of `same-origin` or `none`. An explicit foreign origin, `same-site`, or `cross-site` is rejected. Other writes and the telemetry WebSocket require a matching browser `Origin` and `Sec-Fetch-Site: same-origin` when supplied. Legacy status, map, and camera reads check Host. Recorder JSON request bodies are limited to 4096 bytes.
- A small, bounded WebSocket streams public Pilot and recording status, and the safety path does not depend on it.
- Camera previews use MJPEG with single JPEGs during stream recovery. Pilot's `--camera-preview-fps` defaults to 30 fps and caps browser previews. Sensors displays the selected **Capture profile**, measured **Capture rate**, and separate **Preview rate** and **MJPEG rate**.
- With `--zed-profile auto` (the default), each ZED tries side-by-side HD720 (2560×720) at 60 and 30 fps, then VGA (1344×376) at 100, 60, 30, and 15 fps. On a known USB 2 link, the ladder starts at VGA 30. Pilot checks the actual frame size and requires at least 90% of the requested rate over two-second windows. Use `--zed-profile hd720` or `--zed-profile vga` to restrict the resolution family and `--camera-capture-fps` to limit the requested rate. Sensors reports the **USB link** when sysfs provides it. Pilot reads both eyes continuously and sends only the left eye to the JPEG worker, at up to 1280 pixels wide. [Stereolabs USB 2 limits](https://support.stereolabs.com/articles/5517001133-is-the-zed-backward-compatible-with-usb-2-0)
- The OAK service requests 1280×800 RGB at 60 fps and encodes MJPEG on the device. A startup failure steps down to 1280×800 at 30 fps and then 640×400 at 30 fps. The host measures frames received and publishes at most 30 JPEGs per second. `oak-preview.json` reports the profile, measured rate, and fallback reason. Stereo depth runs at 640×400 and steps down from 60 through 30, 15, and 5 fps if delivery falls below 90% of the requested rate or the profile fails to start. The host publishes depth previews at up to 30 fps as well. The service requests the fastest IMU profile through `--imu-rate max`. Standalone defaults are 1280×800 at 60 fps RGB, up to 30 fps previews, 5 fps depth when enabled, and 100 Hz IMU when enabled.

The Jetson port-443 unit redirects hotspot traffic to the existing HTTPS listener on 8443. To roll back, remove the redirect unit and alias drop-in, restore the hostname, `/etc/hosts` and TLS directory, and restart Avahi and Pilot. [Jetson setup and rollback](jetson-wifi.md#ground-control-easy-name)

The GPS map defaults to **Satellite**. The Pilot server fetches and caches Esri World Imagery, with source credit displayed on the map. The live service defaults to `$CACHE_DIRECTORY/tiles/sat`, and local Pilot defaults to `~/roboat-gcs/tiles/sat`. Use `ROBOAT_TILE_CACHE` or `--tile-cache DIR` to override the cache path. Use `--tile-url TEMPLATE` to change the imagery endpoint or `--no-satellite` to disable the satellite layer. Offline, the server serves cached satellite tiles and the track continues over a plain background wherever tiles are missing. Choose **Plain** for the track alone or **Local tiles** when Pilot has a `z/x/y.png` directory configured with `--offline-tiles PATH`.

Sensor mount saves default to `$STATE_DIRECTORY/sensor-mounts.json` in the live service and `~/roboat-gcs/config/sensor-mounts.json` in local Pilot. Set `ROBOAT_MOUNTS` or pass `--mounts FILE` to override the path. For both paths, the command-line flag takes precedence over the environment override.

Before going on the water, connect the Jetson to IU Guest Wi-Fi, enter the pilot password on the **Pilot** tab, and select **Save map for offline**. This saves zoom levels 14–19 within about 1.5 km of the fix when following the boat, or around the current map centre (about 3,000–4,000 tiles near Purdue Indianapolis). Drag to pan, use the slider, wheel, or pinch to zoom, and select **Follow boat** to recenter on the boat. Indoors or during fix loss, the map reports the receiver state and shows the last known position or starts at Purdue Indianapolis. The uncertainty overlay requires a valid receiver estimate. **Local Sensor View** shows the boat-relative perception observations.

## Automation

Automation runs Go to point, which drives the boat in Real time and the Gazebo vessel in Simulation. The virtual-waypoint vessel was removed with the built-in simulator (2026-12-06).

### Go to point

1. On **Pilot**, select **Simulation**, enter the Pilot password, choose the motors and balance, and arm drive. Release all manual controls.
2. Open **Automation** and tap or click the map. Check the distance and bearing, set the speed limit from 10% to 100% (default 100% of Pilot's per-motor maximum), and press **Start**. In Simulation the map shows the Gazebo boat from its GPS and pose, as on Pilot's GPS map.
3. Keep the Automation tab visible and focused until arrival or press the red **STOP**. For an approved **Real time** trial, keep the props and planned route clear, station someone at the physical kill switch, and confirm both conditions in the panel before each start.

Start requires the Pilot password, a same-origin browser request, and that browser's armed drive lease, a neutral drive packet, and a responsive motor link. A valid GPS fix must be less than 1 second old and report horizontal accuracy below 5 m and ground speed. The target must be within 200 m. In Real time the recorder must supply a real fix, and each start must explicitly confirm Real time. Pilot uses the GPS antenna as its position reference. GPS course supplies heading above 0.3 m/s after two seconds of continuous forward command above 0.1 and at least two distinct fresh fixes. Neutral, reverse, and disarm reset the forward check. Guidance can use fresh OAK or ZED yaw to carry a heading through turns and a calibrated, GPS-aligned ZED magnetometer window up to 0.5 seconds old. To acquire an initial heading it moves straight at up to 40% thrust (or the speed limit, if lower) for up to 15 seconds or 10 m.

The GPS reader requests NMEA GST on the u-blox USB port in RAM and tracks the VALSET acknowledgement when GPS rate configuration is enabled. It matches GST to the fix epoch within one navigation period. Real time requires matching GST accuracy whenever GST has arrived in the past 10 seconds. Otherwise Pilot can estimate accuracy as 3 m × HDOP. The autopilot state reports `gps_accuracy_source` as `measured`, `estimated`, or `simulated`, or `null` when accuracy is unavailable.

Guidance applies the current Pilot motor selection, balance, PWM limits, and estimated current budget. Arrival commands neutral for half a second inside the 2 m radius before reporting **Arrived**. Manual drive input, STOP, Space, Esc, E-STOP, disarm, and a Pilot mode change end the run. Hiding the page, leaving Go to point, or losing focus ends the browser's operator hold. Pilot also stops on a 350 ms drive-link lapse, 1 second without the independent Go-to-point heartbeat, guidance or sensor loss, a geofence violation, 25 seconds without progress, or 5 minutes of run time. A new start is required after any stop.

To configure an optional geofence, place `autopilot-geofence.json` in Pilot's state directory (the systemd `STATE_DIRECTORY`, or the default Pilot config directory `~/roboat-gcs/config`). Provide a local polygon with 3 to 100 distinct vertices in boundary order, for example `{"polygon":[{"lat":39.773,"lon":-86.177},{"lat":39.773,"lon":-86.175},{"lat":39.775,"lon":-86.176}]}`. Pilot reads it at each start and checks both the boat and the target during the run. A missing file means the geofence is disabled. An invalid or unreadable file blocks start. The geofence checks GPS positions, so plan sufficient clearance for fix uncertainty and drift.

The API accepts `POST /api/gcs/autopilot/goto` with `lat`, `lon`, optional `speed_limit` (0.10–1.00), optional `arrival_radius_m` (0.5–20), and `confirm_real_time: true` for Real time. Send the Pilot drive lease in `X-Pilot-Lease`. Send the returned `heartbeat_token` to `POST /api/gcs/autopilot/heartbeat` at intervals shorter than one second. Continue sending Pilot's existing neutral drive packets separately. `POST /api/gcs/autopilot/stop` disarms Pilot and follows the STOP header rules above. `GET /api/gcs/autopilot/state` requires an allowed Host and reports the mode, progress, heading source, requested PWM, and stop reason.

## Verify before a future Jetson rollout

```powershell
python -m unittest discover -s tests -v
```

The Pilot serves the GCS and uses `--gcs-lab-port` to reach the independent recorder on loopback. Pilot is the recorder gateway for network clients and requires the Pilot password to delete saved runs. The recorder trusts local clients that can reach its loopback port. The existing propulsion recorder installer remains the basis for a Jetson deployment. Confirm camera session ownership and serial device identities before enabling hardware sources. For a ZED SDK-only IMU test, run the recorder separately and release the corresponding camera preview first.

With `--live-port` or `ROBOAT_LIVE_PORT` set, Pilot keeps the Uno in monitor mode while Simulation drives Gazebo. The Uno receives zero-output STOP frames and neutral U92 frames when supported. Motor and safety feedback from the monitor use the `uno-monitor` source. Sensors, Testing, and the recorder report the Uno's reason if the link drops. A monitor warning intentionally stays visible across healthy replies and reconnects until Pilot changes mode. Switching to Real time closes the monitor port before opening it for drive.

The preview and release keep experiment recording independent of the pilot. Validate GPS accuracy fields, camera concurrency, OAK PoE, installed IMU calibration, and physical STOP on the Jetson with propulsion isolated. Radar, FLIR, full Wi-Fi measurements and actual electrical data need their own bench evidence.

## Optional hardware tools

For the OAK provider, identify the camera on the PoE network first. The Jetson has an isolated DepthAI v3 environment. Run the provider from the active release with the verified IPv4 address and camera device ID:

```bash
cd ~/roboat-gcs/current
~/roboat-gcs/hardware/oak-venv/bin/python -m roboat.sensors.oak_preview \
  --ip <verified-camera-ip> --device-id <verified-device-id> --output <shared-jpeg> \
  --depth-output-dir <shared-depth-dir>
```

Set Pilot's `--oak-depth-dir` to the same directory to show depth in Sensors and Testing.

The actual camera address, PoE link and valid live frames still need a bench check. The two ZED previews work through V4L2. The HID IMU publisher runs alongside them. This Jetson reports L4T 39.2.2. Stereolabs lists ZED SDK 5.6 for the L4T 39.2 branch. SDK depth needs the matching installer, USB link checks, and a single camera owner. [Stereolabs supported platforms](https://docs.stereolabs.com/docs/development/zed-sdk/supported-platforms)

In Simulation, Pilot's U92 and Minn Kota (MD30C) pairs drive Gazebo's `u92_*` and `minn_*` thrusters through the same allocation. Live U92 control runs through Pilot's **Motors** selector and the Uno's D10/D11 outputs; [HANDOFF_STATUS.md](../HANDOFF_STATUS.md) lists the protocol and the neutral and signal-loss checks still open.
