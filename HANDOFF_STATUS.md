# Roboat handoff status (2026-12-04, evening)

Shared context for Codex and Claude. It covers what is on `main` and on the integration branch, what runs on the Jetson, and what still needs the boat. Day-to-day decisions and the detailed evidence log are in [docs/development-handoff.md](docs/development-handoff.md). The task list is in [docs/task-manifest.md](docs/task-manifest.md).

## Completed

- **Batch 2 (G1–G4)** is merged to `main` (2026-12-04, fast-forward from the session branch, which was then deleted):
  - Camera images and OAK depth in Sensors and Testing. Previews stream as MJPEG at 15 fps by default and fall back to single JPEGs while retrying the stream.
  - Sensor mount geometry is versioned and editable in **Settings → Sensor positions**. Saves need the Pilot password and keep the earlier versions. The source of truth is now `config/sensor-mounts.json`; the old YAML file is gone (see Decisions).
  - Satellite GPS map with an offline tile cache. Prefetch needs the Pilot password.
  - Map-based **Automation** tab with a virtual vessel only. Every response carries `motor_output: false`, and tests check that Pilot and serial are never touched.
- **One easy address.** Ground Control is at **https://roboat.local** (port 443, plus 8443 as before). `/mobile` redirects to the main page, which has the phone Monitor layout. `https://10.42.43.1:8443/` still works.
- **Purdue black-and-gold restyle** of Ground Control. It follows indy's spec, is locked to the viewport, and was checked on desktop and phone. Inter v4.1 and JetBrains Mono v2.304 (both SIL OFL 1.1) are bundled in `web/fonts/`.
- **Review fixes** from a Codex review of the whole branch:
  - Mounts and tiles are writable under the service: `StateDirectory` and `CacheDirectory`.
  - The `install-jetson.sh` manifest now includes the new files.
  - The easy-name installer stages TLS before swapping and rolls back automatically on failure.
  - SIGTERM runs the normal stop, which sends the serial STOP first.
  - The new routes check Host and Origin.
  - The Testing chart hides again when Camera is selected.
- **Jetson deployed and tuned** (with indy's OK in the project thread):
  - Release `7cafe34` installed with `deploy/install-gcs.sh`.
  - roboat.local applied.
  - The Jetson rebooted into **MAXN**: 12 cores at 2.2 GHz, and `roboat-max-clocks` still locks clocks at boot.
  - 85 desktop packages purged.
  - 10 background services and timers disabled.
  - The apt cache was cleaned.

## Makerspace bring-up (2026-12-04 afternoon)

- **ZED SDK 5.6.0** (`ZED_SDK_Tegra_L4T39.2_v5.6.0.zstd.run`, the official Stereolabs build for L4T 39.2) is installed in `/usr/local/zed`, with `pyzed` 5.6.0 for the system Python. It was installed with `silent skip_od_module skip_tools`, and the installer is kept in `~/roboat-gcs/downloads/`. Pilot still reads both ZEDs through V4L2, so the SDK lists them as NOT AVAILABLE while Pilot runs. Moving the ZEDs to the SDK, including the ZED IMU and depth, is G5. The Argus/ZED-X daemon warnings only concern GMSL cameras and can be ignored.
- **Release `6bba2ad`** turns on the OAK IMU: the OAK preview gets `--imu-output`, and the recorder gets `--oak-imu`.
- **Sensor states:**
  - Live: ZED 1 and 2, OAK RGB, OAK depth, OAK IMU, network, system.
  - GPS: receiver connected, no fix indoors.
  - Uno motor and safety feedback: only in Real time. Pilot stayed in Simulation.
- **Measured MJPEG over https://roboat.local, 5 s each:**
  - ZED 1: 64 frames (about 13 fps).
  - ZED 2: 65 frames.
  - OAK RGB: 64 frames.
  - OAK depth: 22 frames (about 4.4 fps). Depth stats: median 3.20 m, 87 % valid pixels.
- **Both ZEDs enumerate at USB 2.0 (480M)**, which caps their resolution and rate. Use USB 3 cables on the Jetson's USB 3 ports.
- **New ZED positions** were saved in Settings as version 2 on the Jetson (`/var/lib/roboat-gcs/sensor-mounts.json`; v1 kept):
  - `zed_left`: (0.8509, 0.2032, 0.0762) m with roll 100°.
  - `zed_right`: (0.8509, −0.1778, 0.0762) m.
  - The repo default still holds v1 until the owner confirms the 100° roll.

## In progress

- **Go to point, working tree based on `4b2a774`.** Automation defaults to Virtual. Go to point uses an armed Pilot lease, a separate operator heartbeat, and the normal drive mixer. The Simulation test sends commands through `run_link` and `SimulatedLink` toward a target 30 m east. The Real-time trial is pending. With propulsion power isolated, verify steering and gyro sign, outdoor fix age and accuracy, both stop paths, and neutral on heartbeat loss. For an approved first water run, keep the props and route clear, tether in open water with room to turn, set 10% and a nearby target, and assign a spotter to the physical kill switch before confirming. [Ground Control guide](docs/ground-control.md#go-to-point) · [Guidance and safety tests](tests/test_goto.py)

- **ZED 2i HID IMUs, pending integration, deployment, and on-boat verification.** The publisher reads each camera's HID interface while Pilot uses V4L2 for video. It maps ports `2.1` and `4.1.1` to the two Sensors cards and publishes 50 ms windows. OAK remains the lab's `imu` source. Offline run `zed-hid-imu-windows-20261204` passed 323 tests with both Python discovery commands. Synthetic tests covered report validity and scales, HID requests, USB discovery, 400 Hz input, keepalive, reconnect, Ground Control freshness, and installer wiring. Installer shell syntax and the live and stale JavaScript readouts passed. Desktop and phone rendering remain pending after headless Edge timed out. On the boat, verify simultaneous V4L2 video and approximately 400 Hz for both IMUs, approximately 9.8 m/s² at rest, and recovery after unplugging each camera. [Ground Control guide](docs/ground-control.md#zed-2i-imus-in-sensors) · [HID tests](tests/test_zed_hid_imu.py) · [Ground Control tests](tests/test_gcs_gateway.py) · [Deployment tests](tests/test_deploy_units.py)

- **Uno monitor, pending deployment (`bfe4c3d`).** Simulation keeps the configured Uno port open for STOP and neutral U92 exchanges while the controls stay virtual. Sensors, Testing, and the recorder can show the physical controller feedback with the `uno-monitor` source.
- **Sensor rates and Servo labels, pending merge and deployment (`10055d1`).** Motor and safety share a 20 Hz poll and publish changes with a 0.5 s heartbeat in both Pilot modes. Ground Control uses Servo in operator text.

- **Balanced camera profiles, GPS and OAK IMU, working tree only.** The default ZED ladder starts at HD720 60 fps on USB 3 and VGA 30 fps on USB 2. OAK RGB requests 1280×800 at 60 fps with device MJPEG, and 640×400 depth requests 60 fps with 30 and 15 fps fallbacks. Previews are capped at 30 fps. The OAK IMU requests calibrated reports where available and tries 500/400, 250/200, and 200/200 Hz. The GPS unit requests 10 Hz over native USB. On-boat measurements remain pending for both ZEDs on the shared USB buses, OAK RGB and depth under simultaneous load, OAK rotation, stationary IMU magnitude and achieved rates, and GPS update acceptance and cadence. [Ground Control guide](docs/ground-control.md) · [Propulsion Lab guide](docs/propulsion-testing.md)

## Blocked (needs the boat or sensors)

- ZED, OAK and GPS are not attached at the dorm. Camera routes return 404/503 there, which is expected. Still unchecked: MJPEG frame rate and latency on the real cameras, OAK depth images and statistics, and an outdoor GPS fix with a prefetched satellite map.
- The checks from the 2026-12-03 water test are still open: steering direction, motor selector, U92 neutral and signal loss, balance values, servo travel. See [docs/hardware.md](docs/hardware.md).
- The Jetson clock is not synchronized: `timedatectl` reports no sync, and the clock was about 7.5 h behind. NTP needs an uplink with internet access. Fix it before fusing sensors or comparing logs.

## Next

1. On every phone and laptop, trust the **new** CA from `/etc/roboat/tls/roboat-pilot-ca.crt`. The old CA no longer matches. On Windows, use the README steps. Windows `curl` needs `--ssl-no-revoke` with this private CA.
2. Do the bench check with sensors attached: camera fps and latency in Sensors and Testing, OAK depth, a mount save in Settings, then an Automation run. Automation stays virtual.
3. G5 (ZED SDK as the single owner of each camera) and G6 (extrinsic checks against measured buoys), from the task manifest.

## Decisions

- **Mount file in JSON, not YAML.** The standard library reads it, and atomic, versioned saves need no new dependency. Saved versions go to `/var/lib/roboat-gcs/` on the Jetson.
- **Host aliases.** The server accepts only listener IPs and the configured aliases (`--host-alias` or `ROBOAT_HOST_ALIASES`). DNS-rebinding protection is unchanged for any other name.
- **roboat.local is published only on the hotspot interface (`end0`).** Avahi sets `allow-interfaces=end0`, so clients never get the uplink, Tailscale or Docker address. Off the hotspot, use Tailscale (`roboat-jetson`).
- **Port 443** is an iptables redirect to 8443 (`roboat-https-443.service`). Pilot itself still listens on 8443 without extra privileges.
- **Fonts.** Inter is used for UI text and JetBrains Mono with tabular numbers for live readouts. This follows indy's spec. The fontalternatives.com dense-dashboard article indy linked also ranks Inter as a top pick.
- **No `apt autoremove`.** It would have removed `python3-serial` and TensorRT 10. Those packages are now marked manual.
- **Branch name.** The remote already has a `claude` branch, so a `claude/...` branch can't be pushed. Session branches use dashes.

## Unchanged from earlier

- **Uno firmware** is the `ea0491e` sketch, flashed 2026-12-03: 6,580 bytes, hex SHA-256 `f92a3aa7351a12dc64aa4ac4c893fcc14c6a1729222a02c6bdfeb74134f0aa2a`. Read-back backups are in `~/firmware-backups/` on the Jetson. Pilot `7cafe34` still speaks the `S1 U1` reply. Don't flash without the owner's OK.
- **Earlier Jetson tuning from 2026-12-04 morning:**
  - Desktop target off (`multi-user.target`).
  - Disabled: `gnome-remote-desktop`, `iperf3`, `kerneloops`, `ModemManager`, `bluetooth`, `switcheroo-control`. The before-state is in `~/roboat-gcs/backups/slim-20261203151352/`.
  - Journal is persistent.
  - The 8082 LAN Monitor was removed.
- **Pilot behavior:**
  - Motor selector and balance.
  - Minn Kota inversion.
  - U92 on D10/D11 at 1500 µs ±400 µs.
  - Xbox X makes one servo move.
  - Arming survives tab switches, with a neutral link pause.
  
  See [docs/ground-control.md](docs/ground-control.md) and [docs/hardware.md](docs/hardware.md).

## Rollback

- **Pilot release:** `bash ~/roboat-gcs/current/deploy/install-gcs.sh --rollback` switches back to `ea0491e`, through `~/roboat-gcs/previous`. The earlier hand-made drop-ins are archived in `~/roboat-gcs/backups/install-20261204063730/`.
- **roboat.local:** the backup is in `/etc/roboat/easy-name-20261204T113751Z.fTiBuM/`. The rollback commands are in [docs/jetson-wifi.md](docs/jetson-wifi.md#ground-control-easy-name). Also restore `avahi-daemon.conf` from the same backup.
- **MAXN:** `sudo nvpmodel -m 2` sets 30 W again. It needs a reboot.
- **Debloat:** the package selections, manual list, purge log and the list of disabled units are in `~/roboat-gcs/backups/debloat-20261204T011617Z/`. Re-enable a unit with `sudo systemctl enable --now <unit>`. Reinstall packages with `apt install`; that needs internet.

## Test evidence

- **Balanced sensor profiles, run `cam-profiles-windows-20261204` on working tree based on `65ede32`.** Both Python discovery commands passed 323 tests. Fakes cover ZED USB profile selection, measured fallback, left-eye sizing, preview caps while capture runs faster, OAK startup and measured depth fallback, rotation, calibrated and raw IMU reports, distinct sample counts and gravity units, fresh camera status sidecars, and the systemd flags. `node --check web/gcs-sensors.js`, both MJPEG/JPEG JavaScript tests, and `git diff --check` passed. Desktop and phone rendering remain unchecked because headless Edge did not expose its debugging endpoint and the computer-use browser host was unavailable. [ZED and HTTP tests](tests/test_gcs_camera.py) · [OAK tests](tests/test_oak_preview.py) · [Unit flags](tests/test_deploy_units.py)

- **Merge working tree (`bfe4c3d` + `10055d1`).** The combined recorder tests cover 20 Hz polling, ACK-only deduplication, warning and reason changes, the 0.5 s heartbeat, and Uno capture time and provenance. `git diff --check` passed. Python discovery is pending because the local sandbox denied access to the installed Python. [Recorder tests](tests/test_gcs_experiments.py) · [Fake serial tests](tests/test_uno_monitor.py)
- **Uno monitor, run `uno-monitor-windows-20261204`:** Both Python discovery commands passed 303 tests. Fake serial verified neutral-only monitor frames, separate Pilot and Uno state, retry and reconnect, STOP and close before opening the drive link, and live motor and safety observations with monitor provenance. The JavaScript readout check passed for monitor, drive, and disconnected states. Desktop and phone layout and real Uno reset, PWM, and watchdog behavior remain pending. [Fake serial tests](tests/test_uno_monitor.py)
- Offline run `rates-servo-windows-20261204` on the working tree based on `849f4f8` passed 302 tests with both Python discovery commands. The tests cover ZED fallback and reported fps, rate flag wiring, UBX command bytes and binary filtering, 20 Hz motor and safety polling with deduplication, and Servo text with the existing API and binding keys. The two Node camera browser tests passed. Desktop and phone rendering remains unchecked because sandboxed Edge could not start its renderer and the computer-use browser host was unavailable. Bench checks remain for both ZEDs on the shared USB hub, OAK rates, GPS rate acceptance and traffic, and live Uno cadence.
- `python -m unittest discover -s tests` passed 295 tests on the Windows laptop at `152da2c`.
- **Local mock check:** run `python server.py --simulate --simulation-only` on 127.0.0.1:8099. All tabs rendered with no page scroll at 1440×900 and at a 375×812 phone. Inter and JetBrains Mono loaded. `/mobile` redirected to `/#pilot`. An Automation plan, start and stop worked through the page origin with `motor_output: false`, while Pilot stayed disarmed with PWM 0/0. The restyle agent also captured 24 screenshots: 6 tabs at 4 sizes, with no box-shadows, gradients, blur or pill shapes.
- **Jetson, after the MAXN reboot:**
  - Power and boot: hostname `roboat`, `NV Power Mode: MAXN`, 12 cores at 2.2016 GHz, no failed units, boot 23.7 s.
  - Services active: `roboat-live`, `roboat-propulsion-lab`, `roboat-oak-preview`, `roboat-max-clocks`, `roboat-https-443`, `avahi-daemon`, `tailscaled`, `NetworkManager`.
  - Pilot: Simulation, disarmed, PWM 0/0. `/api/arm` without the password returned 401.
  - From a hotspot client (the laptop), with the new CA: `https://roboat.local/`, `/api/gcs/health`, `/api/gcs/cameras` and `/api/gcs/automation/state` returned 200, and a foreign Host header returned 403.
  - Resolution: a raw mDNS query on the hotspot returned only `10.42.43.1`.
- **Not verified:** a phone on the hotspot, real camera rates, OAK depth, GPS, and serial STOP on an actual service stop with the Uno in Real time.
