# Roboat handoff status (2026-12-04, evening)

Shared context for Codex and Claude. It covers what is on `main` and on the integration branch, what runs on the Jetson, and what still needs the boat. Day-to-day decisions and the detailed evidence log are in [docs/development-handoff.md](docs/development-handoff.md). The task list is in [docs/task-manifest.md](docs/task-manifest.md).

## Completed

- **Batch 2 (G1–G4)** is on branch `claude-project-thread-vrnkg9`, not yet merged to `main`:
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

## In progress

- Nothing is running. The integration branch is pushed and waits for a pull request to `main`.

## Blocked (needs the boat or sensors)

- ZED, OAK and GPS are not attached at the dorm. Camera routes return 404/503 there, which is expected. Still unchecked: MJPEG frame rate and latency on the real cameras, OAK depth images and statistics, and an outdoor GPS fix with a prefetched satellite map.
- The checks from the 2026-12-03 water test are still open: steering direction, motor selector, U92 neutral and signal loss, balance values, servo travel. See [docs/hardware.md](docs/hardware.md).
- The Jetson clock is not synchronized: `timedatectl` reports no sync, and the clock was about 7.5 h behind. NTP needs an uplink with internet access. Fix it before fusing sensors or comparing logs.

## Next

1. Open a pull request from `claude-project-thread-vrnkg9` to `main` and merge it after review.
2. On every phone and laptop, trust the **new** CA from `/etc/roboat/tls/roboat-pilot-ca.crt`. The old CA no longer matches. On Windows, use the README steps. Windows `curl` needs `--ssl-no-revoke` with this private CA.
3. Do the bench check with sensors attached: camera fps and latency in Sensors and Testing, OAK depth, a mount save in Settings, then an Automation run. Automation stays virtual.
4. G5 (ZED SDK as the single owner of each camera) and G6 (extrinsic checks against measured buoys), from the task manifest.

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
  - Xbox X makes one actuator move.
  - Arming survives tab switches, with a neutral link pause.
  
  See [docs/ground-control.md](docs/ground-control.md) and [docs/hardware.md](docs/hardware.md).

## Rollback

- **Pilot release:** `bash ~/roboat-gcs/current/deploy/install-gcs.sh --rollback` switches back to `ea0491e`, through `~/roboat-gcs/previous`. The earlier hand-made drop-ins are archived in `~/roboat-gcs/backups/install-20261204063730/`.
- **roboat.local:** the backup is in `/etc/roboat/easy-name-20261204T113751Z.fTiBuM/`. The rollback commands are in [docs/jetson-wifi.md](docs/jetson-wifi.md#ground-control-easy-name). Also restore `avahi-daemon.conf` from the same backup.
- **MAXN:** `sudo nvpmodel -m 2` sets 30 W again. It needs a reboot.
- **Debloat:** the package selections, manual list, purge log and the list of disabled units are in `~/roboat-gcs/backups/debloat-20261204T011617Z/`. Re-enable a unit with `sudo systemctl enable --now <unit>`. Reinstall packages with `apt install`; that needs internet.

## Test evidence

- `python -m unittest discover -s tests` passed 295 tests on the Windows laptop at `152da2c`.
- **Local mock check:** run `python server.py --simulate --simulation-only` on 127.0.0.1:8099. All tabs rendered with no page scroll at 1440×900 and at a 375×812 phone. Inter and JetBrains Mono loaded. `/mobile` redirected to `/#pilot`. An Automation plan, start and stop worked through the page origin with `motor_output: false`, while Pilot stayed disarmed with PWM 0/0. The restyle agent also captured 24 screenshots: 6 tabs at 4 sizes, with no box-shadows, gradients, blur or pill shapes.
- **Jetson, after the MAXN reboot:**
  - Power and boot: hostname `roboat`, `NV Power Mode: MAXN`, 12 cores at 2.2016 GHz, no failed units, boot 23.7 s.
  - Services active: `roboat-live`, `roboat-propulsion-lab`, `roboat-oak-preview`, `roboat-max-clocks`, `roboat-https-443`, `avahi-daemon`, `tailscaled`, `NetworkManager`.
  - Pilot: Simulation, disarmed, PWM 0/0. `/api/arm` without the password returned 401.
  - From a hotspot client (the laptop), with the new CA: `https://roboat.local/`, `/api/gcs/health`, `/api/gcs/cameras` and `/api/gcs/automation/state` returned 200, and a foreign Host header returned 403.
  - Resolution: a raw mDNS query on the hotspot returned only `10.42.43.1`.
- **Not verified:** a phone on the hotspot, real camera rates, OAK depth, GPS, and serial STOP on an actual service stop with the Uno in Real time.
