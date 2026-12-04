# Roboat handoff status (2026-12-04)

The current state of `main`, the Jetson and the Uno, plus what still needs checking on the boat. Day-to-day decisions and the full evidence log are in [docs/development-handoff.md](docs/development-handoff.md). The merge that created this `main` is described in [MERGE_PLAN.md](MERGE_PLAN.md).

## Repository

- `main` holds everything. All feature branches (`codex/unified-gcs`, `codex/direct-monitor`, `feature/propulsion-testing`, `codex/jetson-wifi`, `codex/u92-signal-verification`) are merged into it. `claude` is the collaborator branch named in [AGENTS.md](AGENTS.md) and has no unmerged commits.
- Rollback tag `pre-unify-main` = `17e2a41`, the `main` from before the merge.
- Checks on the Windows laptop for the current `main`: `python -m unittest discover -s tests` passed 208 tests, and `arduino-cli compile --fqbn arduino:avr:uno BoatController` built 6,580 bytes. The Arduino IDE ships `arduino-cli`, and the Servo library is installed.

## Live on the Jetson

All changes were made with the owner's OK in the project thread. Each Pilot release lives in its own directory under `~/roboat-gcs/releases/<commit>`. Each `roboat-live.service.d/9x-*.conf` drop-in points at one release, and the highest number wins.

| Service | Runs | Set by |
|---|---|---|
| `roboat-live` (Pilot on `https://10.42.43.1:8443/`) | release `ea0491e` | `97-gcs-release-ea0491e.conf` (same ExecStart as `93-zed2-hub-port.conf`, with the second ZED on hub port `4.1.1`) |
| `roboat-propulsion-lab` (recorder) | release `c530491` | `91-gcs-release-c530491.conf` |
| `roboat-oak-preview` | `~/roboat-gcs/hardware/oak_preview.py --rotate-180` | `roboat-oak-preview.service.d/50-rotate-180.conf` |
| `roboat-max-clocks` | `jetson_clocks` once at boot | [deploy/systemd/roboat-max-clocks.service](deploy/systemd/roboat-max-clocks.service) |

Checked after the last restart: the page, health and all three cameras (two ZEDs and the OAK) returned 200, arming without the password returned 401, and status showed Simulation, disarmed and PWM 0/0.

To roll back Pilot, delete the highest `9x-gcs-release-*.conf`, run `sudo systemctl daemon-reload`, and restart `roboat-live`. The previous release directory is still in place.

## Jetson system tuning (2026-12-04, at the owner's request)

- **Removed:** the old 8082 LAN Monitor. Its unit is backed up in `~/roboat-gcs/backups/monitor-removed-20261203151307/`, and its code is deleted from `main`.
- **Desktop off:** the default target is now `multi-user.target`, and `gdm` is stopped. No display was connected. Restore with `sudo systemctl set-default graphical.target`.
- **Disabled services:** `gnome-remote-desktop`, `iperf3` (an open test server), `kerneloops`, `ModemManager` (it probes `/dev/ttyACM*` and can interfere with the Uno), `bluetooth`, `switcheroo-control`. Re-enable any of them with `sudo systemctl enable --now <name>`. The before-state is in `~/roboat-gcs/backups/slim-20261203151352/`.
- **Kept:** NetworkManager, wpa_supplicant, tailscaled, ssh, docker/containerd (ROS container), the nvidia services, and avahi.
- **Clocks:** `roboat-max-clocks` locks CPU, GPU and memory clocks at the power mode's maximum on every boot. The power mode is still **MODE_30W**, with 8 cores at 1.73 GHz and the GPU at 612 MHz. **MAXN** (12 cores, the highest NVIDIA-supported setting) needs a reboot to switch. The NVIDIA tools don't support clocking above MAXN. Undo with `sudo systemctl disable --now roboat-max-clocks` and `sudo jetson_clocks --restore ~/roboat-gcs/backups/slim-20261203151352/l4t_dfs.conf`.
- **Persistent journal:** `/var/log/journal` now exists, so logs survive a reboot. `last -x` shows five boots on 2026-12-03 with no clean shutdowns. That points to power loss or crashes, and the cause is still unknown. After the next unexpected restart, check `journalctl -b -1 -e`.

## Uno firmware (flashed 2026-12-03, with the owner's OK)

- Sketch from `ea0491e`: 6,580 bytes written and verified by avrdude 7.1 on the Jetson. Hex SHA-256 `f92a3aa7351a12dc64aa4ac4c893fcc14c6a1729222a02c6bdfeb74134f0aa2a`.
- Backups of each earlier flash, read back from the board, are in `~/firmware-backups/water-fix-20261203140524/` and `~/firmware-backups/motor-select-20261203141834/` on the Jetson. To roll back: stop `roboat-live`, then run `sudo avrdude -p m328p -c arduino -P /dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_0353637333235181E111-if00 -b 115200 -U flash:w:<backup>/uno-before.hex:i`.
- The firmware and Pilot must be deployed together. The B1 reply now ends ` S1 U1`, and a Pilot older than `ea0491e` rejects it.

## What Pilot does now

- **Motors:** All four, Minn Kotas only, or U92s only. Motors that aren't selected stay at 0, or at U92 neutral.
- **Minn Kota balance** and **U92 balance** (±30 %) lower the faster side. They are saved per browser.
- **Minn Kotas:** `LEFT_INVERTED` and `RIGHT_INVERTED` are `true`, because forward and reverse were swapped in the first water test.
- **U92s:** U92-1 is on D10 (left) and U92-2 is on D11 (right), as Servo pulses at 1500 µs ±400 µs. The Uno writes neutral before attaching each ESC, on disarm and on the 300 ms watchdog. Pilot sends a separate `U1 id L R` frame (reply `OKU id L R`) only to firmware that advertises it.
- **Xbox X:** one press arms the actuator, makes its single Up/Down move, and disarms.
- **Simulation:** manual driving moves a simulated boat around the practice buoys over a checkerboard fixed to the water.
- **GPS map:** a Clear track button, a fading trail with a start dot, a course arrow once the boat has moved more than 2 m in 10 s, and distance since start or since the last clear.
- **OAK preview:** rotated 180° for the upside-down mount.

## Confirmed on the boat

- The water test on 2026-12-03 found forward and reverse swapped and one Minn Kota faster than the other. After the direction-fix flash, the owner replied "PERFECT". That reply didn't list which checks were done.
- The replacement port MD30C driver is installed (owner report).

## Still to check on the boat

| Item | Check |
|---|---|
| Steering after the direction fix | Left and right turns go the right way. If they're swapped, the motor leads are crossed side to side. |
| Motors selector (`ea0491e`) | In Real time at low thrust, each choice moves only the selected motors. |
| U92 neutral and signal loss | The ESCs arm at 1500 µs without spinning. Unplugging USB while driving stops them within 0.3 s. 1500 µs is the usual bidirectional-ESC neutral but hasn't been measured on these ESCs. |
| Balance values | Find the Minn Kota and U92 balance values that make the boat track straight. |
| Servo | Physical travel and the X press in Real time ([docs/hardware.md](docs/hardware.md#two-position-ds3218mg-servo)). |
| GPS | An outdoor fix. Indoors there is no fix. |
| ZED SDK, IMU, live SLAM (MERGE_PLAN T9) | SuperSpeed, a single owner for each camera, the camera-to-hull transform, and NTP before fusing. |
| Reboot behavior | The Jetson restarted on its own once on 2026-12-03, and the cause is unknown because its journal isn't persistent. After a reboot, phones and laptops may need to rejoin Wi-Fi to get a DHCP address. |

## Remaining merge-plan work

| ID | Status |
|---|---|
| T1 docs | Done in this cleanup (README, handoff, U92 docs). |
| T2 capture Jetson units into `deploy/` and one installer | Open. `deploy/jetson.cmd` still installs the older `roboat-sim` flow. Releases are deployed by hand as described above. |
| T3 Tailscale listener, T4 Wi-Fi uplink script, T5 network panel | Open. |
| T6 retire the standalone propulsion page | Open. |
| T7 retire the 8082 LAN Monitor | Done 2026-12-04. |
| T8 U92 control | Done, with a simpler design than §7: no separate U92 arm and no `u92-signal.json` gate. The owner asked for the U92s running now. |
| T9 live localization | Open, needs hardware. |
| T10 Uno compile in CI | Open. |
| T11 local cleanup | See the cleanup list in the project thread. |
