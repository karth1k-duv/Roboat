# Roboat handoff status: unified `main` (2026-12-03)

This page covers the local merge described in [MERGE_PLAN.md](MERGE_PLAN.md) §2. Day-to-day decisions and the full evidence log stay in [docs/development-handoff.md](docs/development-handoff.md).

## What is on local `main`

- `main` contains `codex/jetson-wifi` (fast-forward), `codex/u92-signal-verification` (merge `1c2fedb`) and `codex/direct-monitor` (merge `a3f50e3`). `origin/codex/unified-gcs` and `origin/codex/direct-monitor` are both ancestors of `main`.
- Rollback tag: `pre-unify-main` = `17e2a41` (the `main` the plan was written from).
- Local `main` is 42 merge commits plus the follow-up commits below ahead of `origin/main`. **Nothing has been pushed.** Pushing `main` and the tag needs the owner's go-ahead.
- Follow-up commits made during verification:
  - Leftover merge resolutions C1 (handoff Monitor line), C2 (one README entry for Ground Control on 8443) and C6 (`.gitignore` for `*.zip` and `.codex-attachments/`). `.gitattributes` now forces LF for `*.service`, `*.conf` and `*.ino`; the stored files were already LF, so there are no content changes.
  - Fix for a Windows-only flaky test: the Propulsion Lab server replied 403/404 before reading the request body, so Windows reset the socket and the client could lose the reply. It now reads the in-limit body first. A scratch reproduction with 400 POSTs to an unknown endpoint dropped 3 replies with the old behavior and 0 with the fix.
  - New test: the LAN Monitor returns 502 when Pilot is unreachable.

## Verification on this Windows laptop

| Check | Result |
|---|---|
| `python -m unittest discover -s tests` (Python 3.15.2) | 189 tests, OK in 15 of 15 consecutive full runs after the lab fix. `tests.test_gcs_experiments` alone: 30 of 30. |
| Before the lab fix | 1 error in 18 full runs (`test_legacy_start_without_category_is_propulsion`, WinError 10053) |
| Uno compile (`arduino-cli compile --fqbn arduino:avr:uno BoatController`) | **Not run.** `arduino-cli` is not installed on this laptop. The merge didn't change `BoatController/BoatController.ino` (byte-identical to `origin/main`), so the last recorded compile and readback (bench run `bench-uno-2026-12-02-FyujkqrF`, 5,772 bytes) still describes the sketch. |
| Jetson | Nothing deployed or restarted. No firmware flashed. |

## Ready for live Jetson deployment (software checks passed; deploy still needs the owner's go-ahead)

These are already live on the Jetson as release `da4b6db` or are offline-only additions that never touch actuators:

- Ground Control (Pilot, Testing, Sensors, Logs, Settings) on `https://10.42.43.1:8443/`, with phones on the read-only Monitor layout. Release `da4b6db` is live; the merged tree adds documentation and offline tools on top of it.
- Shared recorder and 9 experiment categories (`config/gcs-experiments.json`, `roboat/propulsion/recording.py`), including the lab fix above.
- Offline U92 receiver-trace analysis (`roboat/propulsion/receiver_trace.py`). It reads exported logic-analyzer files only and imports no hardware interface (`tests/test_receiver_trace.py` checks this).
- GPS diagnostics, OAK discovery and preview, offline ZED SVO tracking, planar fusion and ROS 2 replay.
- Jetson Wi-Fi uplink (table 200) and Tailscale backup access: already configured on the Jetson by hand and documented in [docs/jetson-wifi.md](docs/jetson-wifi.md). Scripting it is T4.

Before any deploy: follow MERGE_PLAN §6 T2 so the live units and drop-ins are pulled from the Jetson into the repo, keep the previous release directory and drop-in for rollback, and confirm HTTPS 200, 401 without the password, and disarmed status afterwards.

Don't deploy:
- `deploy/roboat-monitor.service` / `install-monitor-jetson.sh` (8082 LAN Monitor). It's superseded by the GCS Monitor layout (C3). [docs/jetson-wifi.md](docs/jetson-wifi.md) recorded `roboat-monitor` as active on the Jetson, so retire it there in T7 after a read-only check.

## Waiting on hardware bench verification

| Item | What's blocking | Check needed |
|---|---|---|
| Port MD30C driver | Reported broken; replacement arriving 2026-12-04 | Fit the new driver with propulsion power isolated. Check port D5 PWM, D7 direction at the MD30C input and signal ground, then run a supervised low-throttle test. Don't run Minn Kota tests on the port channel until then. |
| U92 ESCs on D10/D11 | The firmware has **no** D10/D11 code yet; `u92_pair` has an empty `pilot_pwm_mapping`; the ESC neutral pulse, arming sequence and signal-loss behavior are unmeasured | Capture a receiver trace ([docs/u92-signal-check.md](docs/u92-signal-check.md)), create `config/u92-signal.json` from measured values, then implement T8 (gated firmware, server and UI). Bench acceptance per MERGE_PLAN §7.9: scope D10/D11 neutral after R/N, pull USB to confirm signal loss, measure STOP latency. |
| Servo travel and USB link | Servo acknowledged over USB with the mechanism detached; a transient USB disconnect was seen | Physical travel and sustained-link check ([docs/hardware.md](docs/hardware.md#two-position-ds3218mg-servo)). |
| Live steering, gamepad, actuator motion, reboot behavior | Never exercised on the live Pilot | Supervised bench check with propulsion isolated, then props out of the water. |
| Minn Kota performance | The stationary run measured no thrust, RPM or stopping | Supervised on-water trials after the port driver is replaced. |
| GPS fix | No fix indoors | Outdoor validation. |
| ZED SDK depth, IMU and live SLAM (T9) | Previews use USB 2; Jetson clock was about 3 h off with NTP unsynchronized | Verify SuperSpeed, single SDK camera owner, camera-to-hull transform and NTP before fusing. |
| Uno compile in CI (T10) | No compile job yet | Add the `arduino-cli` job, or install `arduino-cli` locally before any firmware change. |

## Jetson deployment (2026-12-03)

- `main` and `pre-unify-main` pushed to GitHub (`17e2a41..c530491`).
- The recorder (`roboat-propulsion-lab`) now runs release `c530491` from `~/roboat-gcs/releases/c53049152cb4d51a748256e454c1b5a1c7816b8d` through drop-in `91-gcs-release-c530491.conf`. Before the restart, no recording was active. Afterwards the service was active, recorder status returned 200 and `POST /api/drive` returned 404. To roll back, remove that drop-in, run `systemctl daemon-reload` and restart `roboat-propulsion-lab` (it returns to release `8b424ae`).
- `roboat-live` was not restarted. It stays on `da4b6db`, whose Pilot, web and sensor files match `main`.
- Verified with the Pilot CA: `/`, `/api/gcs/health` and `/api/gcs/overview` returned 200; `POST /api/arm` without the password returned 401. Status: online, Simulation, disarmed, firmware disarmed, actuator disarmed, requested PWM 0/0. Live, OAK and recorder services active.
- Real time is an operator switch in Pilot with the password. Arming is separate. Nothing was armed, driven or flashed. `roboat-monitor` (8082) is still active; retire it in T7.

### Later on 2026-12-03

- OAK preview rotated 180° with `--rotate-180` (drop-in `roboat-oak-preview.service.d/50-rotate-180.conf`); a fresh frame was upright after the Jetson's unexplained restart.
- The second ZED re-enumerated on hub port `4.1.1`; drop-in `93-zed2-hub-port.conf` points Pilot there. Both ZEDs and the OAK returned 200.
- `roboat-live` now runs release `e9290ac` (drop-ins `94-…7f26a80`, `95-…e9290ac`): one Xbox X press arms the actuator and makes its single move, and manual driving in Simulation moves a simulated boat around the practice buoys. Verified 200 for page, health and all three cameras, 401 for arm without the password, Simulation, disarmed, PWM 0/0. Roll back by removing `95-` then `94-` and restarting `roboat-live`.
- Not yet bench-checked: the X press in Real time and the servo's physical travel.

### After the first water test (2026-12-03 evening)

- The replacement port MD30C driver is installed (operator report). One Minn Kota still runs faster than the other, so the cause is not the old driver.
- Operator reported forward and reverse swapped on the water. Firmware now sets `LEFT_INVERTED` and `RIGHT_INVERTED` to `true`. **Check steering after flashing:** if left and right turns are now swapped, the motor leads are also swapped side to side.
- Pilot has a **Motor balance** slider (±30 %) that lowers the faster side; it is saved per browser and sent with each drive command.
- U92s: firmware drives U92-1 on D10 and U92-2 on D11 with Servo pulses that mirror the left and right drive outputs. Neutral 1500 µs is written before attach, on disarm, and on the 300 ms watchdog; full command is ±400 µs. 1500 µs neutral and 1100–1900 µs are the common bidirectional-ESC convention and the U92 manual says the thruster does not run at 1.5 ms, but this is **not yet measured on this ESC**. This replaces the separate-arm gating in MERGE_PLAN §7 at the owner's request.
- Uno compile: 6,138 bytes (previous sketch 5,772 bytes, matching the bench readback). **Flashed 2026-12-03** from the Jetson with avrdude 7.1 (Ubuntu arm64 packages whose SHA-256 matched the Jetson's apt index): 6,138 bytes written and verified, hex SHA-256 `d46a59a7…0be23`. The previous Uno flash is read back to `~/firmware-backups/water-fix-20261203140524/uno-before.hex` on the Jetson; to roll back, stop `roboat-live` and run `sudo avrdude -p m328p -c arduino -P <port> -b 115200 -U flash:w:uno-before.hex:i`.
- `roboat-live` runs release `674cd78` (drop-in `96-gcs-release-674cd78.conf`). After restart: page, health and all three cameras 200, arm without password 401, Simulation, disarmed, PWM 0/0. The Uno link in Real time is not yet exercised with the new firmware.
- U92 bring-up after flashing, props clear of people: power the ESCs with Pilot disarmed and confirm they arm at neutral without spinning; arm Pilot at low thrust and check both U92 directions; unplug USB while driving and confirm they stop within 0.3 s.
- GPS map: **Clear track** button, fading trail, start dot, course arrow once movement exceeds 2 m in 10 s, and distance since start or clear. Verified in the local preview.

### Motor selection (2026-12-03, release `ea0491e`)

- Pilot: **Motors** (All four / Minn Kotas only / U92s only), **Minn Kota balance** and **U92 balance**, saved per browser. The U92s now take their own `U1 id L R` frame (reply `OKU id L R`); the Uno advertises it as ` S1 U1` on the B1 reply, and Pilot never sends U1 to firmware that doesn't. U92s stay at 1500 µs unless armed and commanded, and return to neutral on disarm and the 300 ms watchdog.
- The firmware and Pilot must be deployed together: an older Pilot rejects the new B1 reply.
- Flashed 6,580 bytes, written and verified (hex SHA-256 `f92a3aa7…f0aa2a`). The previous flash is at `~/firmware-backups/motor-select-20261203141834/uno-before.hex`. `roboat-live` runs `ea0491e` via `97-gcs-release-ea0491e.conf`; page, health and three cameras 200, arm without password 401, Simulation, disarmed, PWM 0/0.
- Not yet exercised in Real time on the boat: each Motors choice and each balance slider.

## Next steps (owner decides)

1. Continue with the MERGE_PLAN §6 task branches, starting with T1 (docs and stale test counts) and T2 (capture the Jetson units).
