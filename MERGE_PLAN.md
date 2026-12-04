# Roboat merge plan: one live Ground Control Station on `main`

Status: §2 merge executed and pushed on 2026-12-03 (rollback tag `pre-unify-main`). Progress on the §6 tasks is tracked in [HANDOFF_STATUS.md](HANDOFF_STATUS.md). T8 shipped with a simpler design than §7 at the owner's request. Written 2026-12-02 from `main` @ `17e2a41`.

## 1. What is in this folder

Every folder except `Roboat/` is a worktree of the same repository. All of them are clean: the files on disk match their branch tips.

| Folder | Branch @ tip | Relation to `main` | New work not on the integrated line |
|---|---|---|---|
| `Roboat/` (target) | `main` @ `17e2a41` | — | Untracked: `.codex-attachments/` (4 operator photos of the U92 receiver and ESC), `boat-controller.zip` (Nov 30 prototype: 4.6 KB sketch, old `server.py` and `web/`) |
| `branch-claude/` | `origin/claude` @ `3506c07` | Already in `main` | None |
| `branch-propulsion-testing/` | `feature/propulsion-testing` @ `5477cf1` | +14 | None. Contained in `codex/unified-gcs` |
| `branch-unified-gcs/`, `Roboat-zed-gen3/` | `codex/unified-gcs` = `codex/zed-gen3-readiness` @ `0295f2b` | +36 | None. Contained in `codex/jetson-wifi` |
| `Roboat-jetson-wifi/` | `codex/jetson-wifi` @ `86186f0` | +38, fast-forward | **Most complete line.** Adds `docs/jetson-wifi.md` (IU Guest uplink, Tailscale) on top of unified-gcs |
| `Roboat-u92-signal-check/` | `codex/u92-signal-verification` @ `bd457c5` | unified-gcs +1 | `roboat/propulsion/receiver_trace.py`, `tests/test_receiver_trace.py`, `docs/u92-signal-check.md`, doc edits |
| `branch-direct-monitor/`, `Roboat-monitor-access/` | `codex/direct-monitor` @ `d0d642c` | 1 commit on old base `9672b7d` (7 behind) | `roboat/telemetry/lan_monitor.py`, `deploy/roboat-monitor.service`, `deploy/install-monitor-jetson.sh`, `tests/test_lan_monitor.py`, README and handoff edits |
| `Roboat-gcs-claude`, `-gcs-design`, `-gcs-shell`, `-gcs-testing-ui`, `-gps-diagnostics`, `-localization`, `-oak-discovery`, `-oak-provider`, `-propulsion-backend`, `-propulsion-dashboard`, `-propulsion-sensors`, `-u92-profile`, `-wifi-access` | `codex/*` | Superseded | None. `git cherry` shows every commit is patch-equivalent to one on `codex/jetson-wifi`. Their `.git` files point to the old path `C:/Users/Karth/Downloads/Roboat`, so git commands fail in them. |
| `gps-20261203-021529-647535bb-records.csv` (loose file) | — | — | A 7-line GPS export from the indoor no-fix session. It's evidence and doesn't go into git. |

Line endings: system `core.autocrlf=true`, and `.gitattributes` forces LF only for `deploy/*.sh`. Keep that rule. Add `*.service`, `*.conf` and `*.ino` to it before adding new unit files (step 4).

## 2. Merge sequence and dry-run result

I dry-ran this in a scratch clone, not in `Roboat/`:

1. `main` fast-forwarded to `codex/jetson-wifi` with no conflicts.
2. `git merge --no-ff codex/u92-signal-verification` merged cleanly.
3. `git merge --no-ff codex/direct-monitor` had **1 conflict**, in `docs/development-handoff.md`. `README.md` auto-merged, but the 8082 Monitor is now described twice (see §3).
4. `python -m unittest discover -s tests` ran 188 tests, all OK, on Windows with Python 3.15.2.

Run this in `Roboat/` when we execute the plan. After step 2, step 4 and before any Jetson deploy, the suite must report **OK**.

```
git -C Roboat tag pre-unify-main main                     # rollback point
git -C Roboat merge --ff-only codex/jetson-wifi
git -C Roboat merge --no-ff codex/u92-signal-verification
git -C Roboat merge --no-ff codex/direct-monitor          # resolve per §3, then commit
python -m unittest discover -s tests                       # expect >= 188 OK
git -C Roboat push origin main pre-unify-main
```

All later work goes on short task branches off the new `main` (§6), one pull request each.

## 3. Conflicts and their resolutions

| # | Item | Sides | Resolution |
|---|---|---|---|
| C1 | `docs/development-handoff.md` (text conflict) | Ours: the current collaboration paragraph and the Jetson/GCS entries. Theirs: an older "owner on `main`, collaborator on `claude`" paragraph and the Monitor 8082 entry. | Keep ours. Add one short line that the read-only LAN Monitor (8082) exists, and say it's superseded by the GCS Monitor layout (C3). |
| C2 | `README.md` (auto-merged duplicate) | Both sides describe a phone or monitor view | Keep one description: the GCS at `https://10.42.43.1:8443/`. Phones get Monitor, laptops get Pilot. Drop the separate 8082 instructions. |
| C3 | Two read-only monitors | `lan_monitor.py` (port 8082, subnet-limited proxy to Pilot) vs the GCS Monitor layout on 8443 (shipped in release `da4b6db`) | One website: the GCS Monitor layout is canonical. Merge `lan_monitor.py` and its test for history, but **don't install** `roboat-monitor.service`. Retire it in T7 (§6). |
| C4 | Two propulsion UIs | `web/propulsion-test.*` with `roboat.propulsion.lab` (`roboat-propulsion-lab.service`) vs the GCS Testing → Propulsion category | Testing Center is canonical. Keep `roboat.propulsion.lab` as the loopback recorder backend, which the GCS already proxies through `--gcs-lab-port`. Turn `propulsion-test.html` into a redirect to `/#testing/propulsion` in T6, then delete it after one release. |
| C5 | Recorder port | `server.py --gcs-lab-port` defaults to 8084. The preview docs use loopback 8091. | Production: one value set in the systemd drop-in, with the default unchanged. Fix the docs in T1 so the preview says 8091 and live says 8084 (or the drop-in value). |
| C6 | `boat-controller.zip` and the root `BoatController/` | The zip holds the Nov 30 prototype (4.6 KB sketch). The repo sketch is 259 lines and verified on the bench. | The repo version wins. Don't commit the zip; add it to `.gitignore`. Back it up to `runs/archive/` locally if anyone wants it. |
| C7 | U92 pin ownership | `config/propulsion-tests.json` lists U92 with `pilot_pwm_mapping: {}`. The firmware has no D10/D11 code. The operator reports wiring on D10/D11. | Resolved by T8 (§6): D10 = U92-1, D11 = U92-2, disabled by default. |

## 4. Unified directory structure (target `main`)

Existing paths stay stable, because AGENTS.md says to keep pilot, firmware and gate entry points stable. Items marked ★ are new.

```
Roboat/
  server.py, gate.py, actuator.py, camera_preview.py   # stable entry points
  BoatController/BoatController.ino                     # Uno: MD30C D5/D7, D6/D8; servo D9; ★U92 D10/D11 (gated)
  config/
    gcs-experiments.json      # 9 categories, 8 sources
    propulsion-tests.json     # motors, batteries, configurations (U92 pilot mapping filled in T8)
    ★u92-signal.json          # MEASURED neutral/signal-loss evidence; absent = U92 locked
    competition-*.json, launch-*.json, roboat-hull-reported.json
  roboat/
    core/        drive_math, gcs_gateway, map_snapshot, records, run_manifest
    sensors/     gps, oak_discovery, oak_preview, zed_imu, environment
    propulsion/  acquisition, analysis, lab, recording, receiver_trace
    localization/ fixture, planar_fusion, pose, zed_svo
    simulation/  course, demo, esp32, gate_log, gcs_preview, launch_mock, replay.html, ros_replay, u92_control
    telemetry/   dock.*, gcs_sources, lan_monitor (deprecated, T7)
    competition/ scoring
  web/   index.html, app.js, bindings.js, dashboard.js, style.css, mobile.*,
         gcs-client.js, gcs-shell.*, gcs-sensors.*, gcs-testing.*, propulsion-test.* (→ redirect)
  deploy/
    jetson.cmd                       # ★ becomes the single Windows "install everything" entry
    install-jetson.sh, install-live-pilot-https.sh, make-pilot-tls.sh, install-propulsion-lab.sh
    install-monitor-jetson.sh, roboat-monitor.service (deprecated)
    ★systemd/roboat-live.d/90-gcs.conf          # replaces Jetson-only 92-gcs-release-da4b6db.conf
    ★systemd/roboat-oak-preview.service          # OAK sidecar unit, today only on the Jetson
    ★systemd/tailscaled.d/50-roboat-uplink-table200.conf
    ★network/install-wifi-uplink.sh             # NetworkManager uplink, table 200, never touches end0
    ★install-gcs.sh                             # one idempotent installer with backup and rollback
  docs/  ground-control.md (canonical), hardware.md, jetson-wifi.md, u92-signal-check.md,
         localization.md, oak-discovery.md, propulsion-testing.md, offline-simulation.md,
         software-plan.md, development-handoff.md, competition-requirements.md, solo-development.md
  tests/ (31 modules today + ★ new ones listed in §6)
  .github/workflows/tests.yml   # ★ add an Uno compile job
```

## 5. Merged dependencies

`requirements.txt` holds one line. The rest of the third-party code is imported only in hardware modules. Leave the core requirements as they are, and add a hardware file that the CI suite doesn't install.

| Package | Used by | Where it runs | Plan |
|---|---|---|---|
| `pyserial` | `server.py`, `roboat/sensors/gps.py` (guarded `ImportError`) | Laptop and Jetson | Stays in `requirements.txt` |
| `depthai` (docs: 3.12.2) | `oak_preview.py`, `oak_discovery.py` | Jetson venv `~/roboat-gcs/hardware/oak-venv` | ★`requirements-hardware.txt`, OAK section. Pin it only to the version the Jetson reports. |
| `pyzed` / ZED SDK (docs: 5.6, GEN_3) | `roboat/localization/zed_svo.py`, `roboat/sensors/zed_imu.py` | Jetson system install | Documented as a system dependency, not pip |
| `rclpy` / ROS 2 Jazzy | `roboat/simulation/ros_replay.py` (guarded), `tests/ros_smoke.py` | Isolated Jetson container and the CI ROS job | Unchanged; already in CI |
| OpenCV / NumPy | Check the actual imports in `camera_preview.py` and `zed_svo.py` during T1 | Jetson | List them in `requirements-hardware.txt` only if they're imported |
| Tailscale 1.104.7, NetworkManager, systemd | Network scripts | Jetson OS | Documented in `docs/jetson-wifi.md`. Don't pin. |
| `arduino-cli`, `arduino:avr` core, built-in `Servo` library | Firmware | Laptop and CI | ★ CI compile job: `arduino-cli compile --fqbn arduino:avr:uno BoatController` |

No new frontend framework and no new web server. Assets stay local because the boat runs offline.

## 6. Integration work after the merge (task branches, in order)

Each branch merges only when `unittest` is green, plus the Uno compile for firmware changes. Each Jetson deploy keeps the previous release directory and drop-in for rollback.

| ID | Branch | Priority | Files | Change |
|---|---|---|---|---|
| T1 | `docs/unify-gcs` | P0 | `README.md`, `docs/ground-control.md`, `docs/development-handoff.md`, `docs/propulsion-testing.md`, `docs/software-plan.md`, `.gitignore`, ★`requirements-hardware.txt` | Apply C1, C2 and C5. Fix stale test counts. Add `.codex-attachments/`, `*.zip` and `__pycache__/` to `.gitignore`. Copy the operator photos to `runs/evidence/u92-photos/` if they're needed. |
| T2 | `deploy/capture-jetson-state` | P0 | ★`deploy/systemd/*`, ★`deploy/install-gcs.sh`, `deploy/jetson.cmd`, `.gitattributes` | Copy the live units and drop-ins into the repo: `92-gcs-release-da4b6db.conf` (release path, `ROBOAT_OAK_IPV4=10.42.43.82`), the OAK preview unit and the tailscaled drop-in. Pull them read-only from the Jetson first, and don't retype them. `install-gcs.sh` installs live, OAK and recorder, backs up the existing drop-ins, verifies HTTPS 200 and disarmed status, and rolls back automatically on failure. `jetson.cmd` becomes the only command a person runs, and it's double-clickable. |
| T3 | `net/tailnet-access` | P0 | `server.py`, `roboat/core/gcs_gateway.py`, `tests/test_gcs_gateway.py`, `tests/test_link_mode.py`, `docs/ground-control.md` | Make the GCS reachable over Tailscale. `listener_host()` accepts a Host only if it names the socket's own address, which is the DNS-rebinding protection. Add `--tailnet-bind <100.x>`, a second HTTPS listener with the same certificate and the same password checks. Add an optional `--allow-host roboat-jetson.<tailnet>.ts.net` that must match exactly. Don't use `tailscale serve`, because it forwards a Host that fails this check, and widening the check weakens it. Tests: tailnet Host accepted only on the tailnet listener, a foreign Host still gets 403, Pilot routes still return 401 without the password. The certificate SAN doesn't cover 100.x; that's acceptable because the user doesn't need strict HTTPS. Note it in the docs. |
| T4 | `net/wifi-uplink` | P1 | ★`deploy/network/install-wifi-uplink.sh`, `deploy/systemd/tailscaled.d/…`, `docs/jetson-wifi.md` | Script the existing `IU-Guest-Uplink` profile: `wlP1p1s0`, `ipv4.route-table 200`, `autoconnect yes` (currently no) and `ipv6.method disabled` as documented. Saved profiles connect when they're in range and stay idle otherwise, which is "connect if there's Wi-Fi, else don't". Auto-joining unknown open networks is **not** planned, because it's a security risk. Add more saved profiles later through a password-protected Settings action. The script must never modify `end0`, `nm-shared-end0`, NAT rules or the `main` table. It verifies that `ip route show table main` is unchanged. |
| T5 | `gcs/settings-network-status` | P1 | `server.py`, `roboat/telemetry/gcs_sources.py`, `web/gcs-sensors.js` | Read-only network panel in Settings and Sensors showing end0, the Wi-Fi uplink and the Tailscale state. Restarting services from the browser is P2 and needs the password. |
| T6 | `gcs/retire-propulsion-page` | P1 | `web/propulsion-test.html` (redirect), `server.py` route, `deploy/install-propulsion-lab.sh` | The standalone page becomes a redirect into the Testing Center, while the recorder backend stays. Make sure all 9 categories in `config/gcs-experiments.json` still list their sources and that measured vs unavailable data is labeled. |
| T7 | `gcs/retire-lan-monitor` | P2 | `roboat/telemetry/lan_monitor.py`, `deploy/roboat-monitor.service`, `deploy/install-monitor-jetson.sh`, `tests/test_lan_monitor.py` | Delete them after confirming the 8082 service isn't enabled on the Jetson, or turn 8082 into a redirect to 8443. |
| T8 | `fw/u92-gated` | P1 (code), hardware-gated (enable) | `BoatController/BoatController.ino`, `server.py`, ★`config/u92-signal.json`, `config/propulsion-tests.json`, `web/app.js`, `web/bindings.js`, `roboat/simulation/u92_control.py`, ★`tests/test_u92_gating.py`, `tests/test_link_mode.py`, `docs/hardware.md`, `docs/u92-signal-check.md` | U92 control, gated on measured neutral and signal-loss behavior. Details in §7. |
| T9 | `sensors/live-localization` | P2 | `roboat/localization/*`, `roboat/sensors/zed_imu.py`, `camera_preview.py`, `docs/localization.md` | Live GEN_3 tracking and fusion. The ZED is currently opened by V4L2 previews. A live SDK tracker must become the **single owner** and publish the preview JPEG itself, so the camera is never opened twice. Fix the Jetson timebase (NTP) before fusing GPS. SLAM and GPS fusion stay offline or replay-only until the outdoor GPS fix and the bench checks. |
| T10 | `ci/firmware-compile` | P1 | `.github/workflows/tests.yml` | Add the `arduino-cli` Uno compile job for `BoatController/`. |
| T11 | Cleanup (local, not a branch) | P3 | Superseded worktrees, merged branches | Run `git worktree prune` for the 13 orphaned `Roboat-*` entries, which point to the moved path. Remove the folders only after you confirm. Delete local branches that `git branch --merged main` lists. Keep the remote branches until the PRs are closed. |

Files not listed in T1–T11 merge **as-is**. That's every other path in the 115-file merged tree, including `actuator.py`, `gate.py`, `roboat/competition/*`, `roboat/core/*`, the GPS and OAK modules, `roboat/propulsion/*`, `roboat/simulation/*`, `web/gcs-*`, `web/bindings.js`, `web/mobile.*`, `web/style.css` and all existing tests.

## 7. U92 on D10/D11: firmware and GCS design (T8)

Facts from the current sketch (`BoatController/BoatController.ino`):
- MD30C left: PWM D5, DIR D7. Right: PWM D6, DIR D8. D5 and D6 use Timer0 `analogWrite`.
- Servo on D9 through `Servo.h`, which owns Timer1 and drives any pin from interrupts.
- Frames: `B1 id mode L R` (mode 0 stop, 1 arm, 2 drive) and `S1 id X|H|R|A|B`.
- Watchdog: 300 ms for both motors and the servo.
- A malformed or unknown frame calls `disarm()` and `stopServo()`. That means old firmware receiving a new `U1` frame fails safe by stopping everything.

Design:
1. **Pins.** Two more `Servo` objects on D10 (U92-1) and D11 (U92-2). D5 through D9 are untouched. Attaching to D10 removes `analogWrite` on D9 and D10, which neither uses. D11 is driven by the Servo interrupt, not Timer2 PWM.
2. **Disabled by default.** `constexpr int U92_NEUTRAL_US = 0;` means "not measured", and the sketch never calls `attach()` while it's 0. With no pulse, the ESC is in the unpowered-signal state the operator already has today. That neutral value comes only from a trace recorded by `roboat/propulsion/receiver_trace.py` (`docs/u92-signal-check.md`). There's no guessed default.
3. **Protocol.** New frame `U1 id X|H|R|N|T<us_left>,<us_right>`: X stops, H is a heartbeat, R arms, N goes to neutral, T sets thrust. Range is clamped to measured limits. Replies are `OKU id armed left_us right_us`. Arming the U92s is separate from arming the Minn Kotas. Any `B1` disarm, `S1 X`, malformed frame or E-STOP also stops the U92s.
4. **Signal loss.** On the 300 ms watchdog the firmware returns to the measured neutral. Whether it then holds neutral or `detach()`es (stops pulses) depends on what the trace shows the ESC does when the pulse disappears. Until that's recorded, the build refuses to enable U92.
5. **Capability check.** At connect, `server.py` sends `U1 0 H`. Old firmware rejects it, which only disarms an already-disarmed board, and the server marks U92 *unavailable*.
6. **Server gating.** `server.py` refuses U92 commands unless all of these hold: `config/u92-signal.json` exists with a measured neutral, measured signal-loss behavior and the trace file hash; the firmware advertises U92; the operator has unlocked Pilot with the installed password; U92 is armed separately in the UI. Experiments never send motor commands.
7. **GCS.** In Pilot, a U92 panel shows Locked, Unavailable, Disarmed or Armed, with its own arm button. E-STOP and the keyboard STOP cover all actuators. The `u92_pair` and `mixed_four` configurations get the mapping `{"u92_left": "U92-1", "u92_right": "U92-2"}`.
8. **Tests.** Frame parser and gating unit tests (`tests/test_u92_gating.py`). Check that `test_link_mode` still passes with old firmware replies. Simulator coverage through `roboat/simulation/u92_control.py`. CI compile of the sketch (T10).
9. **Bench acceptance**, with propulsion power isolated first and then props out of the water:
   - capture the receiver trace;
   - fill in `u92-signal.json`;
   - confirm with a scope that D10/D11 show the neutral pulse after R/N;
   - pull USB and confirm the signal-loss behavior;
   - check STOP latency.

The **port MD30C driver is reported broken** and is being replaced. Until the new one is fitted, don't run Minn Kota tests on that channel. U92 bench work is independent of it.

## 8. Requirements check

| Requirement | Covered by |
|---|---|
| One website (Pilot, Testing, Sensors, Logs, Settings); phones get Monitor, laptops get Pilot | Already in `da4b6db` and the merged tree; C3, C4, T6, T7 remove the leftover duplicates |
| Open read-only view on Wi-Fi, Pilot controls behind the installed password | Existing `gcs_host` and Pilot password checks in `server.py`; T3 keeps them identical on Tailscale |
| Works over Roboat Wi-Fi **and** Tailscale | T3, T4 |
| No terminal needed for routine use | T2 (`jetson.cmd` double-click installer with rollback), T5 (status in the browser) |
| 3 cameras (2× ZED, OAK at 10.42.43.82) | Merged; T2 captures the OAK unit and `ROBOAT_OAK_IPV4`; T9 keeps a single owner per camera |
| 9 experiment categories and shared recorder | Merged (`config/gcs-experiments.json`, `roboat/propulsion/recording.py`); T6 |
| GEN_3, ROS 2 replay, SLAM, fusion | Offline and replay pieces merged; live work is T9, gated on hardware |
| GPS diagnostics, Wi-Fi and Tailscale scripts | GPS merged; network becomes reproducible in T2 and T4 |
| U92 on D10/D11, gated; D5/D6/D9 intact | T8, §7 |

## 9. Not verified / blocked on hardware

- U92 ESC model, neutral pulse, arming sequence and signal-loss behavior: unknown. Measure them with the receiver trace.
- GPS fix: the receiver reported no fix indoors. Outdoor validation is pending.
- ZED depth and IMU through the SDK, and live SLAM: not exercised on the boat.
- The exact contents of the Jetson-only units and drop-ins: T2 must pull them, not retype them.
- Whether `roboat-monitor.service` (8082) and `roboat-propulsion-lab.service` are enabled on the Jetson right now: check this read-only before T6 and T7.
