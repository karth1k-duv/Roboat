# Roboat progress

The short handoff between Claude sessions: the current state, the blockers and the exact next step, then a log of recent sessions, newest first. `/handoff` rewrites the top and adds a log entry; keep the file under about 80 lines and move older entries to [docs/development-handoff.md](docs/development-handoff.md). Deploy records, rollback and boat-check evidence stay in [HANDOFF_STATUS.md](HANDOFF_STATUS.md).

## State (2026-12-07)

- **Code:** `main` on GitHub has everything below. The Jetson still runs release `e042e29` (2026-12-05); nothing from 2026-12-07 is deployed there.
- **Laptop:** the Linux laptop (Debian host, `roboat-noble` distrobox) is the workstation for Gazebo + VRX, ROS 2 Jazzy and Ground Control in the browser. Gazebo renders on the RTX 5060 at real-time factor 1.00.
- **Phases** (plan: [competition plan §5](docs/aimm-2027-competition-plan.md#5-software-roadmap)):

| Phase | Status |
| --- | --- |
| 1 Ground Control and safety | Done in software and deployed (`e042e29`). Water checks are listed in HANDOFF_STATUS.md and wait on the motor drivers. |
| 2 Buoy detection | Pipeline, replay and ROS node exist and run in Gazebo. Acceptance (98 % held-out color accuracy, range error under 10 % from 2 to 15 m) is unmeasured: no labeled real buoy video yet. |
| 3 Local navigation | Seeded kinematic Gate and Slalom regressions pass. In Gazebo the gate and the first two slalom buoys pass; the third crossing aborts safely because the hull reaches the staging point turned 45–55°. |
| 4 Mission runner | Seeded Gate → Slalom → Return regressions pass. Not yet completed end to end in Gazebo; Return has not been reached there. |

## Blockers

- Both MD30C motor drivers are fried: no motor, bench-drive or water checks until they are replaced.
- No recorded and labeled buoy video, so Phase 2 acceptance cannot be measured.
- The Jetson's clock is not synced, which the split Gazebo layout needs ([docs/gazebo.md](docs/gazebo.md#laptop-hosts-gazebo-and-the-jetson-runs-the-stack)).

## Next step

Fix the slalom approach so the hull is lined up before each crossing. In `Slalom.step` (`roboat/missions/behaviors.py`), place the approach point further back, scaled with speed, and require the heading to be within about 15° of the slalom heading before leaving it. Add a regression that starts the approach turned 50°. Then check that the seeded kinematic Gate → Slalom → Return runs still pass, and run a Gazebo mission with `sim.gazebo.pilot_operator mission` until Return completes with zero contacts.

After that: stop the slalom search from backtracking into mapped gate buoys, then the Phase 2 recording plan as soon as the boat can float with the U92s.

## Log

### 2026-12-07 · Linux workstation, Gazebo in real time, Jetson split layout

- Installed ROS 2 Jazzy, Gazebo Harmonic 8.15 and VRX (`7609d1b`) in the `roboat-noble` distrobox (`deploy/sim-distrobox.sh`, `deploy/install-ros-jazzy.sh`). One command runs a session: `deploy/sim-session.sh`.
- Fixed from Gazebo runs: hull drag now matches the mission's thrust scale (linear 8.1, angular 2.05); the blue buoy hue starts at 103 so VRX water stops reading as blue; Pilot no longer aborts with status 134 when stopped with the ROS bridge on.
- Split layout ready to apply: `sim-session.sh --jetson ADDR` on the laptop, `deploy/write-ros-env.sh` and the opt-in `roboat-gazebo-client` service on the Jetson. Verified on one machine only.
- Claude Code is now the only coding agent; `.codex/` was removed and CLAUDE.md holds the rules.
- Tests: host 758 OK (35 skipped), container 758 OK with no skips, `tests/ros_smoke.py` OK.
- GitHub CI is green on `08a8bfb` (unit tests, ROS smoke, Uno compile). It had failed on every `main` push since at least 2026-12-05; the unit tests now run on Python 3.12, the Jetson's version.
- Review: [Phase 1–4 readiness](https://claude.ai/artifact/RGDKMsxZSs7PfuGZg4bxBe). Not ready to move on yet: Phase 2 has no measured numbers, and Phases 3–4 still need a full Gazebo pass.
