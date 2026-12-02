# Roboat development handoff

Use this page to resume work across coding and review sessions. Keep current decisions and open checks here. Keep procedures and detailed evidence in the linked documents and Git history.

## Current state

- The [software plan](software-plan.md) defines the delivery order and acceptance criteria. The [competition inventory](competition-requirements.md) records the hardware baseline and which 2027 scoring details still need organizer confirmation.
- The [offline simulation guide](offline-simulation.md) covers Gate and Slalom, simulated ESP32 telemetry, disconnected Launch scoring, and ROS 2 Jazzy replay. The Windows check recorded in commit `9240f5b` passed all 44 Python tests. The [CI workflow](../.github/workflows/tests.yml) contains the Jazzy subscriber check.
- Both developers can use Codex or Claude Code. The owner works on `main`, and the collaborator works on `claude` in a separate checkout. Both tools use the same [project rules](../AGENTS.md). The collaborator syncs from `main` before starting work and [opens a pull request into `main`](solo-development.md#work-together-from-two-computers) to integrate changes. The Jetson AGX Orin is the target for ARM64 validation, perception benchmarks, and onboard deployment.
- The Dec 2 makerspace bench check restored SSH access. The Jetson enumerated the Uno R3 and both ZED 2i cameras. See the [bench inventory](competition-requirements.md#hardware-status).
- The full [Pilot](https://10.42.43.1:8443/) is available directly on the Roboat Wi-Fi. The [HTTPS installer](../deploy/install-live-pilot-https.sh) sets Simulation at startup and keeps unencrypted pilot HTTP on loopback. Verified an active, boot-enabled service, trusted HTTPS, both camera feeds, HTTP 401 for a mode request without the pilot password, and zero motor output with steering and actuator disarmed. Live steering, gamepad operation, actuator motion, and reboot behavior still need separate bench checks.
- The [read-only monitor](http://10.42.43.1:8082/) also remains available. The dock receiver accepted a status request from the Jetson and was waiting for its first physical ESP32 reading.
- Bench run `bench-uno-2026-12-02-FyujkqrF` uploaded the [Uno sketch](../BoatController/BoatController.ino) that commands B (1700 µs) on startup and STOP. The Uno compile and AVRDUDE readback matched all 5,772 firmware bytes. A serial query after reset reported B while disarmed. The Jetson [Pilot](https://10.42.43.1:8443/) acknowledged A (1400 µs) on command, then B after STOP, with zero propulsion output. The live service is active and boot-enabled, and Pilot was left in Real time with both controls disarmed. The 46 Python tests passed, including the check that Pilot accepts either firmware's reported STOP position only when disarmed. The previous firmware and Pilot server are backed up under `~/firmware-backups/bench-uno-2026-12-02-FyujkqrF/` on the Jetson. The laptop evidence is under `runs/bench-uno-2026-12-02-FyujkqrF/dock/`.

- Pilot labels the 1400 µs command **Up** (A) and the 1700 µs command **Down** (B). Verified the buttons and status mapping in JavaScript and checked the live Jetson HTTPS page and status endpoint. Pilot remained online in Real time at Down with both controls disarmed and zero motor output. See the [actuator controls](hardware.md#two-position-ds3218mg-servo).

## Pending checks

- The Uno acknowledged the servo commands over USB with the mechanism detached. Physical travel and a sustained USB link check remain open after a transient USB disconnect during the bench run. Follow the [bench procedure](hardware.md#two-position-ds3218mg-servo).
- Verify the exact Orin module SKU, then install and validate a compatible ZED SDK and native ROS 2 Jazzy through a separate setup session. The Dec 2 check found neither `pyzed` nor `rclpy` in the Jetson system Python. USB camera previews are available before SDK setup. See the [offline ROS checks](offline-simulation.md#verification-and-remaining-work).
- The [hardware inventory](competition-requirements.md#hardware-status) tracks the Uno, camera, ESP32, and network checks. Keep bench and field evidence separate from offline test results.
