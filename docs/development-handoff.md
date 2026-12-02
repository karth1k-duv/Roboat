# Roboat development handoff

Use this page to resume work across coding and review sessions. Keep current decisions and open checks here. Keep procedures and detailed evidence in the linked documents and Git history.

## Current state

- The [software plan](software-plan.md) defines the delivery order and acceptance criteria. The [competition inventory](competition-requirements.md) records the hardware baseline and which 2027 scoring details still need organizer confirmation.
- The [offline simulation guide](offline-simulation.md) covers Gate and Slalom, simulated ESP32 telemetry, disconnected Launch scoring, and ROS 2 Jazzy replay. The Windows check recorded in commit `9240f5b` passed all 44 Python tests. The [CI workflow](../.github/workflows/tests.yml) contains the Jazzy subscriber check.
- Coding, simulation, and review run on the developers’ computers. The owner uses Codex, and the collaborator uses Claude Code in their own checkout. Both start from the same Git revision and use [separate task branches and pull requests](solo-development.md#work-together-from-two-computers). The Jetson AGX Orin is the target for ARM64 validation, perception benchmarks, and onboard deployment.
- The Dec 2 makerspace bench check restored SSH access. The Jetson enumerated the Uno R3 and both ZED 2i cameras. The active and enabled pilot service returned JPEG previews from both cameras and reported online Simulation with steering and actuator disarmed and both motor outputs at zero. Simulation was set for the running session. The service starts in serial mode after a restart. See the [bench inventory](competition-requirements.md#hardware-status).
- The dock receiver accepted a status request from the Jetson over the Roboat LAN and was waiting for its first physical ESP32 reading. The pilot listens on Jetson loopback. The separate [read-only LAN monitor](http://10.42.43.1:8082/) is active and enabled at boot. Verified both camera feeds from the laptop and HTTP 405 for writes. The pilot stayed disarmed in Simulation during setup. The [service definition](../deploy/roboat-monitor.service) and [installer](../deploy/install-monitor-jetson.sh) reproduce the setup.

## Pending checks

- Verify the exact Orin module SKU, then install and validate a compatible ZED SDK and native ROS 2 Jazzy through a separate setup session. The Dec 2 check found neither `pyzed` nor `rclpy` in the Jetson system Python. USB camera previews are available before SDK setup. See the [offline ROS checks](offline-simulation.md#verification-and-remaining-work).
- The [hardware inventory](competition-requirements.md#hardware-status) tracks the Uno, camera, ESP32, and network checks. Keep bench and field evidence separate from offline test results.
