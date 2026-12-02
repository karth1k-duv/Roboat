# Roboat development handoff

Use this page to resume work across coding and review sessions. Keep current decisions and open checks here. Keep procedures and detailed evidence in the linked documents and Git history.

## Current state

- The [software plan](software-plan.md) defines the delivery order and acceptance criteria. The [competition inventory](competition-requirements.md) records the hardware baseline and which 2027 scoring details still need organizer confirmation.
- The [offline simulation guide](offline-simulation.md) covers Gate and Slalom, simulated ESP32 telemetry, disconnected Launch scoring, and ROS 2 Jazzy replay. The Windows check recorded in commit `9240f5b` passed all 44 Python tests. The [CI workflow](../.github/workflows/tests.yml) contains the Jazzy subscriber check.
- Coding, simulation, and review run on the laptop. The Jetson AGX Orin is the target for ARM64 validation, perception benchmarks, and onboard deployment. Follow the [solo workflow](solo-development.md) to pass a specific change between sessions.

## Pending checks

- The Jetson was unreachable from the laptop on Dec 2, 2026. During hardware validation, confirm the exact Orin module and memory, JetPack/L4T, CUDA, TensorRT, and power mode. Record the result in the [competition inventory](competition-requirements.md) before benchmarking perception.
- The [hardware inventory](competition-requirements.md#hardware-status) tracks the Uno, camera, ESP32, and network checks. Keep bench and field evidence separate from offline test results.
