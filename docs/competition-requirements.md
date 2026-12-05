# Competition evidence and hardware inventory

AIMM program support confirmed on December 2, 2026 that the published scoresheet and score log apply for 2027. Use their point entries for practice and planning. Record organizer decisions on the Gate and Slalom qualifiers, retries, eligible sensors, and award combinations before creating a 2027 rules file. [AIMM competition plan](aimm-2027-competition-plan.md#organizer-decisions-pending) · [Published scoresheet](https://www.trine.edu/innovation-one/aimm/documents/Challenge%20Competition%20Scoresheet_4-3-2025.pdf)

| Practice requirement | Owner role | Acceptance evidence |
| --- | --- | --- |
| Gate departure, entry, exit, and contact | Navigation | Timestamped full-hull clearance replay, observer video, and judge outcome |
| Slalom route, contact, and timing | Navigation | Ordered passes, boundary clearance, contact count, and judge timing |
| Evade/LiDAR result and timing | Field lead | Approved course bounds and judge results with entry and exit times |
| Assigned color and random selection | Perception | Judge assignment, held-out classification metrics, and observed result |
| Sensor deployment | Environmental | Deployment observation and matching device ID |
| Launch inspection and outcomes | Faculty | Disconnected mock, inspection record, and judge outcome linked to attempt |
| Recover stage and condition | Field lead | Observer or judge records for contact, retrieval stage, condition, and delivery |
| Receive at base and data delivered | Environmental | Wireless receiver log and validated export tied to the deployed device |
| Return | Navigation | Finish-marker observation and judge confirmation |
| Autonomy and transitions | Navigation | Mission state, sensor provenance, and intervention timeline |
| GPS and IR/radar eligibility | Faculty and navigation | Actual input provenance and organizer confirmation |
| Timing awards | Scoring | Onboard and official times with judge award |
| Waterline, safety, and budget | Faculty | Inspection and budget records signed off before field use |
| Report and presentation | Evidence lead | Reproducible figures linked to archived runs |

## Hardware status

| Item | Status | Next evidence |
| --- | --- | --- |
| AGX Orin | Dec 2 SSH verified Developer Kit, 61 GiB visible RAM, Ubuntu 24.04, L4T 39.2.2, CUDA 13.2, TensorRT 11.4.1, NVMe, and MODE_30W. | Confirm the module SKU and validate compatible SDK packages before benchmarking. |
| Uno R3 and twin MD30C propulsion | The Jetson identified the Uno R3 at `/dev/ttyACM0`. Pilot status showed Simulation, disarmed controls, and zero motor output. | Verify watchdogs and physical outputs under faculty supervision. |
| Two ZED 2i cameras | Both ZED 2i devices enumerated over 480 Mb/s USB paths. Both pilot preview endpoints returned JPEGs. | Verify camera serials, lens variants, loaded poses, USB 3 connectivity, SDK depth and IMU, and one-hour dual-camera capture. |
| EAP225 and Roboat LAN | EAP225 team-reported. The laptop reached the Jetson over `EF2-Roboat2.4`, and the Jetson reached the dock receiver on the same LAN. | Confirm AP and DHCP configuration. Verify packets from the physical ESP32. |
| Hull | Reported 96 × 40 in, cameras ±7 in from centerline, motor edge offset 4.25 in. | Measure loaded dimensions, taper, freeboard, camera pose, and motor center spacing. |
| Carriage and DS3218MG | Team-reported installed. | Faculty inspection and independently recorded judge outcome. |
| ESP32 and VEML7700 | Planned. | Bench meter comparison, enclosure check, and one-hour delivery test. |
| Extra cameras, GNSS, IMU, LiDAR, radar, thermal, UAV, recovery actuator | Optional or unconfirmed. | Inventory or demonstrate a measured need before integration. |

Keep one record per attempt, with simulation, bench, and field evidence identifiable. Record facility and observer details in the team archive. Use GitHub for schemas, rules, fixtures, and reviewable documentation.

## Archive a run

Use the same run ID for the boat and dock. Supply calibration IDs, device IDs, firmware versions, and clock information as a metadata JSON object when available. Put evidence in the created host folder, stop all writers, then seal it. Copy the sealed folders to the archive and verify each copy.

```text
python -m roboat.core.run_manifest init runs run-01 dock --type simulation --revision YOUR_GIT_SHA --ruleset practice
python -m roboat.core.run_manifest seal runs run-01 dock
python -m roboat.core.run_manifest verify ARCHIVE_ROOT run-01 dock
```
