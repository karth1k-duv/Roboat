# Roboat AIMM ICC 2027 game plan

Planning baseline, December 5, 2026. This replaces the earlier procurement-first plan.

**Goal: every available point on the course, in the Technical Design Report and in the design presentation, and finish ahead of Indiana University and Notre Dame.** In 2026 Purdue Indianapolis placed fourth on the water and sixth in both judged categories. IU and Notre Dame tied for first on the water, and IU won both judged categories. [2026 results](https://trine.edu/innovation-one/aimm/winners.aspx)

## 1. The plan on one page

1. **One autonomy stack, GPS-free by default.** The boat steers from what its cameras and LiDAR see, relative to the buoys, and never from GNSS. Every autonomous completion then also earns the GPS-agnostic bonus, so we don't maintain separate GPS and GPS-free modes. No GPS receiver rides on scored runs.
2. **Race sensor suite: 2 ZED 2i, 2 OAK-D Pro W PoE, 1 360° LiDAR, 2 FLIR thermal cameras, and a BNO085 backup IMU.** No radar, no third or fourth ZED, no new GNSS. The NEO-M9N stays in a box as a practice measuring tool. See [section 3](#3-race-sensor-suite).
3. **Software is the critical path, not hardware.** In order: buoy detection (Phase 2), local navigation, the mission runner with transitions, task behaviors, and the IR profile. All of it can be built and tested on recorded video and in simulation before the boat is in the water. See [section 5](#5-software-roadmap).
4. **Fix the electrical basics before adding load.** PoE+ for the OAKs, USB 3 for the ZEDs, a separate servo supply, motor-driver pull-downs, then current, temperature and leak monitoring. See [section 6](#6-electrical-plan).
5. **Spend the $5,000 on the whole boat.** Propulsion, power, task mechanisms and reliability come first. Sensors are mostly AIMM-supplied or already owned. See [section 7](#7-budget).
6. **Be judged on evidence.** Every practice run is archived with sensor provenance, times, contacts and interventions. The report (180 points) and presentation (200 points) are built from those runs. See [section 9](#9-report-and-presentation).

## 2. Where the points are

AIMM program support confirmed on December 2, 2026 that the website's Challenge Competition Scoresheet, Score Log, Technical Design Report rubric, Design Presentation rubric and Vehicle Safety Inspection checklist apply to 2027. The numbers below come from those documents. Whether the bonuses stack is still unconfirmed (see [section 11](#11-organizer-questions)). [AIMM rules and documents](https://www.trine.edu/innovation-one/aimm/rules.aspx) · [Score log](https://www.trine.edu/innovation-one/aimm/documents/Score%20LOG_2025.pdf) · [Scoresheet](https://www.trine.edu/innovation-one/aimm/documents/Challenge%20Competition%20Scoresheet_4-3-2025.pdf)

### Points per task, if all awards stack

Bonuses apply to Tasks 1–7: +10 autonomous completion, +5 GPS-agnostic, +5 IR/radar guidance and +10 autonomous transition, so up to +30 per task. Tasks 2 and 3 also have a +15 fastest-time award.

| # | Task | Base | Bonuses available | Task ceiling | Priority |
| --- | --- | ---: | --- | ---: | --- |
| 7 | Recover | 65 | +30 | **95** | 1 |
| 2 | Slalom | 40 | +30, +15 time | **85** | 2 (also a qualifier) |
| 3 | Challenge 3 (Evade) | 30 | +30, +15 time | **75** | 3 |
| 4 | Identify | 15 | +30, +25 random color | **70** | 4 |
| 1 | Gate | 15 | +30 | **45** | Qualifier, always first |
| 5 | Deploy | 10 | +30 | **40** | 5, paired with Receive |
| 6 | Launch | Stage-based | +30 | Stage-based +30 | Faculty-led |
| 8 | Receive | 30 | — | **30** | 5, paired with Deploy |
| 9 | Return | 10 | — | **10** | Ends every run |

Run-wide: up to **+60 for average task time** (needs at least four completed challenges). Penalties: −2 per buoy contact on Tasks 1–2, −5 per remote intervention, −30 for a failed waterline validation.

### Point totals

| Bucket | Points |
| --- | ---: |
| Base points, Tasks 1–5 and 7–9 (Launch excluded) | 225 |
| Autonomous completion, 7 × 10 | 70 |
| Autonomous transitions, 7 × 10 | 70 |
| GPS-agnostic, 7 × 5 | 35 |
| IR/radar guidance, 7 × 5 | 35 |
| Random color | 25 |
| Fastest times, Tasks 2 and 3 | 30 |
| Average task time | 60 |
| **Course total excluding Launch** | **550** |
| Technical Design Report | 180 |
| Design presentation | 200 |

What this tells us:

- **Bonuses are worth more than the base tasks** (325 bonus against 225 base). A boat that completes every task under remote control scores less than half of what the same boat scores autonomously, GPS-free, with clean transitions.
- **Transitions are worth as much as autonomy itself** (70 points). Seven separate demos, each started with the boat already pointed at the next buoy, lose all of them. The whole course has to run as one sequence from the dock.
- **GPS-agnostic is the cheapest bonus.** If the autonomy never uses GNSS, the 35 points come at no extra cost.
- **IR/radar is a separate 35.** It needs its own thermal guidance mode. It's worth building only once the RGB stack is reliable.
- **The judged categories are 380 points**, close to 70% of the course. IU won both in 2026. That's where a strong evidence archive pays off.
- **Clean beats fast.** One contact costs 2 points and an intervention 5, but a missed task loses its whole row. Speed awards come after the full route is repeatable.

## 3. Race sensor suite

**Decision: 2 ZED + 2 OAK + LiDAR + 2 FLIR + BNO085. No radar, no extra ZEDs, no GPS aboard.**

Why each choice:

- **FLIRs instead of ZEDs 3 and 4.** The FLIRs open the IR/radar bonus (up to 35 points), and the cameras are already on hand. AIMM lists the interface kits as per-team items. ZEDs 3 and 4 would cost about $1,000, earn no new award, and roughly double the camera load on the Jetson. The LiDAR already covers range all the way around, and the side OAKs cover colors on the beams.
- **No radar on the race boat.** The FLIRs can earn the same IR/radar award on their own. If the Simrad is a HALO20, it weighs about 13 lb without cable and draws 18 W typical. Small plastic buoys at close range are also a poor radar target. Keep it as a shore test only. Revisit it only if thermal can't see buoys at useful range. [HALO20 specifications](https://www.simrad-yachting.com/simrad/type/radar/halo20simradradar-645c8d41/)
- **No GPS aboard.** GNSS error (2–3 m standalone) is bigger than the clearance in a gate, so it can't steer the tasks anyway. Leaving it off guarantees the GPS-agnostic bonus. The $400 UM982 dual-antenna kit is cancelled and the money goes back to the boat.
- **BNO085 instead of a $630–1,000 tactical IMU.** No IMU measures speed: position worked out from acceleration drifts by meters within seconds. What we need from an IMU is heading, and the two ZEDs already provide 400 Hz gyros and magnetometers. The BNO085 (about $30) is an independent heading source that keeps working if a ZED drops out.

![Top-down Roboat race layout with front and rear ZEDs, OAK cameras on both beams, a centerline LiDAR mast, and two forward FLIRs flanking the front ZED](assets/roboat-dual-oak-layout.svg)

Boat frame: X forward, Y to port, Z up, from top-deck center, in inches. The reported envelope is 96 × 40 in. Existing values come from the [mount configuration](../config/sensor-mounts.json). Planned positions must be measured on the loaded boat before drilling, then saved in Settings → Sensor mounts. [Reported hull dimensions](../config/roboat-hull-reported.json)

| Sensor | Mount | Job | Interface | Status |
| --- | --- | --- | --- | --- |
| Front ZED 2i | X +34, Y 0, Z +4, facing forward | Main buoy camera: color, bearing and stereo range ahead. Primary gyro and magnetometer. Visual odometry. | USB 3 | Installed, USB 2 until locking cables arrive |
| Rear ZED 2i | X −41.5, Y 0, Z +3, facing aft | Full-hull gate clearance, objects behind, second gyro. | USB 3 | Installed, USB 2 until locking cables arrive |
| Starboard OAK-D Pro W PoE | X 0, Y −20, Z +0.5, facing starboard | Buoys passing on the right (slalom side checks), case approach. Detection runs on the camera. | PoE+ Ethernet | Installed, unstable on USB power until the PoE+ switch arrives |
| Port OAK-D Pro W PoE | X 0, Y +20, facing port (mirror) | Buoys passing on the left. Detection runs on the camera. | PoE+ Ethernet | Request from AIMM or borrow first, buy ($729) last |
| Ouster OS0-32 LiDAR | Raised mast on the centerline near midships, above every deck item | Range in every direction, independent of glare. Gate and slalom clearance, docking, the Recover approach. | Ethernet, own power via the interface box | Requested from AIMM with power, interface box, cable and mount |
| FLIR 1 | Beside the front ZED, turned about 30° to port | Thermal view ahead for the IR profile. It overlaps the front ZED so its detections can label thermal images. | USB through the Boson VPC kit | Camera on hand, interface kit requested from AIMM |
| FLIR 2 | Beside the front ZED, turned about 30° to starboard | Widens the thermal view ahead to about 100° or more, depending on the lens. | USB through the Boson VPC kit | Camera on hand, interface kit requested from AIMM |
| BNO085 IMU | Rigid, on the centerline forward of the battery, away from motor wiring | Backup heading and turn rate. | I²C on the sensor board, or USB | Buy (about $30) |
| NEO-M9N GNSS | Removable, X +26, Z −10 | Practice only: track, ground speed, thrust-to-speed table, checking GPS-free drift. Off the boat for scored runs. | USB | Installed |
| ESP32 floating sensor and dock receiver | Task hardware | Deploy and Receive. | Wi-Fi to the dock | Planned |

**Compute: the Jetson only.** Every camera, the LiDAR and all autonomy run on the one AGX Orin, with the router as the only other network device. No second computer: a Jetson Nano would add a network hop and failure points for little extra processing. The Arduino stays as the motor safety layer (its watchdog stops the motors if the Jetson stalls).

**Rates: every sensor runs as fast as it can.** No camera is slowed down to save processing, because latency matters more. If the Jetson falls behind, the fix is faster processing (GPU, TensorRT, detection on the OAKs), not lower frame rates.

### Drone (parked for now)

A small UAV that only flies overhead as a spotter for location, for example to see the course layout or where the boat is. It is not part of Launch, which is a separate task. AprilTags on the boat would let it find and track the boat. Parked until the boat's own tasks are on track. If it ever sends position or guidance to the boat, ask AIMM first, because it could cost the GPS-agnostic credit.

### What still has to be measured

- **USB 3 on the Jetson.** Both ZEDs at once at 720p, with dropped frames and delay logged over an hour. The handoff records both at USB 2 today. Stereolabs estimates about 250 MB/s per ZED at 1080p30, so two are fine on paper. [Stereolabs multi-camera guidance](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/multi-camera)
- **FLIR model and frame rate.** Boson cores ship in 60 Hz and 9 Hz (export) versions and several lens widths. Record which ones we have before planning the IR profile.
- **Lens variants.** Check whether each ZED 2i has the 2.1 mm (wide) or 4 mm lens. That changes coverage and depth range.
- **Thermal contrast.** Whether FLIRs see the actual buoys at 5, 10 and 20 m, in sun and in overcast. If they don't, drop the IR profile and its 35 points before buying anything for it.
- **LiDAR returns.** Whether the OS0-32 sees the actual buoys at the ranges we need, and its blocked sectors with the boat loaded.
- **Power.** The whole suite is roughly 100–125 W by estimate: Jetson up to about 60 W, LiDAR 15–20 W, two OAKs about 6–10 W each, two ZEDs about 2 W each, the switch, FLIRs and access point. Measure it with everything running before relying on the Jackery.
- **Trim.** Loaded waterline and freeboard with all mounts fitted. A failed waterline check costs 30 points.

## 4. How the boat navigates without GPS

The boat works in a **local frame**: the dock is (0, 0) and 0° is the heading at the start. Everything it sees is placed in that frame.

| Layer | What it does | Where it lives |
| --- | --- | --- |
| Sensor ingest | Timestamped records from each sensor: ZED frames and depth, ZED IMU at 400 Hz, OAK detections, LiDAR scans, FLIR frames, BNO085. Each record keeps source, sequence, capture time, validity and software revision. | `roboat/sensors/`, `roboat/core/records.py` |
| Perception | Finds buoys and the case in each camera. For each detection: class (red, green, purple, orange, yellow, blue, zebra, case), bearing from the pixel and the mount transform, and range from ZED depth or a matching LiDAR cluster. | New `roboat/perception/` (Phase 2) |
| Boat map | Fuses detections from all cameras and the LiDAR into one list of objects relative to the boat. Published as the existing `boat_map` record, which the dashboard already draws. | `roboat/core/map_snapshot.py`, [record format](software-plan.md#boat-relative-dashboard-map) |
| Local state | Heading from the gyros, corrected by the magnetometer and by known buoys. Speed and position from four sources, best first: closing speed on a buoy it can see, ZED visual odometry and LiDAR scan matching, and a thrust-to-speed table recorded with GPS in practice. | `roboat/localization/`, `roboat/autonomy/compass.py` |
| Course memory | Every buoy seen is stored in the local frame and kept. Returning to the dock or a buoy it passed earlier is a straight drive, not a search. | New, Phase 3 |
| Mission runner | Runs the course as one sequence: Gate → Slalom → Challenge 3 → Identify → Deploy → Launch → Recover → Return. Each task is a behavior with entry conditions, success checks, a timeout and a fallback. | New `roboat/missions/` (Phase 4) |
| Transitions | Between tasks: a pre-planned leg from the published course layout ("from the gate exit, head 40° for 12 s"), then an expanding search if the next marker isn't in view. | Phase 4 |
| Guidance | Turns a target point into steering and thrust. The Go to point controller is reused, with the target given in the local frame instead of latitude and longitude. | `roboat/autonomy/goto.py` |
| Safety | Unchanged: the armed operator lease, STOP, the 0.35 s link lapse, the 60 s idle disarm, the Uno watchdog and the hardware kill switch. Autonomy is only ever a Pilot drive source. | `server.py`, `BoatController/` |
| Evidence | A per-run log of which sensors actually steered, the mode (GPS-free or IR), task start and end times, contacts and interventions. That log is the proof for the GPS-agnostic and IR/radar bonuses. | `roboat/competition/`, `roboat/core/run_manifest.py` |

**IR profile.** A separate guidance mode whose steering inputs are only the FLIRs (and the IMU, if AIMM allows it). It starts without state from the RGB stack and logs its inputs, so the IR/radar award can be shown. RGB can still pick the Identify color if AIMM allows it.

**Speed between tasks.** Inside a task, time depends on how early the boat sees the buoys and how confidently it commits, and GPS wouldn't help. Between tasks, GPS-free costs a few seconds when the next marker is out of view. Pre-planned legs, the course memory and the LiDAR's range win most of that back.

## 5. Software roadmap

| Phase | Work | Done when | Needs |
| --- | --- | --- | --- |
| 1 — Ground Control and safety | Pilot, sensors, Settings, logs, Go to point, magnetometer calibration, safety audits. | **Done** (release `e042e29`). Water checks still listed in the [handoff](../HANDOFF_STATUS.md). | — |
| 2 — Buoy detection | Record buoy video with both ZEDs (pool, lake, sun, overcast, glare, waves). Label it. Start with color segmentation plus ZED depth. Move to a small learned detector (TensorRT on the Jetson, on-camera on the OAKs) if held-out accuracy falls short. Publish detections to `boat_map`. Add a replay tool that runs the detector on recordings. Restore ZED SDK depth from the parked `zed-sdk-wip` branch. How to run, record, label and replay: [perception guide](perception.md). | 98% held-out color accuracy, range error under 10% from 2 to 15 m, under 100 ms from frame to `boat_map`, and no false buoys on open water in replays. | Recorded video now. USB 3 cables for full-rate depth. |
| 3 — Local navigation | Gyro heading hold, the local frame, course memory, Gate and Slalom behaviors, and shared simulated and real boat map inputs. | **Software verified.** 100 seeded Gate and 100 seeded Slalom runs with full-hull clearance and zero contacts. Water target remains 9 of 10 clean Gate → Slalom runs. | Measured thrust table, perception field check and water time. [Guide](autonomy.md) |
| 4 — Mission runner and transitions | Whole-course sequence, pre-planned legs, expanding search, GPS-free Pilot drive source and provenance consumed by scoring. | **Software verified.** 100 seeded Gate → Slalom → Return runs, with the five Phase 5 stubs logged as skips. The virtual Pilot also completed the course. | Field course configuration and supervised water checks. [Guide](autonomy.md) |
| 5 — Task behaviors | Identify (judge's color entered in Ground Control, then find and touch it), Deploy (zebra buoy, release), Recover (find the case, lift, confirm it's aboard), Challenge 3, Return to the dock. Launch with the faculty lead. | Each task completed autonomously in practice, with evidence. | Task hardware |
| 6 — IR profile | FLIR ingest, thermal buoy detection, IR-only guidance. | Gate and Slalom completed on thermal alone. | FLIR interface kits, thermal contrast confirmed |
| 7 — Speed | Raise speed caps per task, tighten turns, time every segment. | Average time under the target set after Phase 5, with no new contacts. | Phases 3–5 |

**Go to point** (click on the map, the boat drives there by GPS) stays as a practice tool and gets no new features. It's still useful for tuning steering, recording the thrust-to-speed table and testing heading, and its controller becomes the GPS-free guidance in Phase 3. It can't earn the GPS-agnostic bonus.

**Ground Control** displays the boat map on existing screens. The Phase 4 mission state is available through the mission API and its provenance log is readable as JSONL. The Automation tab retains its waypoint and Go-to-point controls. [Mission API and evidence](autonomy.md#pilot-api)

## 6. Electrical plan

These items need the electronics team's review before ordering. Pinouts and part suggestions are in [docs/future-sensors.md](future-sensors.md) and [docs/hardware.md](hardware.md).

**Fix now, before more water time:**

- **PoE+ switch** (802.3at, 60 W or more total PoE, gigabit, ideally 12 V input). The OAK crashes on USB power. The switch also carries the LiDAR and the access point.
- **USB 3 locking cables** for both ZEDs. Today they run at USB 2, capped at 1344×376 and 15 fps.
- **A separate 5–6 V UBEC (3 A or more) for the servo.** It runs off the Arduino's 5 V today.
- **10 kΩ pull-downs on the MD30C PWM inputs**, so the drivers stay off while the Uno boots or resets.

**Power layout:**

- Battery → main fuse → kill switch → propulsion bus (MD30Cs and U92 ESCs), with a fuse per branch.
- A separate regulated electronics bus for the Jetson, switch and LiDAR interface box, so motor surges can't brown out the computer.
- The kill switch cuts propulsion. Check against the [inspection checklist](https://www.trine.edu/innovation-one/aimm/support-information/Competition%20Vehicle%20Competition%20Safety%20Inspection.pdf) whether it must also cut the electronics.

**Monitoring** (one small sensor board, separate from the motor Uno, so adding sensors never touches the motor firmware):

- A battery shunt for voltage, current and energy used.
- A Hall current sensor on each motor, through an ADS1115.
- DS18B20 temperature probes on the motor drivers, battery and electronics box.
- Leak probes in the electronics box and the lowest point of the hull.
- An E-stop status input through an optocoupler. It's status only and never replaces the hardware cutoff.

**Why it matters for points:** a run that dies halfway scores nothing, and the report rubric rewards measured testing. Current and temperature logs also settle the Minn Kota against U92 motor decision with data.

## 7. Budget

$5,000 for the whole boat next semester, under AIMM's $5,000 limit on additional direct costs. Donated and university resources have a separate $5,000 fair-market-value limit and the combined project $10,000. Ask AIMM how supplied kit items count. [Budget rules](https://www.trine.edu/innovation-one/aimm/rules.aspx)

| Area | Allowance | Covers |
| --- | ---: | --- |
| Propulsion | $1,000 | New motors if the Minn Kota and U92 trials justify them, matched drivers or ESCs, mounts, spare props |
| Power and safety | $800 | Power distribution, fuses, kill switch, regulated electronics supply, batteries as needed, waterproofing |
| Electrical monitoring | $300 | Battery shunt, current sensors, ADS1115, temperature and leak probes, the sensor board |
| Sensors and networking | $1,000 | Second OAK ($729, only if AIMM can't supply or lend one), PoE+ switch (about $60), USB 3 locking cables (about $60, if AIMM's cords don't arrive), BNO085 (about $30), brackets, mast, Ethernet and cables |
| Hull and deck | $350 | Mounts, ballast retention, repairs |
| Recover and Return | $550 | Case lift, a limit switch or load cell to confirm the case is aboard, dock practice |
| Deploy and Receive | $250 | ESP32 sensor, float, enclosure, release, dock receiver |
| Launch | $250 | Faculty-led inspection and approved test materials |
| Practice and evidence | $200 | Practice buoys in every color, course markers, recording supplies |
| Contingency | $300 | Breakage and rework. Grows to about $1,000 if AIMM supplies the second OAK. |
| **Total** | **$5,000** | |

Ask AIMM for these before buying anything: the OS0-32 with its full accessory kit, both Boson VPC interface kits, the ZED cords, and a second OAK. The 2025 per-team list includes one OS0-32, two ZEDs with 5 m cords, a Boson USB VPC kit and a Boson USB/Analog VPC kit. [Per-team materials list](https://www.trine.edu/innovation-one/aimm/documents/AIMM%20ICC_Team%20items%20for%202025.pdf)

**Now, with $0:** Phase 2 software, recording buoy video with the ZEDs we have, the ESP32 bench test, the AIMM requests, and the organizer questions.

## 8. Timeline

| When | Software | Hardware and electrical | Water and evidence |
| --- | --- | --- | --- |
| December | Phase 2: record and label buoy video, first detector, replay tool | AIMM requests, wiring fixes (UBEC, pull-downs), measure the sensor mounts | Bench: gyro sign and drift, depth against measured distance |
| January | Phase 2 finished, Phase 3 started | PoE+ switch and USB 3 cables in, OAK and ZEDs at full rate, LiDAR if supplied | Motor comparison (Minn Kota and U92), thrust-to-speed table with the M9N, magnetometer calibration, detector on real water |
| February | Phases 3–4: Gate → Slalom → Return GPS-free, then the full sequence in simulation | Monitoring board, task mechanisms, FLIR interface | Target 9 of 10 clean Gate → Slalom runs. Identify, Deploy/Receive and Recover trials |
| March | Phases 5–6, then speed | Freeze the configuration | Three full judged-style rehearsals with zero unplanned contacts or interventions. IR profile on Gate and Slalom |
| April | Bug fixes only | Spares packed | Report due **April 2**. Field trials and presentation **April 16**. Course **April 17, 2027** |

[Event dates](https://www.trine.edu/innovation-one/aimm/participant-information.aspx)

**On competition day:** run the highest-scoring configuration that has proven repeatable first. Use the remaining time for retries or timed runs as the judges allow.

## 9. Report and presentation

380 points, scored by the published rubrics. [Report rubric](https://www.trine.edu/innovation-one/aimm/support-information/AIMM%20ICC%20Technical%20Design%20Report_3-18-2025.pdf) · [Presentation rubric](https://www.trine.edu/innovation-one/aimm/support-information/AIMM%20ICC%20Design%20Presentation.pdf)

- **Name an evidence lead.** They collect from every test: Git revision, sensors actually used, task and segment times, contacts, interventions, shore video, and what changed after each failure.
- **Lead with the GPS-free story.** It's a clear design decision backed by data: drift measured against the M9N, detection accuracy, and the completion rate over the season.
- **Show the safety design.** Leases, STOP, watchdogs and the audits are real engineering the judges can follow.
- **Show the budget reasoning.** Why radar, extra ZEDs and RTK were left out, and what the money bought instead.
- Archive each attempt with [run manifests](competition-requirements.md#archive-a-run) and label simulation, bench and field runs.

## 10. Risks and fallbacks

| Risk | Fallback |
| --- | --- |
| Glare or waves break color detection | Exposure control, a polarizing filter on the front ZED, LiDAR range to confirm, and more varied training video |
| Visual odometry fails on open water | Gyro heading, buoy closing speed and the thrust-to-speed table |
| AIMM can't supply the LiDAR | ZED depth only (shorter range). Price a smaller LiDAR from the contingency only if trials show range is costing completions |
| FLIRs can't see buoys | Drop the IR profile and its 35 points. No money is spent on it until contrast is proven |
| The Jetson can't keep up | Every camera stays at its fastest rate (lowest latency). Instead: run detection on the OAKs, use TensorRT and the GPU, and share raw frames instead of re-encoding them |
| AIMM rules that the IMU or a practice-recorded course plan breaks GPS-agnostic | Search-based transitions from what the cameras see |
| A sensor drops out mid-run | Each behavior slows, holds or aborts on stale data. Operator STOP and the kill switch are always available |

## 11. Organizer questions

AIMM's December 2 reply passed the scoring questions to the scoring lead, Jason Blume. Keep these open until he answers.

| Question | What it decides |
| --- | --- |
| Can the autonomy, GPS-agnostic, IR/radar and transition awards be awarded together on one run? | Whether the 325 bonus points are reachable in one route |
| Does an IMU count as GPS-agnostic? Can the IR/radar mode use an IMU for stabilization and RGB for the Identify color? | Inputs to the GPS-free and IR profiles |
| Can a thrust-to-speed table or course legs recorded with GPS during practice be used on a GPS-agnostic run? | How transitions are planned |
| How do judges verify sensor-related bonuses? | The format of the provenance log |
| Can a repeated task earn more points with different sensors? How is average task time calculated across deployments? | Retry and timing strategy |
| Is Identify limited to one selected color? Are center and rim landing awards mutually exclusive? | Identify and Launch budgets |
| Which Gate and Slalom numbering and completion requirements apply? | Mandatory tasks and their order |
| How do previously supplied kit items count toward the budget? | The procurement ledger |
| Is a spotter UAV allowed, and would its position data affect the boat's GPS-agnostic credit? | Whether to build the drone option (parked) |
