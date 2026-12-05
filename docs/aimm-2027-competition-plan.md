# Roboat AIMM ICC 2027 competition plan

Planning baseline, December 5, 2026. Aim for every eligible point across the course, Technical Design Report, and design presentation. The spring funding target is **$5,000 for the entire boat**. It covers propulsion, safety, task mechanisms, testing, electronics, and sensors.

Purdue Indianapolis placed fourth on the water and sixth in the report and presentation in 2026. Indiana University and Notre Dame tied for first on the course. The team target is a repeatable full course with documented sensor use, clean transitions, and measured improvements that can be shown to judges. [2026 results](https://trine.edu/innovation-one/aimm/winners.aspx)

## Sensor layout

The proposed race configuration is **two outward-facing OAKs, two to four ZEDs, a 360° LiDAR, FLIR thermal cameras, and radar, with no GPS receiver aboard**. Start with the front and rear ZEDs and the two side OAKs shown below. Qualify LiDAR and the first FLIR on that baseline, then evaluate the second FLIR and the existing Simrad. Test extra ZED positions only after trials identify a repeatable coverage gap.

![Top-down Roboat layout with front and rear ZEDs, OAK cameras on both sides, a centerline LiDAR, and two proposed FLIR mounts](assets/roboat-dual-oak-layout.svg)

The boat's reported envelope is 96 × 40 in. X points forward, Y points to port, and Z points up from top-deck center. Coordinates refer to sensor housings. Measure optical offsets and confirm the sightlines with the loaded boat before drilling or saving updated transforms. [Reported hull dimensions](../config/roboat-hull-reported.json) · [Current mount configuration](../config/sensor-mounts.json)

| Sensor | Layout and role | Status |
| --- | --- | --- |
| Front ZED 2i | Centerline, X +34 in, Z +4 in, heading 0°. Buoy color, range when depth is valid, and primary gyro input. | Existing mount |
| Rear ZED 2i | Centerline, X −41.5 in, Z +3 in, heading 180°. Stern clearance and aft observations. | Existing mount |
| Starboard OAK-D Pro W PoE | X 0 in, Y −20 in, Z +0.5 in, heading −90°. Outward view for a side marker or recovery approach. | Existing mount. Recheck after any move. |
| **Port OAK-D Pro W PoE** | Mirror the starboard camera around X 0 in, Y +20 in, facing outward at +90°. Measure actual Z, roll, and pitch after fitting. | **Planned second OAK. Request or borrow first.** |
| Ouster OS0-32 360° LiDAR | Raised on the centerline near midships. Check the entire sweep for blocked sectors with the boat loaded. Supplies range for ordinary GPS-free navigation. | Requested from AIMM with power, interface, cable, and mount. |
| FLIR 1 | Forward thermal view beside the front ZED. Position it so both sensors see the same practice markers. | Camera on hand. Compatible interface and mount pending. |
| FLIR 2 | Adjustable aft-port trial position. Move it to the sector where thermal trials show a gap. | Camera on hand. Interface and usefulness pending. |
| u-blox NEO-M9N | Removable practice reference for position and ground speed. Leave it ashore in the proposed race configuration. | Existing. Defer a new RTK receiver and base station. |
| Simrad radar | Bench and shore evaluation for IR/radar guidance. Add to the race layout if it improves reliable eligible completions and passes the loaded trim check. | Team reports one on hand. Confirm the exact model and data interface. |
| ESP32 floating sensor | Measure an approved environmental quantity and transmit samples to the dock receiver. | Task hardware. Validate the float, device ID, and data delivery. |

The new port OAK, LiDAR, and FLIR locations are planning positions. The existing values above come from the repository configuration. Record each sensor's hardware ID, time source, and verified camera-to-hull transform at integration.

## Scoring profiles

**GPS-free course profile.** The course details require onboard completion without GPS or external control intervention. Start each run in a fresh local frame aligned to a known launch heading or observed course markers, with the M9N removed for the proposed race setup. Use the ZEDs, OAK views, and LiDAR when available to line up for gates, verify passage, and find the next course marker. Use the gyro for short turns and re-establish alignment at the next observed landmark. During loss of the required observations, slow, hold, or abort according to the supervised recovery procedure. Keep the physical stop and operator takeover available. [Course details](https://www.trine.edu/innovation-one/aimm/documents/AIMM-ICC%20Competition%20Course%20Details%2012-13%202025.pdf)

**IR/radar guidance profile.** Start with one FLIR and test real buoy visibility at useful ranges. Evaluate radar alongside thermal if it provides reliable range that improves completions. Restrict the guidance process to the organizer-approved inputs and initialize it without state from other sensors. Log the actual inputs and any intervention or source change. The score log shows one IR/radar award per eligible task. The course details restrict guidance to IR and/or radar. Confirm the treatment of IMU stabilization, RGB color classification, and source changes between tasks before claiming credit. [Course details](https://www.trine.edu/innovation-one/aimm/documents/AIMM-ICC%20Competition%20Course%20Details%2012-13%202025.pdf) · [Score log](https://www.trine.edu/innovation-one/aimm/documents/Score%20LOG_2025.pdf)

**Practice instrumentation.** Use the M9N, shore video, and Ground Control logs to compare repeat runs. Use measured course marks and shore video for reference when the M9N's position uncertainty is larger than the clearance being checked. Retain data age and fix accuracy in the record. Reconsider a borrowed RTK setup and InCORS if water testing identifies a practical need for a separate GPS-assisted profile. The course plan uses onboard guidance. A live drone feed would require an organizer eligibility decision and adds a separate aircraft to manage.

## Course work and published points

AIMM program support confirmed on December 2, 2026 that the website's Challenge Competition Scoresheet, Score Log, Technical Design Report rubric, Design Presentation rubric, and Vehicle Safety Inspection checklist are current for 2027. Use those published documents for planning. [AIMM rules and documents](https://www.trine.edu/innovation-one/aimm/rules.aspx)

The rules page calls Slalom Challenge 1 and lists Slalom and Challenge 3 as requirements for the primary vessel. The course details call Gate Challenge 1 and Slalom Challenge 2, and say Challenge 1 must be completed to record a score. Rehearse Gate and Slalom and confirm which tasks are required to qualify and record a score. [Current rules](https://www.trine.edu/innovation-one/aimm/rules.aspx) · [Course details](https://www.trine.edu/innovation-one/aimm/documents/AIMM-ICC%20Competition%20Course%20Details%2012-13%202025.pdf)

| Task | Published points used for planning | Team acceptance evidence |
| --- | ---: | --- |
| Gate | 15 | Untethered departure, gate entry, and full-hull exit. Archive the observer video and contact count. |
| Slalom | 40 | Four correct passes with no unplanned contact. Record entry and exit at the official timing gates. |
| Challenge 3 | 30 | Confirm the course and judge criteria with faculty. Record ordinary marked-channel navigation, the official result, and the timing split. |
| Identify | 15 + 25 random color | Practice each allowed color. Record the judge's assignment and successful contact under the approved selection procedure. |
| Deploy | 10 | Float deployed untethered in the judged area by the zebra buoy. Match the deployed device to the receiver log. |
| Launch | Stage-based | Faculty-led inspection and approved event procedure. Exercise status and scoring in a disconnected mock and record judged outcomes. |
| Recover | 65 | Identify and contact the case (10), secure it (10), fully lift it clear of the water (25), and deliver it to the dock (20). Record condition and judge confirmation. |
| Receive | 30 | Show a working dock link (20) and deliver validated data to the judges (10). |
| Return | 10 | Complete the marked return under onboard guidance. Record observer and judge confirmation. |

For eligible Tasks 1–7, the scoresheet lists **+10 autonomous completion**, **+5 GPS-agnostic**, and **+5 IR/radar guidance** per task, with **+10 per credited autonomous transition**. Seven eligible GPS-free tasks would yield 35 points if awarded. Seven eligible IR/radar tasks would also yield 35 if awarded. Plan complete transitions in one route and confirm how awards stack.

The form lists **+15 for each of two fastest segment times** and **up to 60 for average task time**, with at least four completed challenges required for the overall timing award. Reserve the first scored opportunity for a complete, reliable setup. Use remaining time for retries or faster runs as the judges permit. Track applicable buoy contacts (−2 each), remote interventions (−5 each), and a failed waterline validation (−30) on practice scorecards. [Score log and deductions](https://www.trine.edu/innovation-one/aimm/documents/Score%20LOG_2025.pdf) · [Scoring and retry details](https://www.trine.edu/innovation-one/aimm/documents/Challenge%20Competition%20Scoresheet_4-3-2025.pdf)

## Funding and procurement

| Whole-boat allocation | Allowance | Use |
| --- | ---: | --- |
| Propulsion | $1,000 | Motor replacements if trials justify them, matched drivers or ESCs, mounts, and spare props |
| Power and safety | $800 | Power distribution, protection, cutoff and link-loss readiness, batteries as needed, and waterproofing |
| Hull and deck | $400 | Equipment mounts, ballast retention, deck repairs, and securing loads |
| Navigation and electronics | $700 | Reliable USB 3, PoE, cables, brackets, and a verified sensor gap if funded |
| Deploy and Receive | $250 | ESP32 sensor, float, enclosure, and dock receiver |
| Recover and Return | $550 | Retrieval and lift, position or collection feedback, and dock practice |
| Launch challenge | $350 | Faculty-led inspection and approved test materials |
| Practice and judging evidence | $250 | Buoys, course markers, and recording supplies |
| Contingency | $700 | Breakage, rework, or measured hardware gaps |
| **Total** | **$5,000** | **Whole boat** |

These are team planning allowances. Keep the roughly $400 previously considered for GNSS within the whole-boat balance. Release it for a measured need after water testing. Track earlier countable purchases against the posted $5,000 additional direct-expense limit. The posted limits for donated and university resources and the combined project are $5,000 at fair market value and $10,000, respectively. Confirm the accounting treatment of supplied kit items with AIMM. [Budget rules](https://www.trine.edu/innovation-one/aimm/rules.aspx)

1. **Request the AIMM kit items first.** The 2025 per-team list includes one OS0-32, two ZEDs with 5 m cords, a Boson USB VPC kit, and a Boson USB/Analog VPC kit. Confirm which items were allocated to Indianapolis and ask for the LiDAR's matching installation accessories. A second OAK is an additional request because the list shows one OAK. [Per-team materials list](https://www.trine.edu/innovation-one/aimm/documents/AIMM%20ICC_Team%20items%20for%202025.pdf)
2. **Get the existing feeds reliable.** Verify both ZEDs enumerate at USB 3 and record concurrently on the AGX Orin. Size the PoE network for both proposed OAK ports and the EAP225-Outdoor if it shares the switch. Verify the switch's input supply, powered-port budget, and separate LiDAR power requirements. Record frame drops and end-to-end delay under a full sensor load.
3. **Prove the need for paid cameras.** Borrow the port OAK or temporarily trial an existing camera at that angle. Compare the same approach from multiple offsets and record misses. For targets already in view with unreliable range, prioritize testing the supplied LiDAR. Evaluate any third or fourth ZED one at a time against a recorded coverage gap. At 1080p30, Stereolabs estimates roughly 250 MB/s per USB ZED, about 1 GB/s for four. Verify the Orin's USB controller layout, live perception latency, dropped frames, and recording stability with the intended suite. Check power and loaded trim before committing additional mounts. [Stereolabs multi-camera guidance](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/multi-camera)
4. **Earn each new sensor's place on the loaded boat.** Get one forward FLIR working before committing a second mount. If the Simrad is a HALO20, the vendor lists about 13 lb without cable and 18 W typical. Confirm data reaches the Jetson and that actual buoy returns justify carrying it. Check trim and waterline for the full competition load. [HALO20 specifications](https://www.simrad-yachting.com/simrad/type/radar/halo20simradradar-645c8d41/)

## Trials and team checkpoints

- **December, bench and replay.** Establish a repeatable loaded reference and document the sensor IDs and fields of view. Validate RGB and depth against measured distance, gyro turn sign and drift, ESP32 data and dropouts, and GPS-free mission replay. Keep propulsion isolated for bench perception and actuator-mock tests. Use [offline replay](offline-simulation.md) and the [localization guide](localization.md).
- **January, core water trials.** With the faculty-approved safety setup, compare the two Minn Kotas and two U92s in matched pair and mixed configurations with the same load and course. Compare course time and repeatability, steering drift, stopping distance, and observed power and temperatures. Use a reserve for a new motor or driver when the measured result justifies it. Let the qualified pair establish the low-speed GPS-free Gate → Slalom → Return baseline. [Propulsion lab procedure](propulsion-testing.md)
- **February, integrate the tasks.** Repeat Gate and Slalom with offset starts, glare, waves, camera interruption, and a blocked view in safe trials. Validate permission to retain sensor-derived heading and evidence under scoring modes. Run all requested colors, bench-to-dock sensor communication, the complete case recovery, and the approach to the marked return. Validate four credited completions in a timed practice window.
- **March, rehearse the whole course.** Target three full judged-style rehearsals, with a repeatable start, no unplanned contacts or takeovers, and valid completion evidence. Time both segments and compare run-to-run repeatability before raising speed. Rehearse electrical cutoff, loss-of-link behavior, and the loaded waterline inspection with the safety lead. Freeze the validated configuration in time for the report. [Inspection checklist](https://www.trine.edu/innovation-one/aimm/support-information/Competition%20Vehicle%20Competition%20Safety%20Inspection.pdf)
- **April, deliver the evidence.** AIMM lists the report due **April 2**, field trials and presentation on **April 16**, and the course competition on **April 17, 2027**. The linked rubrics allocate **180 points for the report** and **200 for the presentation**. Use run plots and examples of faults fixed to support the strategy, design choices, and testing. [Event dates](https://www.trine.edu/innovation-one/aimm/participant-information.aspx) · [Report rubric](https://www.trine.edu/innovation-one/aimm/support-information/AIMM%20ICC%20Technical%20Design%20Report_3-18-2025.pdf) · [Presentation rubric](https://www.trine.edu/innovation-one/aimm/support-information/AIMM%20ICC%20Design%20Presentation.pdf)

## Ground Control and evidence

Use the AGX Orin to ingest the cameras and ranges over the appropriate interfaces. The Arduino remains responsible for the existing propulsion interface and the ESP32 reports deployed samples to the dock receiver. Use the existing Ground Control sections for practice, status, sensor views, experiment records, and mount calibration. Implement and verify new scoring modes in simulation and replay before any supervised trial.

The handoff records two ZEDs at USB 2 speeds during bench bring-up and existing OAK RGB, depth, and IMU data. Verify those streams again after the USB 3 and PoE changes and before relying on them for guidance. The existing GNSS **Go to point** workflow is available for supervised practice once its field checks are complete. The GPS-free course profile is planned work. [Current hardware and software evidence](../HANDOFF_STATUS.md)

Archive each attempt with the Git revision, course and ruleset version, task and gate times, selected and actually consumed sensors, calibration IDs, data age and validity, operator inputs, and observer or judge outcome. Capture shore video where permitted. Label simulation, bench, and field runs. Before claiming hardware readiness, record USB/PoE stability, gyro and depth validity, on-water trim, and all outstanding safety checks. [Ground Control guide](ground-control.md) · [Evidence and run archive](competition-requirements.md)

## Organizer decisions pending

The December 2 reply referred the scoring questions to the scoring lead. Keep these decisions open until AIMM replies.

| Open question | Decision it affects |
| --- | --- |
| Can autonomy, GPS-agnostic, IR/radar, and transition awards stack? | Which profiles and awards to plan for on one completed route. |
| Which sensors and supporting measurements qualify, and how will judges verify them? | Guidance inputs, GPS-free evidence, and whether IMU stabilization or RGB classification can accompany IR/radar guidance. |
| Can a repeated task earn additional points with different inputs? How is average task time calculated across deployments? | Whether to retry a completed task and how to prioritize speed attempts within the allotted hour. |
| Is Identify limited to one selected color? Are center and rim landing awards mutually exclusive? | The points to budget for Identify and Launch. |
| Which Gate and Slalom numbering and completion requirements apply? | The mandatory tasks, their order, and the points needed to record a run. |
| How should previously supplied kit items count toward the budget? | The cost and fair-market-value ledger for the proposed sensor suite. |
