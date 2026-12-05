# Future sensors for Roboat

This is a shopping and wiring brief for the electronics team. It lists the sensors the boat doesn't have yet, why each one matters, suggested parts, and how each should connect so the software can use it immediately.

None of these are wired today. The part numbers are suggestions. Check each one against our real currents, voltages and enclosure before ordering. Section 7 lists the open questions.

## 1. Official sensor configuration (2026-12-04)

This is the boat's sensor suite for now. Everything runs on the Jetson AGX Orin. The 2027 race suite decided on 2026-12-05 is 2 ZED, 2 OAK, LiDAR, 2 forward FLIRs and a BNO085, with no GPS aboard on scored runs, no radar and no extra ZEDs. The reasons are in the [AIMM 2027 game plan](aimm-2027-competition-plan.md#3-race-sensor-suite).

| Hardware | Placement | Status |
|---|---|---|
| ZED 2i #1 | Forward-facing | Installed |
| ZED 2i #2 | Rear-facing | Installed |
| OAK-D Pro W PoE | Right-facing | Installed |
| u-blox NEO-M9N GNSS | Front | Installed. Practice only; off the boat for scored runs |
| Arduino Uno R3 | Drives both Minn Kota MD30Cs, both U92 ESCs and the servo | Installed |
| Second OAK-D Pro W PoE | Left-facing | **Request** |
| 360° LiDAR | Elevated centerline | **Request** |
| RTK GNSS + correction source | — | **Cancelled** (GPS-free race plan) |
| Gigabit 802.3at PoE+ switch | Electronics compartment | **Request** |
| FLIR thermal cameras ×2 | Forward, flanking the front ZED, 30° out | On hand. **Request** the Boson VPC interface kits |
| BNO085 IMU | Centerline, forward of the battery | **Buy** (about $30), backup heading |
| Radar | — | Shore test only. Not on the race boat |

Measured positions in the boat frame (X forward, Y left, Z up, from the rough top-deck center; inches):

| Sensor | X | Y | Z | Facing |
|---|---|---|---|---|
| Front ZED | +34 | 0 | +4 | Forward |
| Rear ZED | −41.5 | 0 | +3 | Backward |
| NEO-M9N GNSS | +26 | 0 | −10 | — |
| OAK (right) | 0 | −20 | +0.5 | Right (not re-measured since the move) |

What we can't measure yet: battery voltage, current and energy, the current each motor draws, motor and driver temperatures, prop RPM, water in the hull, whether the E-stop is pressed, and true heading when the boat is stopped.

## Equipment request

- **Gigabit 802.3at (PoE+) switch with enough PoE budget for both OAKs.** Each OAK-D Pro W PoE needs a full PoE port, and its IR projector and depth raise the draw. Choose a switch with at least two 802.3at ports and a total PoE budget of 60 W or more, so both OAKs have headroom, plus spare gigabit ports for the LiDAR and the Jetson. A 12 V DC-input model runs straight from the boat battery. Today the OAK runs from USB power on the Jackery, and it crashes and drops off the network under load. This switch fixes that.
- **Second OAK-D Pro W PoE**, left-facing, to mirror the right one.
- **360° LiDAR** on an elevated centerline mast, Ethernet to the switch. Check its supply voltage and whether it's PoE-powered or needs its own DC feed.
- **RTK GNSS with a correction source.** *Cancelled on 2026-12-05: scored runs are GPS-free, so the money goes back to the boat. Kept here for reference.* The NEO-M9N can't do RTK. Two options:
  - A u-blox ZED-F9P rover on the boat, plus your own ZED-F9P base station on a tripod and a telemetry radio to send corrections. This works anywhere, including the competition site.
  - The rover alone, with corrections from an NTRIP caster over the Jetson's internet link. This only works where a caster and internet are available.

  For heading as well as position, add a second F9P antenna (moving base; see Priority 5).

## Next measurements and tests

- Re-check the rear ZED's offsets and orientation. The center point is rough.
- Re-measure the OAK's position since the move.
- Collect indoor buoy distance measurements to calibrate depth.
- Test all cameras running at the same time on the AGX once the OAK has PoE power and the ZEDs have USB 3 cables.
- Map the actual blind spots before requesting another ZED.

## To buy for the hardware we already have

- **Gigabit PoE switch or injector for the OAK-D Pro W PoE** (802.3af or 802.3at, gigabit). The OAK currently runs from USB power on the Jackery, and it crashes and drops off the network once its pipeline works hard. A proper PoE supply should let it run color and depth at full rate. A small managed or unmanaged PoE switch also gives spare ports for the boat network.
- **USB 3 (SuperSpeed) USB-C cables for both ZED 2i cameras**, short and rated 5 Gbps or better. Today both ZEDs run at USB 2 and are capped at 1344×376 and 15 fps. With USB 3 they step up to 720p at 60 fps on their own.
- **5–6 V UBEC rated at 3 A or more** for the servo. See the next section.
- **10 kΩ resistors** for the MD30C PWM pull-downs. See the next section.

## Wiring fixes to do first

These two items aren't sensors, but they protect the boat while the sensors go in.

- **Separate 5 V supply for the servo.** The DS3218MG servo currently runs from the Uno's 5 V pin. It can draw 2–3 A when it starts or stalls, while the Uno's USB-fed 5 V supplies only about 0.5 A. A hard move can reset the Uno, which drops the serial link, stops all motors mid-run and jerks the servo. Fit a 5–6 V UBEC rated at 3 A or more, powered from the battery: UBEC + to the servo's red wire, UBEC − to Uno GND, and the servo signal stays on D9. Until then, a 470–1000 µF capacitor across the servo's power wires near the servo reduces the sag.
- **10 kΩ pull-downs on the MD30C PWM inputs.** Fit one resistor from PWM to signal GND at each MD30C input. The left driver's PWM comes from Uno D5 and the right driver's from D6. While the Uno resets or is unplugged, its pins float. The pull-down holds the command low so the Minn Kotas can't twitch. After fitting, check with the Uno unplugged that each PWM input reads 0 V.

## 2. What to add, in priority order

### Priority 1: battery voltage, current and energy

- **Part:** Victron SmartShunt (300 A or 500 A), one on the propulsion battery. Add a second one on the electronics supply if that's a separate battery.
- **Connection:** the shunt goes in the battery negative lead. Connect its VE.Direct port to the Jetson with a Victron VE.Direct-to-USB cable.
- **Why:** it gives accurate voltage, current, consumed amp-hours and state of charge with no calibration. Energy-per-run comparisons in the Testing tab need paired voltage and current.
- **Battery:** the propulsion battery is the 12.8 V, 100 Ah LiFePO4 (`propulsion-1`).

### Priority 2: current for each motor

- **Part:** 4 × Allegro ACS758LCB-050B Hall-effect current sensors on breakout boards, one per motor: MK1, MK2, U92-1, U92-2.
  - Each is ±50 A, bidirectional, 40 mV/A at 5 V, with about 100 µΩ in the path.
  - It's galvanically isolated, so the signal side isn't connected to motor power.
- **Wiring:** put each sensor in series with that motor's positive lead, between the driver or ESC output (or its supply) and the motor. Use wire and lugs rated for the motor current.
- **Reading:** read the analog outputs through an ADS1115 16-bit I²C ADC (one ADC covers four channels), not the Uno's 10-bit pins, for about 10× better resolution.
- **Check first:** each Minn Kota Endura C2 30 draws up to about 30 A, and we measured about 25 A. Confirm the U92's peak current from the ApisQueen datasheet. If any motor can exceed 50 A, use the ACS758LCB-100B instead.

### Priority 3: temperatures

- **Part:** about 6 waterproof DS18B20 probes (stainless tip, ±0.5 °C).
- **Placement:** both MD30C heatsinks, both U92 ESCs, the propulsion battery and the electronics box air.
- **Wiring:** all probes share one 1-Wire data pin with one 4.7 kΩ pull-up to 3.3 V or 5 V. Each probe has a unique ID, so we can tell which is which. Label each probe and send us the ID-to-location list.
- **Why:** Cytron rates the MD30C at 30 A continuous at room temperature, so the driver temperature under load is the number to watch.

### Priority 4: leak and E-stop status

- **Leak:** 1–2 leak probes in the electronics box and the lowest point of the hull, for example the Blue Robotics SOS Leak Sensor. Each gives a digital "wet" output.
- **E-stop status:** wire a spare contact on the kill switch or main relay, through an optocoupler, to a digital input. Ground Control and the logs will then show when the E-stop is pressed. This is status only. It never replaces the hardware cutoff.

### Priority 5: true heading and precise position (cancelled, see the RTK note above)

- **Part:** a dual-antenna RTK GNSS, for example 2 × u-blox ZED-F9P boards (moving base and rover) with two multiband antennas. Ready-made kits such as ArduSimple simpleRTK2B heading kits combine them.
- **Mounting:** put the antennas as far apart as practical along the hull (1 m or more; the hull is 96 in long), with a clear view of the sky.
- **Why:** the current receiver only gives a course once the boat is moving. Dual antennas give heading when stopped, which docking and buoy approach need. With RTK corrections from a base or NTRIP, positions are accurate to centimeters.
- **Connection:** USB to the Jetson.

### Priority 6 (optional): prop RPM

- **Part:** a small magnet on each prop hub and a potted, waterproof Hall sensor next to it on the lower unit, giving one pulse per turn.
- **Note:** the shafts are underwater, so this is the hardest item to build reliably. As far as we know, the U92 ESCs don't report RPM. Motor current plus GPS speed covers most of what RPM would tell us, so build this last.

## 3. One sensor board, separate from the motor Uno

Everything in priorities 2–4 and any RPM pulses should go on **one small dedicated board** connected to the Jetson by USB. An ESP32-S3 or an Arduino Nano Every both work.

Keep this board separate from the Uno that drives the motors. That keeps the motor firmware small and safety-focused, and adding sensors never means reflashing it.

Suggested connections on the sensor board:

| Signal | Interface |
|---|---|
| ADS1115 (4 × ACS758 outputs) | I²C |
| DS18B20 chain | 1 digital pin, 4.7 kΩ pull-up |
| Leak probes | Digital inputs |
| E-stop status (through an optocoupler) | Digital input |
| RPM Hall sensors (optional) | Interrupt-capable digital inputs |

Power the board from the Jetson's USB. If it's powered any other way, give it its own small fuse.

## 4. What the board should send

The software already has slots for these readings. The recorder stores `voltage_v`, `current_a`, `rpm` and `temperature_c` per asset. Have the board print one JSON object per line over USB serial at 115200 baud, about 20 times per second:

```json
{"asset_id": "MK1", "current_a": 18.4, "temperature_c": 41.2}
{"asset_id": "MK2", "current_a": 17.9, "temperature_c": 40.8}
{"asset_id": "U92-1", "current_a": 6.1, "temperature_c": 35.0}
{"asset_id": "U92-2", "current_a": 6.3, "temperature_c": 34.7}
{"asset_id": "electronics", "temperature_c": 38.5}
{"asset_id": "hull", "leak": false, "estop_pressed": false}
```

Rules:
- Use the asset IDs exactly as written: `MK1`, `MK2`, `U92-1`, `U92-2`, `propulsion-1`, `electronics`, `hull`.
- Use SI units: volts, amps, °C, RPM.
- If a reading fails, send `null` for that field. Don't send a made-up number.
- Leave out timestamps. The Jetson timestamps each line when it arrives.
- Send the Victron shunt's data separately over its own USB cable. The software will read it directly.

## 5. Wiring and safety notes

- **Current sensors carry full motor current.** Use lugs and wire rated for at least the motor's peak current. Add strain relief and keep the sensors dry.
- **Keep signal wiring away from motor wiring.** Use twisted pairs for analog signals and keep them short. The ACS758's isolation keeps motor-power ground off the sensor board, so don't add a separate ground link between them.
- **Fuses and the cutoff stay as they are.** Fuses and the physical cutoff stay the real protection. Software readings are for monitoring and logging only.
- **Waterproof everything below the deck:** probes, leak sensors and any RPM sensor.
- **Document what you build.** Send the software team a photo and a pin list of the finished board, and the DS18B20 ID-to-location list.

## 6. USB 3: how to check the ZED cameras

Both ZED 2i cameras are connected at **USB 2 speed (480 Mbit/s)** right now. That limits their resolution and frame rate, and it will limit ZED depth.

**How to check.** On the Jetson, run:

```bash
lsusb -t
```

Find the lines with `Class=Video`. At the end of each line:
- `5000M` or `10000M` means USB 3.
- `480M` means USB 2.

You can also run `cat /sys/bus/usb/devices/*/speed`. Each ZED shows up as vendor `2b03`.

Today, one ZED plugs straight into a Jetson port and the other goes through a USB 3 hub. Both still came up at USB 2.

**Common causes and fixes:**
1. **The cable is USB 2 only.** Many USB-C cables are. Use the Stereolabs cable or a cable marked SuperSpeed or 5/10 Gbps, and keep it short.
2. **The port.** Plug straight into one of the Jetson's USB 3 ports. The AGX Orin developer kit has USB 3 on both its USB-A and USB-C ports; check NVIDIA's port diagram. Avoid passive extensions.
3. **The connector isn't fully seated, or the connector is worn.** USB 3 uses extra pins. If they don't make contact, the device quietly falls back to USB 2. Reseat the plug, or try flipping the USB-C end.
4. **Hubs.** Use a powered USB 3 hub, or better, one camera per Jetson port.

After a change, run `lsusb -t` again. Each ZED's video interface should read `5000M`.

## 7. Open questions for the electronics team

- What is the U92's peak current? This decides between the 50 A and 100 A ACS758.
- Is the electronics supply (the Jackery) shared with anything else, and what voltage does it feed the Jetson?
- Where will the second propulsion battery (`propulsion-2`) go, if we add it? It would get its own SmartShunt.
- Is there room for two GNSS antennas at least 1 m apart with a clear view of the sky?
