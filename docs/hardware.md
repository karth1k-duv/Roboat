# Roboat hardware and bench guide

The boat uses an Arduino Uno R3 and one Cytron MD30C driver per trolling motor. The onboard computer connects to the Uno by USB serial and serves the pilot dashboard over the private hotspot.

## Wire the signal side

Power the Uno R3 over USB from the onboard computer. Connect its logic signals to **two MD30Cs** as shown below. The Uno's default PWM on D5 and D6 is within the MD30C's supported range.

| Uno R3 pin | Port MD30C, left motor | Starboard MD30C, right motor |
| --- | --- | --- |
| D5 | PWM | |
| D7 | DIR | |
| D6 | | PWM |
| D8 | | DIR |
| GND | Signal GND | Signal GND |

On each MD30C Rev 2.0, set **JP6 to EXT PWM**. JP4 can be in either position with external PWM selected. The code supplies speed on PWM and direction on DIR, using sign-magnitude control. Check the labels against the manual if your board is an earlier revision.

Fit a **10 kΩ pull-down from PWM to signal GND at each driver** to hold the command low while the Uno resets or is unplugged. Place it at the driver input and verify the input stays low in both conditions before enabling propulsion power.

### U92 underwater thrusters

The two ApisQueen U92 ESC signal leads go to **D10 (U92-1, left)** and **D11 (U92-2, right)**, each with its ground to Uno GND. Keep each ESC's red (BEC) lead off the Uno 5 V rail. The sketch drives both pins with Servo-library pulses at 1500 µs neutral and ±400 µs at full command (1100–1900 µs). It writes neutral before attaching each pin, on disarm and on the 300 ms watchdog. Pilot commands the U92s separately from the Minn Kotas through the **Motors** selector. To reverse one U92, flip `U92_LEFT_INVERTED` or `U92_RIGHT_INVERTED` and re-upload with propulsion power off. The Minn Kotas use `LEFT_INVERTED` and `RIGHT_INVERTED` the same way; both are `true` after the 2026-12-03 water test.

## Connect propulsion power

With propulsion power disconnected, connect each driver's power input to its protected battery supply branch and each motor's two leads to that driver's motor output pair. Both drivers can share one suitable 12 V battery. Use the terminal labels to distinguish the battery inputs from the motor outputs. The motor current flows through the driver power wiring.

**For your measured 25 A load, follow Cytron's recommendation to solder the power and motor wires directly to the designated underside pads for applications above 20 A.** Add strain relief and insulation and inspect the joints before reconnecting the battery. See section 6.1 of the linked manual.

If both motors draw 25 A at the same time, their combined load is about 50 A. The two motor ratings add up to 60 A. Cytron rates the MD30C at 30 A continuous at room temperature and 80 A peak for one second. Check your motors' startup and stall current against those limits and check driver temperature under sustained load in the installed enclosure.

Use DC-rated circuit protection close to battery positive, protection sized for each driver supply branch, and an accessible physical propulsion cutoff. Size conductors and protection from the equipment manuals, run length, ampacity, and battery fault current. Follow the driver's regenerative braking power-source requirements. Keep the drivers dry. The dashboard's percentage limits PWM duty. Current protection belongs in the hardware.

## Two-position DS3218MG servo

Install **Servo** by Arduino from Library Manager before uploading `BoatController/BoatController.ino`.

| Connection | Wire to |
| --- | --- |
| Servo signal (typically orange or yellow) | Uno D9 |
| Servo power (typically red) | External regulated 5 V supply rated for at least 3 A |
| Servo ground (typically brown or black) | Supply negative and Uno GND |

Power the Uno as usual over USB and connect only the supply negative to Uno GND. The servo takes its power directly from the external supply. Verify the wire colors on your unit. [DS3218 datasheet](https://www.dsservo.com/d_file/DS3218%20datasheet.pdf)

Disconnect the D4 switch. With propulsion power disconnected and the servo detached from its linkage, upload the sketch and start the normal `python server.py --serial PORT --pilot-password-file PATH` service with your Uno device path. Update both the sketch and the server for live servo control. The existing `--simulate` flag lets you test the same controls without an Uno.

When a live Uno port is configured, Simulation monitors the board with zero-output STOP and supported neutral U92 frames. Simulator drive and servo controls stay in the virtual boat. Pilot waits 2.2 seconds after opening the port because USB can reset the Uno. Switching modes closes and reopens the port, so the reset may recur.

1. Enter the Pilot password. Drive controls can stay disarmed.
2. Select **Up** (A) or **Down** (B), or press **T** on the keyboard or **X** on an enabled Xbox controller to select the other position. Each click or press requests one move. To change the key or button, open **Settings** and edit **Toggle servo** for the relevant device.
3. In Real time, the panel shows the Uno-acknowledged commanded position. The servo holds that position while the pilot page and serial link remain active. Check that **STOP** and loss of the serial link both command B while the Uno and servo still have power. Simulation also starts and stops at **Down** (B).

The Uno commands **Down** (B, 1700 µs) at startup. Select **Up** (A) to command 1400 µs. Pilot authorizes one move per position request. STOP, disarm, a mode change, or loss of the browser heartbeat for 350 ms returns the servo to **Down** in both modes. In Real time the Uno also returns to **Down** if it receives no servo frames for 300 ms. The browser stops sending servo heartbeats when the Pilot page loses focus or the operator leaves Pilot. Adjust `SERVO_POSITION_A_US` and `SERVO_POSITION_B_US` in the sketch and upload again to change them.

## ZED 2i mounting and dry check

- Mount the wide 2.1 mm camera, if available, on a rigid bow crossmember on the centerline. Aim straight ahead with both lenses level side to side. Start about 5° down. With the boat loaded, adjust the height until the bow and deck gear clear the view of the approach. Check the vessel envelope with the team before finalizing the mount. [AIMM ICC rules](https://www.trine.edu/innovation-one/aimm/rules.aspx)
- Put the second camera near the bow edge on a removable bracket. Start about 25° down and aim at the water immediately ahead of the boat. Give it a clear view of the area a future pickup or sensor-release mechanism would use. Adjust its height and aim with the loaded boat so that the deck stays out of the working view and the camera stays clear of spray.
- Give each camera a direct USB 3 port for initial tests. Use the locking cable, add strain relief, and label each camera by serial number. Record the lens type and mount position, height, pitch, and yaw. The two units each measure stereo depth independently. Use the SDK timestamps if combining observations later. [ZED 2i mechanical specifications](https://docs.stereolabs.com/docs/products/cameras/zed/specifications) · [USB multicamera setup](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/multi-camera/)
- With propulsion power disconnected, start with the forward camera at HD720/30 and record a practice approach in ZED Explorer. Measure where each buoy leaves the image when centered and when offset. Near the gate, the buoys spread toward the outer edges of the view. The simulator uses its own position to finish the crossing. A live run needs a verified position estimate and enough clearance to get the stern past the buoy line. [Rectified camera field of view](https://support.stereolabs.com/articles/8809264540-what-is-the-camera-focal-length-and-field-of-view) · [ZED Explorer](https://docs.stereolabs.com/docs/development/zed-tools/zed-explorer/)

For a browser preview on the Jetson, add `--camera DEVICE` once per ZED when starting `server.py` with OpenCV installed. Use each camera's `video-index0` device under `/dev/v4l/by-path/` so its identity follows its USB port. Open **Cameras** on the pilot page to see a preview from each camera's left lens. The preview also works in simulation while the motors are disconnected.

## PWM limits

The default settings allow PWM 255 on each motor independently. To make the full-output configuration explicit, start with your actual COM port and Wi-Fi IP in the command below.

```sh
python server.py --serial COM5 --bind 192.168.43.21 --pilot-password-file PATH --max-power 100 --max-total-pwm 200 --budget-amps 60
```

On the website, enter the pilot password, arm the controls, and set the **Thrust command** slider to **100%** to request full duty. The slider starts at 15% each time the page loads.

| Full joystick command at 100% thrust | Left PWM | Right PWM |
| --- | --- | --- |
| Both motors forward | 255 / 255, 100% | 255 / 255, 100% |
| Left motor only | 255 / 255, 100% | 0 |
| Both motors reverse | -255 / 255 | -255 / 255 |
| Pivot left | -255 / 255 | 255 / 255 |

The Uno accepts each channel's command independently from -255 to 255. The server applies the optional command ceilings listed below.

| Setting | Meaning | Full-output value |
| --- | --- | --- |
| `--max-power` | Requested PWM ceiling for each motor | 100 |
| `--max-total-pwm` | Sum of both motors' absolute PWM percentages | 200 |
| `--budget-amps` | Optional combined estimate based on the model below | 60 |

These values are also the defaults. Earlier commands containing `--budget-amps 20`, `--budget-amps 30`, or lower PWM ceilings will still reduce output. Use the full command above to select the full range.

## Estimating current

The motor-current model assumes each motor draws 30 A at 100% PWM and scales that assumption with duty.

```text
estimated total amps = 30 × (absolute left PWM + absolute right PWM) / 255
```

This model produces an estimated 30 A per motor, or 60 A combined, at full PWM. The actual current remains unmeasured and varies with motor load, speed, battery voltage, and startup or stall conditions. Cytron rates each MD30C for 30 A continuous at room temperature and 80 A peak for one second. Verify actual motor current against the driver's ratings during hardware testing.

The graph shows PWM duty. Every amp readout is labeled as an estimate. The Arduino ramps speed changes, holds zero for the reversal pause, and forces zero PWM after loss of serial commands.

## Manual server setup

1. Save your existing Arduino sketch. With propulsion power off, open `BoatController/BoatController.ino` in the Arduino IDE, select your board and port, and upload. Close the serial monitor so the Python server can open that port.
2. Install the serial library and list the ports on the **onboard computer**.

   ```sh
   python -m pip install -r requirements.txt
   python server.py --list-ports
   ```

3. Join both computers to the private hotspot. Look up the onboard computer’s **Wi-Fi IPv4 address** in Wi-Fi settings, with `ipconfig` on Windows, or with `ip -4 addr` on Linux. Substitute your actual address and USB port in the command below.

   ```sh
   # Windows
   python server.py --serial COM5 --bind 192.168.43.21 --pilot-password-file PATH

   # Linux
   python server.py --serial /dev/ttyACM0 --bind 192.168.43.21 --pilot-password-file PATH
   ```

4. From the **pilot laptop**, open the address printed by the onboard server, such as `http://192.168.43.21:8080`. Enter your configured password in **Pilot password**.

For manual server launches, supply `--pilot-password-file PATH` or set `ROBOAT_PILOT_PASSWORD_FILE` to a private file readable by the service. The deployment service sets the environment variable for its own password file.

If the page opens on the onboard computer but times out on the pilot laptop, check the onboard firewall’s private-network TCP 8080 rule and whether the hotspot allows clients to reach each other. If the hotspot isolates clients, have the onboard computer host the hotspot or use a private router that permits local traffic. Keep the server on the private hotspot. If the onboard Wi-Fi IP changes, restart with the new address.

If the page loads and shows **Arduino offline**, check the selected port, USB data cable, and uploaded sketch. Give a classic Uno or Nano a few seconds to reboot after the port opens. If the port changes after reconnecting, list the ports again and restart the server.

## Update a manually installed Windows server

1. Stop the running Python server with **Ctrl+C**. Open a checkout containing the server, its sibling Python modules, and the `web` directory from the same revision.
2. With propulsion power off, upload the updated `BoatController/BoatController.ino` to the Uno R3. Close the Arduino Serial Monitor afterward.
3. Install the Python dependencies from that checkout with `python -m pip install -r requirements.txt`.
4. Restart the server with your COM port, Wi-Fi IP, and the command under [PWM limits](#pwm-limits).
5. Refresh the pilot page. The thrust slider starts at 15%; raise it to 100% to request full duty.

## Bench and launch checks

1. With propulsion power off, use a meter or scope on the logic outputs. Verify both PWM pins stay low at boot and after pressing **STOP**. Hold a direction, then disconnect the hotspot. Verify the outputs go low and stay low on reconnection.
2. With the Arduino still powered, stop the serial stream and verify both PWM pins go low within the 300 ms firmware watchdog window. Also check that the driver remains neutral when the Arduino is unplugged and that the physical cutoff works.
3. Verify direction on each side at low duty in a secured test setup that follows the motor manufacturer’s instructions. If a side runs backward when you command forward, flip its `LEFT_INVERTED` or `RIGHT_INVERTED` setting and re-upload with propulsion power off.
4. Do the first water test tethered, at low duty, with the propeller area clear. The dashboard starts at 15% command and permits full output on both motors with the defaults. Increase commands gradually during the tethered test, accounting for the model limitations above. Reverse commands ramp the affected motor to zero and hold zero for at least 350 ms before changing polarity. Check how long your propellers take to slow down and tune `REVERSAL_PAUSE_MS` for your hardware.

## References

- [Arduino PWM pins](https://support.arduino.cc/hc/en-us/articles/9350537961500-Use-PWM-output-with-Arduino)
- [Cytron MD30C product specifications](https://www.cytron.io/p-30amp-5v-30v-dc-motor-driver)
- [MD30C manual](https://docs.google.com/document/d/178uDa3dmoG0ZX859rWUOS2Xyafkd8hSsSET5-ZLXMYQ/view)
- [Blue Sea Systems DC circuit protection](https://www.bluesea.com/support/articles/Circuit_Protection/98/DC_Circuit_Protection)
- [Minn Kota trolling motor wiring guide](https://minnkota.johnsonoutdoors.com/us/support/trolling-motor-installation-guides/trolling-motor-wiring-and-battery-guide)
- [Littelfuse fuse characteristics and time-current curves](https://www.littelfuse.com/assetdocs/fuseology-selection-guide?assetguid=e0a12d55-c89a-4e06-94e0-9fe3281f889f)

- [Cytron on load, startup and stall current](https://my.cytron.io/tutorial/peak-current-vs-continuousrated-current)
