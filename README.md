# Twin-motor boat controller

This version uses an **Arduino Uno R3 and two Cytron MD30C drivers**, one per trolling motor. Each MD30C has one motor channel. Two drivers let the Arduino control the motors independently for steering.

The laptop opens a page served by the computer on the boat. Both computers join the same private Wi-Fi hotspot. The onboard computer uses USB serial to send commands to the Arduino and read back its PWM outputs.

## Practice a two-buoy gate

Start `python server.py --simulate`, or use the simulation service on the Jetson. Enter the pilot code and choose **Run gate**. The model starts off-center, lines up with a 4 m practice gate, and stops once the whole simulated hull clears the buoy line. **STOP** cancels the run. An expired pilot session also stops it. The exercise uses synthetic buoy visibility and boat position. The gate command is available only in simulation.

Run the checks with `python -B -m unittest discover -s tests`.

### Jetson hotspot and wired Xbox controller

To bring up the `Roboat-Pilot` hotspot after a restart, run `sudo nmcli connection up id Roboat-Pilot` on the Jetson. Join that Wi-Fi on the laptop. With the simulator listening on Jetson loopback port 8080, run the following in Windows Terminal. Replace `JETSON_USER` with the Jetson login and keep the terminal open.

```powershell
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8081:127.0.0.1:8080 JETSON_USER@10.42.42.1
```

On the Jetson, `sudo nmcli --show-secrets -g 802-11-wireless-security.psk connection show id Roboat-Pilot` displays the Wi-Fi passphrase. For the simulator's current pilot code, run `sudo journalctl -b -u roboat-sim.service -o cat | grep '^Pilot code'`.

Plug the Xbox controller into the laptop with a USB data cable. Open [the local pilot page](http://127.0.0.1:8081/) in Edge or Chrome, select **Use Xbox controller**, and press a button so the browser detects it. The SSH tunnel makes the pilot page available at localhost for browser gamepad access. It uses the laptop's direct connection to the Jetson.

- Center the stick, release **RB** and **B**, and click **Arm controls**. Hold **RB** with the stick centered, then use the **left stick** for forward, reverse, and steering.
- Release **RB** to send neutral. **B**, unplugging the controller, and loss of page focus disarm. During gate simulation, pressing **RB** stops the run so you can arm manual controls.
- Press **D-pad up** or **D-pad down** to change thrust by five percentage points per press.
- While disarmed, open **Configure controls** to select the drive stick and reassign the Xbox buttons or keyboard shortcuts. The page saves these bindings in the current browser. **Restore defaults** resets them, and **Escape** and **Space** remain available to stop an active run.

### ZED 2i mounting and dry check

- Mount the wide 2.1 mm camera, if available, on a rigid bow crossmember on the centerline. Aim straight ahead with both lenses level side to side. Start about 5° down. With the boat loaded, adjust the height until the bow and deck gear clear the view of the approach. Check the vessel envelope with the team before finalizing the mount. [AIMM ICC rules](https://www.trine.edu/innovation-one/aimm/rules.aspx)
- Put the second camera near the bow edge on a removable bracket. Start about 25° down and aim at the water immediately ahead of the boat. Give it a clear view of the area a future pickup or sensor-release mechanism would use. Adjust its height and aim with the loaded boat so that the deck stays out of the working view and the camera stays clear of spray.
- Give each camera a direct USB 3 port for initial tests. Use the locking cable, add strain relief, and label each camera by serial number. Record the lens type and mount position, height, pitch, and yaw. The two units each measure stereo depth independently. Use the SDK timestamps if combining observations later. [ZED 2i mechanical specifications](https://docs.stereolabs.com/docs/products/cameras/zed/specifications) · [USB multicamera setup](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/multi-camera/)
- With propulsion power disconnected, start with the forward camera at HD720/30 and record a practice approach in ZED Explorer. Measure where each buoy leaves the image when centered and when offset. Near the gate, the buoys spread toward the outer edges of the view. The simulator uses its own position to finish the crossing. A live run needs a verified position estimate and enough clearance to get the stern past the buoy line. [Rectified camera field of view](https://support.stereolabs.com/articles/8809264540-what-is-the-camera-focal-length-and-field-of-view) · [ZED Explorer](https://docs.stereolabs.com/docs/development/zed-tools/zed-explorer/)

## Joystick and output graphs

Drag the on-screen joystick with the mouse or a finger. Moving farther from the center increases the command. Up and down control forward and reverse. Left and right add steering. Release the joystick to apply zero PWM and brake. The small center dead zone helps keep the motors stopped while your finger is near the center. The direction buttons and keyboard controls are also available.

Press **+** or **=** to increase the thrust slider by **5 percentage points**. Press **-** to decrease it by 5 points. The numeric keypad's plus and minus keys also work. Each key press makes one change. The shortcuts work while holding a direction or the joystick and stay within the slider's allowed range. The shared estimate budget also applies. Typing in the pilot-code field and Ctrl/Alt/Windows shortcuts keeps its normal behavior.

The graph plots each motor's absolute PWM duty over the last 60 seconds. The readouts also show forward, reverse, or brake. Hover over the graph to read a past sample. A connection loss produces a gap in the graph.

The **Thrust command** slider sets requested PWM from 0–100% for each motor. Both channels can reach 100% simultaneously. The **Combined estimated budget** slider defaults to 60 A in the model, representing a 30 A full-duty assumption per motor. You can lower it to scale both commands together. The dashboard also shows estimated amps for each side and their total.

## Full output on both motors

The default settings allow PWM 255 on each motor independently. To make the full-output configuration explicit, start with your actual COM port and Wi-Fi IP in the command below.

```sh
python server.py --serial COM5 --bind 192.168.43.21 --max-power 100 --max-total-pwm 200 --budget-amps 60
```

On the website, enter the pilot code, arm the controls, and set the **Thrust command** slider to **100%** to request full duty. The slider starts at 15% each time the page loads.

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

## Amp readouts are estimates

The motor-current model assumes each motor draws 30 A at 100% PWM and scales that assumption with duty.

```text
estimated total amps = 30 × (absolute left PWM + absolute right PWM) / 255
```

This model produces an estimated 30 A per motor, or 60 A combined, at full PWM. The actual current remains unmeasured and varies with motor load, speed, battery voltage, and startup or stall conditions. Cytron rates each MD30C for 30 A continuous at room temperature and 80 A peak for one second. Verify actual motor current against the driver's ratings during hardware testing.

The graph shows PWM duty. Every amp readout is labeled as an estimate. The Arduino ramps speed changes, holds zero for the reversal pause, and forces zero PWM after loss of serial commands.

## Install this update on Windows 11

1. Stop the running Python server with **Ctrl+C** and extract this archive.
2. With propulsion power off, upload the updated `BoatController/BoatController.ino` to the Uno R3. Close the Arduino Serial Monitor afterward.
3. Replace the previous `server.py` and `web` folder with these versions.
4. Restart the server with your COM port, Wi-Fi IP, and the full-output command above.
5. Refresh the pilot page. The thrust slider starts at 15%; raise it to 100% to request full duty.

## Try the controls on one computer

With Python 3 installed, open a terminal in this folder and run the command below. On Windows, use `py` if that is how you launch Python.

```sh
python server.py --simulate
```

Open [http://127.0.0.1:8080](http://127.0.0.1:8080) and enter the **Pilot code** printed in the terminal. Click **Arm controls**. Hold a button, an arrow key, or WASD. The motor readouts show simulated PWM in this mode.

| Control | Port motor (left) | Starboard motor (right) |
| --- | --- | --- |
| Forward | Forward | Forward |
| Reverse | Reverse | Reverse |
| Left | Reverse | Forward |
| Right | Forward | Reverse |
| Forward + left | Brake | Forward |
| Forward + right | Forward | Brake |
| Release all directions | Brake | Brake |

Left and right are from the boat’s perspective facing the bow. Both motors being near the stern edges gives them leverage to turn the hull. If each motor’s thrust line is 2.5 cm inboard, the distance between thrust lines is the stern width at the motors minus 5 cm. The code needs only the left and right channels. The actual turn rate depends on thrust, spacing, and the hull.

**STOP**, **Space**, or **Esc** commands zero PWM and disarms. Changing tabs or losing browser focus also disarms. The server drops the pilot after 350 ms without a valid browser command. The Arduino forces both PWM pins low after 300 ms without a valid serial command. The pilot must arm again after a link loss. On the MD30C, low PWM applies motor braking. The boat can still drift. The readouts report commanded PWM duty and direction. Measuring motor current or speed requires sensors.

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

## Connect propulsion power

With propulsion power disconnected, connect each driver's power input to its protected battery supply branch and each motor's two leads to that driver's motor output pair. Both drivers can share one suitable 12 V battery. Use the terminal labels to distinguish the battery inputs from the motor outputs. The motor current flows through the driver power wiring.

**For your measured 25 A load, follow Cytron's recommendation to solder the power and motor wires directly to the designated underside pads for applications above 20 A.** Add strain relief and insulation and inspect the joints before reconnecting the battery. See section 6.1 of the linked manual.

If both motors draw 25 A at the same time, their combined load is about 50 A. The two motor ratings add up to 60 A. Cytron rates the MD30C at 30 A continuous at room temperature and 80 A peak for one second. Check your motors' startup and stall current against those limits and check driver temperature under sustained load in the installed enclosure.

Use DC-rated circuit protection close to battery positive, protection sized for each driver supply branch, and an accessible physical propulsion cutoff. Size conductors and protection from the equipment manuals, run length, ampacity, and battery fault current. Follow the driver's regenerative braking power-source requirements. Keep the drivers dry. The dashboard's percentage limits PWM duty. Current protection belongs in the hardware.

## Run on the hotspot

1. Save your existing Arduino sketch. With propulsion power off, open `BoatController/BoatController.ino` in the Arduino IDE, select your board and port, and upload. Close the serial monitor so the Python server can open that port.
2. Install the serial library and list the ports on the **onboard computer**.

   ```sh
   python -m pip install -r requirements.txt
   python server.py --list-ports
   ```

3. Join both computers to the private hotspot. Look up the onboard computer’s **Wi-Fi IPv4 address** in Wi-Fi settings, with `ipconfig` on Windows, or with `ip -4 addr` on Linux. Substitute your actual address and USB port in the command below.

   ```sh
   # Windows
   python server.py --serial COM5 --bind 192.168.43.21

   # Linux
   python server.py --serial /dev/ttyACM0 --bind 192.168.43.21
   ```

4. From the **pilot laptop**, open the address printed by the onboard server, such as `http://192.168.43.21:8080`. Enter the printed pilot code. The code changes each time the server starts.

If the page opens on the onboard computer but times out on the pilot laptop, check the onboard firewall’s private-network TCP 8080 rule and whether the hotspot allows clients to reach each other. If the hotspot isolates clients, have the onboard computer host the hotspot or use a private router that permits local traffic. Keep the server on the private hotspot. If the onboard Wi-Fi IP changes, restart with the new address.

If the page loads and shows **Arduino offline**, check the selected port, USB data cable, and uploaded sketch. Give a classic Uno or Nano a few seconds to reboot after the port opens. If the port changes after reconnecting, list the ports again and restart the server.

## Check before launching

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
