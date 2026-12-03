# Roboat

Roboat runs a pilot dashboard on the boat's Jetson and uses an Arduino Uno to control two motors and a two-position servo. The dashboard also runs a two-buoy practice gate in Simulation.

Working away from the boat? Start with the [offline simulation guide](docs/offline-simulation.md) for Gate and Slalom replay, simulated ESP32 telemetry, and ROS 2 topics.

For GPS and motor telemetry, supervised recordings, and offline comparison reports, see the [Propulsion Lab guide](docs/propulsion-testing.md).

To run the unified local Pilot, Testing, Sensors, Logs, and Settings preview, see [Roboat Ground Control](docs/ground-control.md).

## Open the dashboard

Join the private Roboat Wi-Fi network. At the makerspace it is **EF2-Roboat2.4**.

| Device | Page | What you can do |
| --- | --- | --- |
| Phone | [Roboat Ground Control](https://10.42.43.1:8443/) | Opens the read-only Monitor layout: boat-relative map, bow cameras, and motor telemetry. No pilot password needed. |
| Laptop | [Roboat Ground Control](https://10.42.43.1:8443/) | Opens Pilot with **Map**, **Cameras**, **Telemetry**, and **Settings**, plus steering and gamepad controls. The Jetson certificate must be trusted and commands require the existing pilot password. |

The makerspace Pilot uses HTTPS directly over Wi-Fi and starts in **Simulation**. The [live-pilot HTTPS installer](deploy/install-live-pilot-https.sh) configures the existing `roboat-live.service` without replacing its certificate or password.

## Practice a gate

1. In the pilot dashboard, enter the pilot password and select **Simulation** under **Operating mode**.
2. Open **Map** and click **Run gate**. The green and red buoys appear on the boat-relative map and on any connected phone monitor.
3. Watch for **Gate cleared**. The simulated boat stops once the full hull passes the buoy line. **STOP**, **Space**, or **Esc** cancels the run.

To run the simulator on one computer, create a private text file outside the checkout with a test password on one line. Substitute its path below and open the [local pilot dashboard](http://127.0.0.1:8080/).

```sh
python server.py --simulate --pilot-password-file PATH
```

## Deploy to the Jetson

Connect the Windows laptop to **Roboat-Pilot**. From the Roboat checkout in PowerShell, run the deployment script.

```powershell
.\deploy\jetson.cmd
```

Enter any SSH or sudo password in the terminal. At the installer’s **Pilot password** prompt, press Enter to keep the installed password. Set a password on the first install. The installer backs up the current application, restarts the service, checks the dashboard over HTTPS, and enables the service at boot.

After deployment, run these checks on the Jetson. Expect `active` and `enabled`.

```sh
systemctl is-active roboat-sim.service
systemctl is-enabled roboat-sim.service
```

If the hotspot is down after a reboot, run `sudo nmcli connection up id Roboat-Pilot` on the Jetson.

### Use an Xbox controller

On Windows, trust the public certificate copied by the installer. Then open the HTTPS pilot dashboard in Edge or Chrome, select **Use Xbox controller**, and press a controller button so the browser detects it.

```powershell
certutil -user -addstore Root "$env:TEMP\roboat-pilot-ca.crt"
```

- Center the left stick and release **RB** and **B** before clicking **Arm controls**. Hold **RB** to drive with the stick and release it to brake. **B** disarms.
- The D-pad changes thrust by five percentage points per tap. On a keyboard, use **+**, **=**, or **−**. Use **Settings** to change bindings while disarmed.
- If you use an SSH tunnel instead of HTTPS, leave this terminal open and visit the [forwarded pilot dashboard](http://127.0.0.1:8081/).

```powershell
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8081:127.0.0.1:8080 aimmvip@10.42.43.1
```

## Hardware and live data

- **Real time** uses the Uno on `/dev/ttyACM0` by default on the Jetson. Override it with `--live-port` or `ROBOAT_LIVE_PORT`. Switching modes disarms the controls and clears the active pilot session.
- **Cameras** shows previews from the devices configured with `--camera DEVICE`. **No signal** means the service has no recent frame.
- **Map** uses a calibrated boat-relative detection feed in Real time. Set `--map-observations PATH` or `ROBOAT_MAP_OBSERVATIONS` and follow the [snapshot format](docs/software-plan.md#boat-relative-dashboard-map).
- **Telemetry** shows 60 seconds of PWM duty. Current values are estimates based on PWM. See the [hardware and bench guide](docs/hardware.md) for wiring, servo setup, camera mounting, PWM limits, and launch checks.

## Develop and verify

Use the [development workflow](docs/solo-development.md) for coding and review, including [parallel Codex and Claude Code work](docs/solo-development.md#work-together-from-two-computers).

```sh
python -m unittest discover -s tests -v
```

For firmware changes, install the Arduino AVR core and the Servo library, then compile with `arduino-cli compile --fqbn arduino:avr:uno BoatController`.

See the [Roboat 2027 software plan](docs/software-plan.md) for architecture, milestones, simulation replay, and scoring.
