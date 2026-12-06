# Roboat

Roboat runs a pilot dashboard on the boat's Jetson and uses an Arduino Uno to control two Minn Kota motors, two ApisQueen U92 underwater thrusters, and a two-position servo. In Simulation the dashboard drives the Gazebo + VRX model of the boat instead, and never the motors.

For what is deployed right now and what still needs checking on the boat, see [HANDOFF_STATUS.md](HANDOFF_STATUS.md).

Working away from the boat? [Gazebo](docs/gazebo.md) is the simulator for Gate, Slalom, Go to point and missions. The [offline replay guide](docs/offline-simulation.md) covers recorded runs, simulated ESP32 telemetry and ROS 2 replay.

For GPS and motor telemetry, supervised recordings, and offline comparison reports, see the [Propulsion Lab guide](docs/propulsion-testing.md).

To run the unified local Pilot, Testing, Sensors, Logs, and Settings preview, see [Roboat Ground Control](docs/ground-control.md).

## Open the dashboard

Join the private Roboat Wi-Fi network. At the makerspace it is **EF2-Roboat2.4**. Use `https://roboat.local/` after the easy-name setup, or `https://10.42.43.1:8443/` if the name is unavailable.

| Device | Page | What you can do |
| --- | --- | --- |
| Phone | [Roboat Ground Control](https://roboat.local/) | Opens the read-only Monitor layout with the boat-relative map, bow cameras, and motor telemetry. No pilot password needed. |
| Laptop | [Roboat Ground Control](https://roboat.local/) | Opens Pilot with **Map**, **Cameras**, **Telemetry**, and **Settings**, plus steering and gamepad controls. The Jetson CA must be trusted and commands require the existing pilot password. |

The makerspace Pilot uses HTTPS directly over Wi-Fi and starts in **Simulation**. The [live-pilot HTTPS installer](deploy/install-live-pilot-https.sh) configures the existing `roboat-live.service` without replacing its certificate or password.

## Drive the boat

1. Enter the pilot password, choose **Real time** under **Operating mode**, and click **Arm controls**. Pilot always starts in **Simulation** after a restart.
2. Under **Motors**, pick **All four**, **Minn Kotas only**, or **U92s only**. Motors that aren't selected stay stopped.
3. **Thrust command** sets the ceiling per motor. It starts at 15 %; 100 % is full output. **Minn Kota balance** and **U92 balance** lower the faster side of each pair by up to 30 %. These settings are saved in your browser.
4. **STOP**, **Space**, **Esc**, or Xbox **B** disarms everything. If the link drops for 0.3 s, the Uno stops the Minn Kotas and returns the U92s to neutral.
5. Xbox **X** arms the servo, moves it to the other position, and disarms it again. In Pilot, **Arm servo** enables one **Up** or **Down** move.

## Simulate with Gazebo

In **Simulation** the same controls, Go to point and missions drive the Gazebo vessel through the same mixer, lease and STOP rules. Gazebo's cameras appear in the camera cards, with a third-person **Gazebo view**, and its IMU, pose and GPS feed **Map**, **GPS map** and the autonomy. The connection text reads **Simulation · Gazebo** when a Gazebo host is connected and **Simulation · No simulator connected** otherwise. With no simulator every output is zero, and a lost or restarted Gazebo session disarms Pilot. Real time never drives Gazebo, and Simulation never drives the Uno.

Start Gazebo and its file bridge first ([Gazebo guide](docs/gazebo.md)), then Ground Control. Create a private text file outside the checkout with a test password on one line, substitute its path below and open the [local pilot dashboard](http://127.0.0.1:8080/).

```sh
python server.py --simulate --pilot-password-file PATH            # --gazebo auto (default): local bridge
python server.py --simulate --pilot-password-file PATH --gazebo 192.0.2.7   # remote Gazebo ROS peer
```

`--gazebo off` keeps Simulation with no simulator. `ROBOAT_GAZEBO_HOST` sets the default and `ROBOAT_GAZEBO_OUTPUT` (or `--gazebo-output-dir`) the bridge directory.

## Deploy to the Jetson

Pilot and the recorder run the release that `~/roboat-gcs/current` points to on the Jetson. [`deploy/install-gcs.sh`](deploy/install-gcs.sh) installs a committed release: it refuses while anything is armed or recording, keeps the previous release, checks HTTPS, the password gate, Simulation and zero PWM, and switches back on failure. The agents (Claude or Codex) normally run it; from a laptop on the Roboat Wi-Fi it is:

```sh
rev=$(git rev-parse HEAD)
git archive --format=tar.gz -o roboat-$rev.tgz $rev
scp roboat-$rev.tgz aimmvip@10.42.43.1:
ssh -t aimmvip@10.42.43.1 "tar -xzf roboat-$rev.tgz deploy/install-gcs.sh -O > /tmp/install-gcs.sh && bash /tmp/install-gcs.sh ~/roboat-$rev.tgz $rev"
```

Roll back with `ssh -t aimmvip@10.42.43.1 'bash ~/roboat-gcs/current/deploy/install-gcs.sh --rollback'`. Boat-specific device paths (Uno, ZEDs, GPS, OAK, Tailscale address) live in `/etc/roboat/hardware.env` on the Jetson. Ground Control is also served on the Jetson's Tailscale address, `https://100.107.197.0:8443/`, with the same pilot password; the browser will warn that the certificate doesn't name that address.

If the hotspot is down after a reboot, run `sudo nmcli connection up id Roboat-Pilot` on the Jetson.

### Set up the easy name and trust the CA

After deploying a release with `--host-alias`, the Jetson operator can run `sudo bash ~/roboat-gcs/current/deploy/network/install-easy-name.sh` with Pilot in disarmed Simulation. The installer configures the `roboat.local` alias via `ROBOAT_HOST_ALIASES`, redirects hotspot TCP port 443 to 8443, and issues a new CA. For rollback, restore the backed-up hostname, `/etc/hosts` and TLS directory, and remove the drop-in and port-443 unit. [Jetson setup and rollback](docs/jetson-wifi.md#ground-control-easy-name)

Copy the new public CA over SSH and trust it on each phone or laptop, even if the old Pilot CA was already trusted. On Windows, run these commands in PowerShell and then open `https://roboat.local/` in Edge or Chrome.

```powershell
scp aimmvip@10.42.43.1:/etc/roboat/tls/roboat-pilot-ca.crt "$env:TEMP\roboat-pilot-ca.crt"
certutil -user -addstore Root "$env:TEMP\roboat-pilot-ca.crt"
```

### Use an Xbox controller

In the trusted HTTPS dashboard, select **Use Xbox controller** and press a controller button so the browser detects it.

- Center the left stick and release **RB** and **B** before clicking **Arm controls**. Hold **RB** to drive with the stick and release it to brake. **B** disarms.
- The D-pad changes thrust by five percentage points per tap. On a keyboard, use **+**, **=**, or **−**. Use **Settings** to change bindings while disarmed.
- If you use an SSH tunnel instead of HTTPS, leave this terminal open and visit the [forwarded pilot dashboard](http://127.0.0.1:8081/).

```powershell
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8081:127.0.0.1:8080 aimmvip@10.42.43.1
```

## Hardware and live data

- **Real time** uses the Uno on `/dev/ttyACM0` by default. The Jetson service passes the Uno's `/dev/serial/by-id/` path with `--live-port` (or set `ROBOAT_LIVE_PORT`). Switching modes disarms the controls and clears the active pilot session.
- **Cameras** shows previews from the devices configured with `--camera DEVICE`. **No signal** means the service has no recent frame.
- **Map** uses a calibrated boat-relative detection feed in Real time and Gazebo's perception map in Simulation. Set `--map-observations PATH` or `ROBOAT_MAP_OBSERVATIONS` and follow the [snapshot format](docs/software-plan.md#boat-relative-dashboard-map).
- **Telemetry** shows 60 seconds of PWM duty. Current values are estimates based on PWM. See the [hardware and bench guide](docs/hardware.md) for wiring, servo setup, camera mounting, PWM limits, and launch checks.

## Develop and verify

Use the [development workflow](docs/solo-development.md) for coding and review, including [parallel Codex and Claude Code work](docs/solo-development.md#work-together-from-two-computers).

```sh
python -m unittest discover -s tests -v
```

For firmware changes, install the Arduino AVR core and the Servo library, then compile with `arduino-cli compile --fqbn arduino:avr:uno BoatController`.

See the [Roboat 2027 software plan](docs/software-plan.md) for architecture, milestones, simulation replay, and scoring.
