#!/usr/bin/env bash
set -euo pipefail

stage=${1:?Expected extracted pilot bundle}
service=roboat-sim.service
override=/etc/systemd/system/$service.d/roboat-restart.conf
unit=/etc/systemd/system/$service
password_file=/etc/roboat/pilot-password
tls_directory=/etc/roboat/tls
hotspot_ip=10.42.43.1
files=(
    server.py actuator.py camera_preview.py
    roboat/core/records.py roboat/core/map_snapshot.py roboat/core/drive_math.py
    roboat/core/gcs_gateway.py roboat/core/mounts.py roboat/core/tile_cache.py roboat/core/sensor_settings.py
    roboat/core/tuning.py roboat/perception/detector.py roboat/perception/types.py
    roboat/autonomy/goto.py roboat/autonomy/navigation.py roboat/autonomy/compass.py
    roboat/autonomy/pilot_mission.py roboat/autonomy/allocation.py roboat/localization/local_state.py
    roboat/localization/course_memory.py roboat/localization/ekf.py roboat/localization/matrix.py roboat/localization/pose.py
    roboat/localization/gyro_calibration.py
    roboat/missions/mission_config.py roboat/missions/behaviors.py roboat/missions/runner.py roboat/missions/tuning.py
    roboat/sensors/oak_preview.py roboat/sensors/oak_imu.py roboat/sensors/zed_hid_imu.py
    roboat/simulation/gazebo_vessel.py roboat/simulation/gazebo_bridge.py roboat/telemetry/gcs_sources.py
    roboat/perception/__init__.py roboat/perception/frames.py roboat/ros/__init__.py roboat/ros/pilot_bridge.py
    config/sensor-mounts.json
    config/autonomy-course.json config/autonomy-speed.json config/roboat-hull-reported.json
    config/buoy-colors.json config/tuning/perception.schema.json config/tuning/ekf.schema.json
    config/ekf.json config/thrust-speed.json config/guidance.json
    config/tuning/autonomy.schema.json config/tuning/guidance.schema.json
    web/index.html web/app.js web/bindings.js web/dashboard.js web/style.css
    web/gcs-shell.js web/gcs-client.js web/gcs-testing.js web/gcs-sensors.js web/gcs-mounts.js web/gcs-compass.js web/gcs-automation.js
    web/gcs-sensor-settings.js web/gcs-tuning.js
    web/gcs-shell.css web/gcs-testing.css web/gcs-sensors.css web/gcs-mounts.css web/gcs-automation.css
    web/fonts/InterVariable.woff2 web/fonts/Inter-OFL.txt

)
existing_unit=$(systemctl show "$service" --property=FragmentPath --value)
if [[ -n "$existing_unit" ]]; then
    app=$(systemctl show "$service" --property=WorkingDirectory --value)
    service_user=$(systemctl show "$service" --property=User --value)
    service_user=${service_user:-root}
    if [[ "$app" != /* || "$app" == / || ! -f "$app/server.py" ]]; then
        echo "Could not identify the current pilot checkout from $service." >&2
        exit 1
    fi
else
    app="$HOME/roboat-pilot"
    service_user=$(id -un)
fi

for file in "${files[@]}"; do
    test -f "$stage/$file"
done
python3 -IB - "$stage" <<'PY'
from pathlib import Path
import runpy
import sys

stage = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(stage))
runpy.run_path(str(stage / "server.py"), run_name="roboat_install_preflight")
PY
sudo -v
read -rsp 'Pilot password (leave blank to keep the installed password): ' pilot_password
printf '\n'
if [[ -n "$pilot_password" ]]; then
    export LC_ALL=C
    if [[ ! "$pilot_password" =~ ^[!-~]{1,128}$ ]]; then
        echo "Use 1–128 printable ASCII characters without spaces." >&2
        exit 1
    fi
elif ! sudo test -s "$password_file"; then
    echo "Enter a pilot password for the first installation." >&2
    exit 1
fi

backup=$(mktemp -d "$HOME/roboat-pilot-backup.XXXXXX")
for file in "${files[@]}"; do
    if [[ -f "$app/$file" ]]; then
        install -D -m 0644 "$app/$file" "$backup/$file"
    fi
done
if sudo test -f "$override"; then
    sudo cp "$override" "$backup/restart.conf"
fi
if sudo test -f "$password_file"; then
    sudo cp -p "$password_file" "$backup/pilot-password"
fi

rollback() {
    status=$?
    trap - ERR
    set +e
    echo "Deployment failed. Restoring the previous pilot files from $backup." >&2
    for file in "${files[@]}"; do
        if [[ -f "$backup/$file" ]]; then
            install -D -m 0644 "$backup/$file" "$app/$file"
        else
            rm -f -- "$app/$file"
        fi
    done
    if [[ -f "$backup/restart.conf" ]]; then
        sudo install -m 0644 "$backup/restart.conf" "$override"
    else
        sudo rm -f -- "$override"
    fi
    if sudo test -f "$backup/pilot-password"; then
        sudo cp -p "$backup/pilot-password" "$password_file"
    else
        sudo rm -f -- "$password_file"
    fi
    if [[ -z "$existing_unit" ]]; then
        sudo systemctl disable --now "$service"
        sudo rm -f -- "$unit"
    fi
    sudo systemctl daemon-reload
    if [[ -n "$existing_unit" ]]; then
        sudo systemctl restart "$service"
    fi
    exit "$status"
}
trap rollback ERR

sudo bash "$stage/deploy/make-pilot-tls.sh" "$tls_directory" "$service_user" "$hotspot_ip"

if [[ -n "$pilot_password" ]]; then
    sudo install -d -m 0755 "$(dirname "$password_file")"
    sudo install -m 0600 -o "$service_user" /dev/null "$password_file"
    printf '%s\n' "$pilot_password" | sudo tee "$password_file" >/dev/null
fi
unset pilot_password

for file in "${files[@]}"; do
    install -D -m 0644 "$stage/$file" "$app/$file"
done

if [[ -z "$existing_unit" ]]; then
    sudo tee "$unit" >/dev/null <<EOF
[Unit]
Description=Roboat pilot service

[Service]
User=$(id -un)
WorkingDirectory=$app
ExecStart=/usr/bin/python3 -B $app/server.py --simulate --bind 127.0.0.1 --port 8080

[Install]
WantedBy=multi-user.target
EOF
fi
sudo install -d "$(dirname "$override")"
printf '[Service]\nRestart=always\nRestartSec=2\nEnvironment=ROBOAT_PILOT_PASSWORD_FILE=%s\nEnvironment=ROBOAT_HOTSPOT_BIND=%s\nEnvironment=ROBOAT_HOTSPOT_TLS_PEM=%s\n' \
    "$password_file" "$hotspot_ip" "$tls_directory/pilot.pem" | sudo tee "$override" >/dev/null
sudo systemctl daemon-reload
sudo systemctl restart "$service"
sudo -u "$service_user" python3 - "$password_file" "$hotspot_ip" "$tls_directory/roboat-pilot-ca.crt" <<'PY'
import json
from pathlib import Path
import sys
import ssl
import time
from urllib.request import Request, urlopen

password = Path(sys.argv[1]).read_text(encoding="ascii").rstrip("\r\n")
address = f"http://{sys.argv[2]}:8080"
secure_address = f"https://{sys.argv[2]}:8443"
tls = ssl.create_default_context(cafile=sys.argv[3])
for attempt in range(20):
    try:
        with urlopen("http://127.0.0.1:8080/api/status", timeout=1) as response:
            status = json.load(response)
        with urlopen(address + "/", timeout=1) as response:
            page = response.read()
        if status.get("simulated") is True and status.get("online") is True and b'id="link-mode"' in page:
            request = Request(secure_address + "/api/mode", data=b'{"mode":"simulation"}',
                              headers={"Content-Type": "application/json", "X-Pilot-Password": password,
                                       "Origin": secure_address})
            with urlopen(request, timeout=1, context=tls) as response:
                if json.load(response).get("simulated") is True:
                    break
    except OSError:
        pass
    time.sleep(0.25)
else:
    raise SystemExit("Could not verify the hotspot page and pilot password over HTTPS in Simulation.")
PY
sudo systemctl add-wants multi-user.target "$service"
systemctl is-enabled "$service"
systemctl is-active "$service"
trap - ERR
printf 'Pilot page verified at https://%s:8443/. Previous files: %s\n' "$hotspot_ip" "$backup"
