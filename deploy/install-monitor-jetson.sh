#!/usr/bin/env bash
set -euo pipefail

stage=${1:?Expected monitor bundle directory}
pilot_home=/home/aimmvip/Roboat
module="$pilot_home/roboat/telemetry/lan_monitor.py"
unit=/etc/systemd/system/roboat-monitor.service
url=http://10.42.43.1:8082

test -f "$stage/lan_monitor.py"
test -f "$stage/roboat-monitor.service"
test -d "$pilot_home"
curl -fsS --max-time 3 http://127.0.0.1:8080/api/status >/dev/null
sudo -v
test ! -e "$module" || { echo "Monitor module already exists at $module" >&2; exit 1; }
sudo test ! -e "$unit" || { echo "Monitor unit already exists at $unit" >&2; exit 1; }

rollback() {
    status=$?
    trap - ERR
    set +e
    sudo systemctl disable --now roboat-monitor.service
    sudo rm -f -- "$unit"
    rm -f -- "$module"
    sudo systemctl daemon-reload
    exit "$status"
}
trap rollback ERR
install -D -m 0644 "$stage/lan_monitor.py" "$module"
sudo install -m 0644 "$stage/roboat-monitor.service" "$unit"
sudo systemctl daemon-reload
sudo systemctl enable --now roboat-monitor.service
curl -fsS --max-time 3 --retry 5 --retry-delay 1 --retry-connrefused "$url/api/status" >/dev/null
systemctl is-enabled roboat-monitor.service
systemctl is-active roboat-monitor.service
trap - ERR
printf 'Read-only monitor: %s/\n' "$url"
