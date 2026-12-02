#!/usr/bin/env bash
set -euo pipefail

stage=${1:?Expected pilot HTTPS bundle directory}
service=roboat-live.service
app=/home/aimmvip/Roboat
dropins=/etc/systemd/system/$service.d
bench_override=$dropins/60-bench-start.conf
https_override=$dropins/70-pilot-https.conf
cert=/etc/roboat/tls/pilot.pem
ca=/etc/roboat/tls/roboat-pilot-ca.crt

test "$(systemctl show "$service" -p WorkingDirectory --value)" = "$app"
test "$(systemctl show "$service" -p User --value)" = "$(id -un)"
test -r "$cert"
test -r "$ca"
test -f "$stage/server.py"
test -f "$stage/drive_math.py"
test ! -e "$bench_override"
test ! -e "$https_override"

bench=$(mktemp)
secure=$(mktemp)
trap 'rm -f -- "$bench" "$secure"' EXIT
python3 - "$service" "$bench" "$secure" "$cert" "$stage" "$app" <<'PY'
import importlib.util
import json
from pathlib import Path
import re
import runpy
import subprocess
import sys
from urllib.request import urlopen

service, bench, secure, cert, stage, app = sys.argv[1:]
with urlopen("http://127.0.0.1:8080/api/status", timeout=3) as reply:
    state = json.load(reply)
if (not state["simulated"] or not state["online"] or state["mode_transition"]
        or state["armed"] or state["firmware_armed"] or state["actuator"]["armed"]
        or state["actuator"]["pending"] or state["left"] or state["right"]):
    raise SystemExit("Put the existing pilot in disarmed Simulation before installing HTTPS.")
pid = subprocess.check_output(["systemctl", "show", service, "-p", "MainPID", "--value"], text=True).strip()
argv = (Path("/proc") / pid / "cmdline").read_bytes().decode().rstrip("\0").split("\0")
if (argv[:3] != ["/usr/bin/python3", "-B", "/home/aimmvip/Roboat/server.py"]
        or not all(re.fullmatch(r"[A-Za-z0-9._:/-]+", arg) for arg in argv)
        or "--pilot-password" in argv
        or "--hotspot-bind" in argv or "--hotspot-tls-pem" in argv
        or argv[argv.index("--bind") + 1] != "127.0.0.1"):
    raise SystemExit("Unexpected pilot startup configuration. No changes applied.")
if "--serial" in argv:
    argv[argv.index("--serial")] = "--live-port"
    argv.insert(3, "--simulate")
if "--simulate" not in argv:
    raise SystemExit("Unexpected pilot startup mode. No changes applied.")

# Exercise staged imports and the optional dependencies before replacing files.
sys.path.insert(0, app)
staged_math = Path(stage) / "drive_math.py"
spec = importlib.util.spec_from_file_location("roboat.core.drive_math", staged_math)
drive_math = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = drive_math
spec.loader.exec_module(drive_math)
runpy.run_path(str(Path(stage) / "server.py"), run_name="roboat_install_preflight")
if "--camera" in argv:
    import cv2
if "--live-port" in argv:
    from serial.tools import list_ports

def write_override(path, args):
    Path(path).write_text("[Service]\nExecStart=\nExecStart=" + " ".join(args) + "\n", encoding="utf-8")
write_override(bench, argv)
write_override(secure, argv + ["--hotspot-bind", "10.42.43.1", "--hotspot-tls-pem", cert,
                             "--hotspot-https-only"])
PY

sudo -v
backup=$(mktemp -d "$HOME/roboat-live-https-backup.XXXXXXXX")
cp "$app/server.py" "$backup/server.py"
if [[ -f "$app/roboat/core/drive_math.py" ]]; then
    cp "$app/roboat/core/drive_math.py" "$backup/drive_math.py"
fi

rollback() {
    status=$?
    trap - ERR
    set +e
    echo "HTTPS setup failed. Restoring pilot software and keeping its next start in Simulation." >&2
    sudo rm -f -- "$https_override"
    cp "$backup/server.py" "$app/server.py"
    if [[ -f "$backup/drive_math.py" ]]; then
        cp "$backup/drive_math.py" "$app/roboat/core/drive_math.py"
    else
        rm -f -- "$app/roboat/core/drive_math.py"
    fi
    sudo systemctl daemon-reload
    sudo systemctl restart "$service"
    exit "$status"
}

sudo install -d "$(dirname "$bench_override")"
sudo install -m 0644 "$bench" "$bench_override"
trap rollback ERR
install -D -m 0644 "$stage/drive_math.py" "$app/roboat/core/drive_math.py"
install -m 0644 "$stage/server.py" "$app/server.py"
sudo install -m 0644 "$secure" "$https_override"
sudo systemctl daemon-reload
sudo systemctl restart "$service"
curl -fsS --cacert "$ca" --max-time 3 --retry 6 --retry-delay 1 --retry-connrefused \
    'https://10.42.43.1:8443/api/status' >"$backup/status.json"
python3 - "$backup/status.json" <<'PY'
import json
from pathlib import Path
import sys
state = json.loads(Path(sys.argv[1]).read_text())
if (not state["simulated"] or not state["online"] or state["armed"] or state["firmware_armed"]
        or state["left"] or state["right"] or state["actuator"]["armed"]):
    raise SystemExit("Expected online Simulation with both controls disarmed.")
PY
systemctl is-active "$service"
systemctl is-enabled "$service"
trap - ERR
printf 'HTTPS pilot active and in Simulation. Backup: %s\n' "$backup"
