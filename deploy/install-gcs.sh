#!/usr/bin/env bash
# Install one Ground Control release on the Jetson, or roll back to the previous one.
#
#   install-gcs.sh RELEASE.tgz COMMIT   install a `git archive` of COMMIT
#   install-gcs.sh --rollback           switch back to the previous release
#
# Pilot, the recorder, OAK, and the ZED IMU publisher run from ~/roboat-gcs/current (a symlink into
# ~/roboat-gcs/releases). The script refuses to restart anything while Pilot
# or the actuator is armed or a recording is active, verifies the result over
# HTTPS, and switches back automatically if the checks fail. It never arms,
# drives, or flashes anything.
set -euo pipefail
umask 022

base="$HOME/roboat-gcs"
releases="$base/releases"
hardware="$base/hardware"
units=/etc/systemd/system
ca=/etc/roboat/tls/roboat-pilot-ca.crt
pilot=https://10.42.43.1:8443
stamp=$(date +%Y%m%d%H%M%S)
backup="$base/backups/install-$stamp"

say() { printf '%s\n' "$*"; }
fail() { printf 'install-gcs: %s\n' "$*" >&2; exit 1; }

pilot_idle() {
    # Succeeds when Pilot is down, or up with drive and actuator disarmed.
    local status
    status=$(curl -fsS --max-time 3 --cacert "$ca" "$pilot/api/status" 2>/dev/null) || return 0
    python3 -c 'import json, sys
d = json.loads(sys.argv[1]); a = d.get("actuator") or {}
sys.exit(1 if d.get("armed") or d.get("firmware_armed") or a.get("armed") or a.get("pending") else 0)' "$status"
}

recorder_idle() {
    local status
    status=$(curl -fsS --max-time 3 http://127.0.0.1:8084/api/status 2>/dev/null) || return 0
    python3 -c 'import json, sys; sys.exit(1 if json.loads(sys.argv[1]).get("active") else 0)' "$status"
}

verify() {
    local attempt status
    for attempt in $(seq 1 30); do
        sleep 1
        [[ $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 --cacert "$ca" "$pilot/") == 200 ]] || continue
        [[ $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 --cacert "$ca" "$pilot/api/gcs/health") == 200 ]] || continue
        [[ $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 --cacert "$ca" -H "Origin: $pilot" -H 'Content-Type: application/json' -d '{}' "$pilot/api/arm") == 401 ]] || return 1
        status=$(curl -fsS --max-time 3 --cacert "$ca" "$pilot/api/status") || continue
        python3 -c 'import json, sys
d = json.loads(sys.argv[1])
sys.exit(0 if d.get("simulated") is True and not d.get("armed") and d.get("left") == 0 and d.get("right") == 0 else 1)' "$status" || return 1
        curl -fsS --max-time 3 http://127.0.0.1:8084/api/status >/dev/null || continue
        for camera in 1 2 oak; do
            say "camera $camera: $(curl -s -o /dev/null -w '%{http_code}' --max-time 3 --cacert "$ca" "$pilot/api/camera/$camera.jpg")"
        done
        return 0
    done
    return 1
}

switch_to() {
    # Point current at a release directory and record its commit for the units.
    local target=$1 sensor_unit service failed=0
    # Older releases need their own service arguments when rolling back.
    for sensor_unit in roboat-propulsion-lab.service.d/99-gcs-current.conf \
                       roboat-oak-preview.service.d/50-rotate-180.conf roboat-zed-imu.service; do
        if [[ -f "$target/deploy/systemd/$sensor_unit" ]]; then
            install_file "$target/deploy/systemd/$sensor_unit" "$units/$sensor_unit" || return 1
        fi
    done
    if [[ ! -f "$target/roboat/core/sensor_settings.py" && -f "$target/roboat/sensors/oak_preview.py" ]]; then
        # The earlier OAK unit launched a standalone copy beside the DepthAI venv.
        install_file "$target/roboat/sensors/oak_preview.py" "$hardware/oak_preview.py" || return 1
    fi
    ln -sfn "$target" "$base/current" || return 1
    printf 'ROBOAT_RELEASE=%s\n' "$(basename "$target")" | sudo tee /etc/roboat/release.env >/dev/null || return 1
    sudo systemctl daemon-reload || return 1
    for service in roboat-propulsion-lab roboat-live roboat-oak-preview; do
        service_action restart "$service" || failed=1
    done
    if [[ -f "$units/roboat-zed-imu.service" ]]; then
        if [[ -f "$target/roboat/sensors/zed_hid_imu.py" ]]; then
            service_action restart roboat-zed-imu || failed=1
        else
            service_action stop roboat-zed-imu || failed=1
        fi
    fi
    return "$failed"
}

service_action() {
    if sudo systemctl "$@"; then
        return 0
    fi
    say "systemctl $* failed." >&2
    return 1
}

activate_release() {
    local target=$1 restore=$2
    if switch_to "$target" && verify; then
        return 0
    fi

    say "Activation failed for $(basename "$target")." >&2
    if [[ -n $restore && -d $restore && $restore != "$target" ]]; then
        say "Switching back to $(basename "$restore")." >&2
        if switch_to "$restore" && verify; then
            fail "Restored $(basename "$restore"). Check the journal for the failed release."
        fi
        say "Could not verify the restored release $(basename "$restore")." >&2
    fi
    fail "Pilot did not pass its checks. Backups are in $backup."
}

install_file() {
    # Copy a repository file into place only when it differs; report changes.
    local source=$1 target=$2
    if ! sudo cmp -s "$source" "$target" 2>/dev/null; then
        if sudo test -f "$target" && ! sudo test -f "$backup${target}"; then
            sudo install -D -m 0644 "$target" "$backup${target}" || return 1
        fi
        sudo install -D -m 0644 "$source" "$target" || return 1
        say "updated $target"
    fi
}

migrate_legacy() {
    # The hand-made release drop-ins (90-97) set ExecStart too; archive them once.
    local file moved=0
    for file in "$units"/roboat-live.service.d/9[0-8]-*.conf "$units"/roboat-propulsion-lab.service.d/9[0-8]-*.conf; do
        [[ -f $file ]] || continue
        sudo install -D -m 0644 "$file" "$backup${file}"
        sudo rm -f "$file"
        moved=1
    done
    [[ $moved == 0 ]] || say "archived the earlier release drop-ins in $backup"
    if systemctl is-enabled --quiet roboat-sim 2>/dev/null; then
        sudo systemctl disable roboat-sim >/dev/null 2>&1
        say "disabled the legacy roboat-sim service (roboat-live replaces it)"
    fi
}

sudo -n true 2>/dev/null || sudo -v
pilot_idle || fail "Pilot or the actuator is armed. Press STOP and try again."
recorder_idle || fail "A recording is active. Stop it in Testing and try again."

if [[ ${1:-} == --rollback ]]; then
    previous=$(readlink -f "$base/previous" 2>/dev/null) || fail "No previous release is recorded."
    current=$(readlink -f "$base/current")
    [[ -d $previous ]] || fail "Previous release $previous is missing."
    activate_release "$previous" "$current"
    ln -sfn "$current" "$base/previous"
    say "Rolled back to $(basename "$previous")."
    exit 0
fi

archive=${1:?Expected the release archive from git archive}
commit=${2:?Expected the 40-character commit}
[[ $commit =~ ^[0-9a-f]{40}$ ]] || fail "The commit must be a full 40-character hash."
release="$releases/$commit"

mkdir -p "$releases" "$hardware" "$backup"
if [[ ! -d $release ]]; then
    staging=$(mktemp -d "$releases/.staging.XXXXXX")
    tar -xzmf "$archive" -C "$staging"
    (cd "$staging" && python3 -B -c 'import server, roboat.propulsion.lab, roboat.sensors.oak_preview, roboat.sensors.zed_hid_imu')
    mv "$staging" "$release"
fi

current=$(readlink -f "$base/current" 2>/dev/null || true)
if [[ -z $current ]]; then
    # First run: take the release the old drop-ins pointed at as "previous".
    current=$(systemctl show roboat-live -p WorkingDirectory --value)
fi

sudo install -d -m 0755 /etc/roboat
if ! sudo test -f /etc/roboat/hardware.env; then
    sudo install -m 0644 "$release/deploy/systemd/roboat-hardware.env" /etc/roboat/hardware.env
    say "installed /etc/roboat/hardware.env"
fi
for path in roboat-live.service roboat-live.service.d/40-pilot-password.conf roboat-live.service.d/99-gcs-current.conf \
            roboat-propulsion-lab.service roboat-propulsion-lab.service.d/99-gcs-current.conf \
            roboat-oak-preview.service roboat-oak-preview.service.d/50-rotate-180.conf roboat-zed-imu.service \
            tailscaled.service.d/50-roboat-uplink-table200.conf roboat-max-clocks.service; do
    install_file "$release/deploy/systemd/$path" "$units/$path"
done
migrate_legacy
sudo systemctl daemon-reload
sudo systemctl enable roboat-live roboat-propulsion-lab roboat-oak-preview roboat-zed-imu roboat-max-clocks >/dev/null 2>&1

[[ -n $current && -d $current && $current != "$release" ]] && ln -sfn "$current" "$base/previous"
activate_release "$release" "$current"
say "Release ${commit:0:7} is live at $pilot/ in Simulation, disarmed. Previous: $(basename "${current:-none}")."
