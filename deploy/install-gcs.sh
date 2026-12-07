#!/usr/bin/env bash
# Install one Ground Control release on the Jetson, or roll back to the previous one.
#
#   install-gcs.sh RELEASE.tgz COMMIT   install a `git archive` of COMMIT
#   install-gcs.sh --rollback           switch back to the previous release
#
# Pilot, the recorder, OAK, the ZED IMU publisher, and perception run from ~/roboat-gcs/current (a symlink into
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
enabled_services=(roboat-live roboat-propulsion-lab roboat-oak-preview roboat-zed-imu roboat-perception roboat-max-clocks
                  roboat-sim)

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
    local target=$1 service failed=0
    ln -sfn "$target" "$base/current" || return 1
    printf 'ROBOAT_RELEASE=%s\n' "$(basename "$target")" | sudo tee /etc/roboat/release.env >/dev/null || return 1
    sudo systemctl daemon-reload || return 1
    for service in roboat-propulsion-lab roboat-live roboat-oak-preview; do
        if [[ -f "$units/$service.service" ]]; then
            service_action restart "$service" || failed=1
        fi
    done
    if [[ -f "$units/roboat-zed-imu.service" ]]; then
        if [[ -f "$target/roboat/sensors/zed_hid_imu.py" ]]; then
            service_action restart roboat-zed-imu || failed=1
        else
            service_action stop roboat-zed-imu || failed=1
        fi
    fi
    # Perception reads the frames roboat-live exports, so it restarts after Pilot.
    if [[ -f "$units/roboat-perception.service" ]]; then
        if [[ -f "$target/roboat/perception/live.py" ]]; then
            service_action restart roboat-perception || failed=1
        else
            service_action stop roboat-perception || failed=1
        fi
    fi
    # The split-simulation client is started by hand only; it follows the release while it runs.
    if systemctl is-active --quiet roboat-gazebo-client 2>/dev/null; then
        service_action restart roboat-gazebo-client || failed=1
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

activation_failed() {
    local target=$1 restore=$2
    say "Activation failed for $(basename "$target")." >&2
    if restore_units "$backup"; then
        if [[ -n $restore && -d $restore ]]; then
            say "Switching back to $(basename "$restore")." >&2
            if switch_to "$restore" && verify; then
                fail "Restored $(basename "$restore"). Check the journal for the failed release."
            fi
            say "Could not verify the restored release $(basename "$restore")." >&2
        else
            service_action daemon-reload || true
        fi
    fi
    fail "Pilot did not pass its checks. Backups are in $backup."
}

managed_paths() {
    local path
    for path in roboat-live.service roboat-live.service.d/40-pilot-password.conf roboat-live.service.d/60-gazebo.conf \
                roboat-live.service.d/65-ros.conf roboat-live.service.d/99-gcs-current.conf roboat-gazebo-client.service \
                roboat-propulsion-lab.service roboat-propulsion-lab.service.d/99-gcs-current.conf \
                roboat-oak-preview.service roboat-oak-preview.service.d/50-rotate-180.conf roboat-zed-imu.service \
                roboat-perception.service \
                tailscaled.service.d/50-roboat-uplink-table200.conf roboat-max-clocks.service; do
        printf '%s\n' "$path"
    done
}

legacy_paths() {
    local root=$1 file
    for file in "$root"/roboat-live.service.d/9[0-8]-*.conf "$root"/roboat-propulsion-lab.service.d/9[0-8]-*.conf; do
        if [[ -f $file || -L $file ]]; then
            printf '%s\n' "${file#"$root"/}"
        fi
    done
}

snapshot_paths() {
    local snapshot=$1 part
    for part in saved absent; do
        (cd "$snapshot/$part" && find . \( -type f -o -type l \) -print | sed 's|^\./||') || return 1
    done
}

snapshot_units() {
    local restoring=${1:-} path file service paths
    mkdir -p "$backup/saved" "$backup/absent" "$backup/enabled" || return 1
    paths=$({ managed_paths; legacy_paths "$units"; if [[ -n $restoring ]]; then snapshot_paths "$restoring"; fi; } |
        sort -u) || return 1
    while IFS= read -r path; do
        file="$units/$path"
        if sudo test -e "$file" || sudo test -L "$file"; then
            sudo mkdir -p "$backup/saved/$(dirname "$path")" || return 1
            sudo cp -a -- "$file" "$backup/saved/$path" || return 1
        else
            mkdir -p "$backup/absent/$(dirname "$path")" || return 1
            touch "$backup/absent/$path" || return 1
        fi
    done <<<"$paths"
    for service in "${enabled_services[@]}"; do
        if systemctl is-enabled --quiet "$service" 2>/dev/null; then
            touch "$backup/enabled/$service" || return 1
        fi
    done
}

restore_units() {
    local snapshot=$1 path file service paths
    paths=$(snapshot_paths "$snapshot") || return 1
    # Stop newly installed services while systemd still has their unit files.
    while IFS= read -r path; do
        if [[ $path == *.service && -f "$snapshot/absent/$path" && ( -f "$units/$path" || -L "$units/$path" ) ]]; then
            service_action stop "$path" || return 1
        fi
    done <<<"$paths"
    for service in "${enabled_services[@]}"; do
        if [[ ! -f "$snapshot/enabled/$service" ]] && systemctl is-enabled --quiet "$service" 2>/dev/null; then
            service_action disable "$service" || return 1
        fi
    done
    while IFS= read -r path; do
        file="$snapshot/saved/$path"
        if [[ -e $file || -L $file ]]; then
            sudo mkdir -p "$units/$(dirname "$path")" || return 1
            sudo cp -a --remove-destination -- "$file" "$units/$path" || return 1
        elif [[ -f "$snapshot/absent/$path" ]]; then
            sudo rm -f -- "$units/$path" || return 1
        fi
    done <<<"$paths"
    for service in "${enabled_services[@]}"; do
        if [[ -f "$snapshot/enabled/$service" ]] && ! systemctl is-enabled --quiet "$service" 2>/dev/null; then
            service_action enable "$service" || return 1
        fi
    done
}

install_units() {
    local target=$1 path file
    while IFS= read -r path; do
        file="$units/$path"
        if ! sudo cmp -s "$target/deploy/systemd/$path" "$file" 2>/dev/null; then
            sudo rm -f -- "$file" || return 1
            sudo install -D -m 0644 "$target/deploy/systemd/$path" "$file" || return 1
            say "updated $file"
        fi
    done < <(managed_paths)
    while IFS= read -r path; do
        sudo rm -f -- "$units/$path" || return 1
    done < <(legacy_paths "$units")
    if systemctl is-enabled --quiet roboat-sim 2>/dev/null; then
        sudo systemctl disable roboat-sim >/dev/null 2>&1 || return 1
        say "disabled the legacy roboat-sim service (roboat-live replaces it)"
    fi
    sudo systemctl enable roboat-live roboat-propulsion-lab roboat-oak-preview roboat-zed-imu roboat-perception \
        roboat-max-clocks >/dev/null 2>&1
}

new_backup() {
    mkdir -p "$base/backups"
    backup=$(mktemp -d "$base/backups/install-$stamp.XXXXXX")
}

sudo -n true 2>/dev/null || sudo -v
pilot_idle || fail "Pilot or the actuator is armed. Press STOP and try again."
recorder_idle || fail "A recording is active. Stop it in Testing and try again."

if [[ ${1:-} == --rollback ]]; then
    previous=$(readlink -f "$base/previous" 2>/dev/null) || fail "No previous release is recorded."
    current=$(readlink -f "$base/current")
    [[ -d $previous ]] || fail "Previous release $previous is missing."
    snapshot=$(readlink -f "$base/previous-units" 2>/dev/null) || fail "No unit backup is recorded."
    [[ -d "$snapshot/saved" && -d "$snapshot/absent" ]] || fail "No unit backup is recorded."
    new_backup
    snapshot_units "$snapshot" || fail "Could not back up the current units."
    if ! restore_units "$snapshot" || ! switch_to "$previous" || ! verify; then
        activation_failed "$previous" "$current"
    fi
    ln -sfn "$current" "$base/previous"
    ln -sfn "$backup" "$base/previous-units"
    say "Rolled back to $(basename "$previous")."
    exit 0
fi

archive=${1:?Expected the release archive from git archive}
commit=${2:?Expected the 40-character commit}
[[ $commit =~ ^[0-9a-f]{40}$ ]] || fail "The commit must be a full 40-character hash."
release="$releases/$commit"

mkdir -p "$releases" "$hardware"
if [[ ! -d $release ]]; then
    staging=$(mktemp -d "$releases/.staging.XXXXXX")
    tar -xzmf "$archive" -C "$staging"
    (cd "$staging" && python3 -B -c 'import server, roboat.propulsion.lab, roboat.sensors.oak_preview, roboat.sensors.zed_hid_imu, roboat.perception.live')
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
new_backup
snapshot_units || fail "Could not back up the current units."
if ! install_units "$release" || ! switch_to "$release" || ! verify; then
    activation_failed "$release" "$current"
fi
if [[ -n $current && -d $current && $current != "$release" ]]; then
    ln -sfn "$current" "$base/previous"
    ln -sfn "$backup" "$base/previous-units"
fi
say "Release ${commit:0:7} is live at $pilot/ in Simulation, disarmed. Previous: $(basename "${current:-none}")."
