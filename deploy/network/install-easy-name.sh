#!/usr/bin/env bash
set -euo pipefail
set -E
export LC_ALL=C

fail() { printf '%s\n' "$*" >&2; exit 1; }

(( EUID == 0 )) || fail 'Run this installer with sudo on the Jetson.'
(( $# <= 1 )) || fail 'Usage: sudo bash deploy/network/install-easy-name.sh [hostname]'
name=${1-roboat}
[[ $name =~ ^[a-z0-9]([a-z0-9-]{0,61}[a-z0-9])?$ ]] || fail 'Use a lowercase DNS label for the hostname.'
alias_name=$name.local
hotspot_ip=10.42.43.1
deploy=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
service=roboat-live.service
nat_service=roboat-https-443.service
unit=/etc/systemd/system/$nat_service
dropin=/etc/systemd/system/$service.d/100-easy-name.conf
tls=/etc/roboat/tls
ca=$tls/roboat-pilot-ca.crt

check_status() {
    python3 -c '
import json
import sys

state = json.load(sys.stdin)
actuator = state["actuator"]
if (state["simulated"] is not True or state["online"] is not True
        or any(state[key] is not False for key in ("mode_transition", "armed", "firmware_armed"))
        or actuator["armed"] is not False or actuator["pending"] is not False
        or state["left"] != 0 or state["right"] != 0):
    raise SystemExit("Expected online Simulation with both controls disarmed and zero motor output.")
'
}

loopback_status() {
    curl --noproxy '*' -fsS --max-time 3 http://127.0.0.1:8080/api/status | check_status
}

loopback_status
systemctl is-active --quiet "$service"
start=$(systemctl show "$service" -p ExecStart --value)
[[ $start =~ [[:space:]]--simulate[[:space:]] ]] || fail "$service must be configured to start in Simulation."
service_user=$(systemctl show "$service" -p User --value)
[[ -n $service_user && $service_user != root ]] || fail "Expected a service user for $service."
service_home=$(getent passwd "$service_user" | cut -d: -f6)
[[ $service_home == /* && $service_home != / ]] || fail "Could not determine the home of $service_user."
app=$(systemctl show "$service" -p WorkingDirectory --value)
help=$(runuser -u "$service_user" -- python3 -B "$app/server.py" --help)
[[ $help == *--host-alias* ]] || fail 'Deploy the Ground Control release with --host-alias support first.'
[[ ! -e $dropin && ! -L $dropin && ! -e $unit && ! -L $unit ]] || fail 'Roll back the previous easy-name setup first.'
[[ -d $tls && ! -L $tls && -s $tls/pilot.pem && -s $ca ]] || fail "Expected the current Pilot TLS files in $tls."

runuser -u "$service_user" -- mkdir -p -- "$service_home/roboat-gcs/backups"
umask 077
backup=$service_home/roboat-gcs/backups/easy-name-$(date -u +%Y%m%dT%H%M%SZ)
mkdir -- "$backup"
hostnamectl status >"$backup/hostnamectl.txt"
hostnamectl --static >"$backup/hostname-static"
hostnamectl --transient >"$backup/hostname-transient"
cp -a -- /etc/hosts "$backup/hosts"
awk -v name="$name" '
    $1 == "127.0.1.1" { if (!found++) print "127.0.1.1\t" name; next }
    { print }
    END { if (!found) print "127.0.1.1\t" name }
' /etc/hosts >"$backup/hosts.updated"

print_rollback() {
    printf 'Rollback from a root shell while Pilot is in disarmed Simulation:\nbackup=%q\n' "$backup"
    cat <<'EOF'
if [ -f /etc/systemd/system/roboat-https-443.service ]; then
    systemctl disable --now roboat-https-443.service
fi
rm -f /etc/systemd/system/roboat-https-443.service /etc/systemd/system/roboat-live.service.d/100-easy-name.conf
if [ -d "$backup/tls" ]; then
    if [ -d /etc/roboat/tls ]; then mv -T /etc/roboat/tls "$backup/tls-replaced"; fi
    mv -T "$backup/tls" /etc/roboat/tls
fi
hostnamectl --static set-hostname "$(cat "$backup/hostname-static")"
hostnamectl --transient set-hostname "$(cat "$backup/hostname-transient")"
cp -a "$backup/hosts" /etc/hosts
systemctl restart avahi-daemon
systemctl daemon-reload
systemctl restart roboat-live.service
EOF
}

loopback_status
trap 'printf "Easy-name setup failed.\n" >&2; print_rollback >&2' ERR
mv -T -- "$tls" "$backup/tls"
hostnamectl --static --transient set-hostname "$name"
cat "$backup/hosts.updated" >/etc/hosts
systemctl restart avahi-daemon
bash "$deploy/make-pilot-tls.sh" "$tls" "$service_user" "$hotspot_ip" "$alias_name"
install -d -m 0755 -- "$(dirname -- "$dropin")"
printf '[Service]\nEnvironment=ROBOAT_HOST_ALIASES=%s\n' "$alias_name" >"$dropin"
chmod 0644 "$dropin"
install -m 0644 -- "$deploy/systemd/$nat_service" "$unit"
systemctl daemon-reload
loopback_status
systemctl restart "$service"
systemctl enable --now "$nat_service"

https=(curl --noproxy '*' -fsS --cacert "$ca" --max-time 3 --retry 6 --retry-delay 1 --retry-connrefused)
"${https[@]}" --resolve "$alias_name:443:$hotspot_ip" "https://$alias_name/api/status" | check_status
"${https[@]}" --resolve "$alias_name:8443:$hotspot_ip" "https://$alias_name:8443/api/status" | check_status
"${https[@]}" --resolve "$alias_name:443:$hotspot_ip" "https://$alias_name/api/gcs/overview" >/dev/null
trap - ERR
printf 'Ground Control is ready at https://%s/ in disarmed Simulation.\n' "$alias_name"
printf 'Phones and laptops must re-trust the new CA from %s.\n' "$ca"
print_rollback
