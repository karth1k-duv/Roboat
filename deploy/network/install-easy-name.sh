#!/usr/bin/env bash
set -euo pipefail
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
app=$(systemctl show "$service" -p WorkingDirectory --value)
help=$(runuser -u "$service_user" -- python3 -B "$app/server.py" --help)
[[ $help == *--host-alias* ]] || fail 'Deploy the Ground Control release with --host-alias support first.'
[[ ! -e $dropin && ! -L $dropin && ! -e $unit && ! -L $unit ]] || fail 'Roll back the previous easy-name setup first.'
[[ -d $tls && ! -L $tls && -s $tls/pilot.pem && -s $ca ]] || fail "Expected the current Pilot TLS files in $tls."
avahi_conf=/etc/avahi/avahi-daemon.conf
# Publish roboat.local only on the hotspot, so clients never get the uplink, Tailscale or Docker address.
hotspot_iface=$(ip -o -4 addr show | awk -v ip="$hotspot_ip" '{split($4, a, "/"); if (a[1] == ip) print $2}')
[[ $hotspot_iface =~ ^[A-Za-z0-9_.-]+$ ]] || fail "Could not find the interface that holds $hotspot_ip."
[[ -f $avahi_conf ]] || fail "Expected $avahi_conf."

umask 077
# Keep both TLS directories on the same filesystem for renames in either direction.
backup=$(mktemp -d "${tls%/*}/easy-name-$(date -u +%Y%m%dT%H%M%SZ).XXXXXX")
hostnamectl status >"$backup/hostnamectl.txt"
hostnamectl --static >"$backup/hostname-static"
hostnamectl --transient >"$backup/hostname-transient"
cp -a -- /etc/hosts "$backup/hosts"
cp -a -- "$avahi_conf" "$backup/avahi-daemon.conf"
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
cp -a "$backup/avahi-daemon.conf" /etc/avahi/avahi-daemon.conf
systemctl daemon-reload
systemctl restart avahi-daemon
systemctl restart roboat-live.service
EOF
}

restore_step() {
    local description=$1
    shift
    if "$@"; then
        printf '%s\n' "$description" >&2
    else
        printf 'Rollback step failed: %s\n' "$description" >&2
        rollback_failed=1
    fi
}

restore_tls() {
    if [[ -d $tls ]]; then
        mv -T -- "$tls" "$backup/tls-replaced" || return
    fi
    mv -T -- "$backup/tls" "$tls"
}

rollback() {
    local status=$? rollback_failed=0
    trap - ERR
    set +e
    printf 'Easy-name setup failed. Restoring settings from %s.\n' "$backup" >&2
    if [[ -e $unit ]]; then
        restore_step 'Disabled and stopped the port-443 service.' systemctl disable --now "$nat_service"
    fi
    restore_step 'Removed the port-443 unit and easy-name drop-in.' rm -f -- "$unit" "$dropin"
    if [[ -d $backup/tls ]]; then
        restore_step 'Restored the Pilot TLS directory.' restore_tls
    fi
    restore_step 'Restored the static hostname.' hostnamectl --static set-hostname "$(cat "$backup/hostname-static")"
    restore_step 'Restored the transient hostname.' hostnamectl --transient set-hostname "$(cat "$backup/hostname-transient")"
    restore_step 'Restored /etc/hosts.' cp -a -- "$backup/hosts" /etc/hosts
    restore_step 'Restored the Avahi configuration.' cp -a -- "$backup/avahi-daemon.conf" "$avahi_conf"
    restore_step 'Reloaded systemd units.' systemctl daemon-reload
    restore_step 'Restarted Avahi.' systemctl restart avahi-daemon
    restore_step 'Restarted Pilot.' systemctl restart "$service"
    if (( rollback_failed )); then
        print_rollback >&2
    fi
    exit "$status"
}

staged_tls=$backup/tls.new
bash "$deploy/make-pilot-tls.sh" "$staged_tls" "$service_user" "$hotspot_ip" "$alias_name"
openssl verify -CAfile "$staged_tls/roboat-pilot-ca.crt" -verify_ip "$hotspot_ip" \
    -purpose sslserver "$staged_tls/pilot.pem"
openssl verify -CAfile "$staged_tls/roboat-pilot-ca.crt" -verify_hostname "$alias_name" \
    -purpose sslserver "$staged_tls/pilot.pem"
loopback_status
# Let pipefail report failed checks to this trap once, in the installer process.
trap rollback ERR
mv -T -- "$tls" "$backup/tls"
mv -T -- "$staged_tls" "$tls"
hostnamectl --static --transient set-hostname "$name"
cat "$backup/hosts.updated" >/etc/hosts
sed -i -E "s/^#?allow-interfaces=.*/allow-interfaces=$hotspot_iface/" "$avahi_conf"
grep -qx "allow-interfaces=$hotspot_iface" "$avahi_conf"
systemctl restart avahi-daemon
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
