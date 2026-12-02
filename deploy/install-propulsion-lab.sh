#!/usr/bin/env bash
set -euo pipefail
umask 077

stage=${1:?Expected the extracted propulsion bundle}
revision=${2:?Expected the 40-character Git revision}
receiver=${3:?Expected the u-blox USB device under /dev/serial/by-id}
service=roboat-propulsion-lab.service
unit=/etc/systemd/system/$service
account=$(id -un)
base="$HOME/roboat-propulsion"

[[ $revision =~ ^[a-f0-9]{40}$ ]]
[[ $account =~ ^[a-z_][a-z0-9_-]*$ && $base =~ ^/[a-zA-Z0-9/._-]+$ ]]
[[ $receiver =~ ^/dev/serial/by-id/usb-[a-zA-Z0-9_.-]+$ && -c $receiver ]]
udevadm info --query=property --name="$receiver" | grep -qx 'ID_VENDOR_ID=1546'
getent group dialout >/dev/null
python3 -c 'import serial'

mkdir -p "$base/releases" "$base/runs"
release=$(mktemp -d "$base/releases/${revision:0:12}.XXXXXXXX")
cp -R "$stage/roboat" "$stage/web" "$stage/config" "$release/"
(cd "$release" && python3 -B -m roboat.propulsion.lab --help >/dev/null)
sudo -v

backup="$release/previous.service"
if sudo test -f "$unit"; then
    sudo cat "$unit" > "$backup"
fi
if systemctl is-active --quiet "$service"; then
    curl -fsS --max-time 3 http://127.0.0.1:8084/api/status | python3 -c \
        'import json, sys; sys.exit("Stop the current propulsion recording before updating.") if json.load(sys.stdin)["active"] else None'
fi

cat > "$release/$service" <<EOF
[Unit]
Description=Roboat passive propulsion experiment recorder
After=network.target

[Service]
Type=simple
User=$account
SupplementaryGroups=dialout
WorkingDirectory=$release
ExecStart=/usr/bin/python3 -B -m roboat.propulsion.lab --runs $base/runs --gps-port $receiver --revision $revision
Restart=on-failure
RestartSec=2
UMask=0077
NoNewPrivileges=yes
PrivateTmp=yes

[Install]
WantedBy=multi-user.target
EOF

rollback() {
    status=$?
    trap - ERR
    set +e
    if [[ -f "$backup" ]]; then
        sudo install -m 0644 "$backup" "$unit"
        sudo systemctl daemon-reload
        sudo systemctl restart "$service"
    else
        sudo systemctl disable --now "$service"
        sudo rm -f -- "$unit"
        sudo systemctl daemon-reload
    fi
    exit "$status"
}
trap rollback ERR
sudo install -m 0644 "$release/$service" "$unit"
sudo systemctl daemon-reload
sudo systemctl restart "$service"
curl -fsS --max-time 2 --retry 8 --retry-delay 1 --retry-connrefused \
    http://127.0.0.1:8084/api/status >/dev/null
sudo systemctl enable "$service"
systemctl is-active "$service"
systemctl is-enabled "$service"
trap - ERR
printf 'Propulsion Lab loopback port 8084; archives in %s/runs\n' "$base"
