#!/usr/bin/env bash
# Give the Jetson its own internet over the open "IU Guest" Wi-Fi when it is in range,
# without changing the boat network. See docs/jetson-wifi.md.
#
#   install-wifi-uplink.sh            create or update the profile, autoconnect on
#   install-wifi-uplink.sh --off      keep the profile but stop autoconnecting
#
# The uplink's routes live only in policy table 200 and apply only to traffic the Jetson
# originates (rule "iif lo"). The script never edits end0, Roboat-EAP, NAT rules or the
# main routing table, and it fails if the main table changes while it runs.
set -euo pipefail

name=IU-Guest-Uplink
ssid="IU Guest"
device=${ROBOAT_UPLINK_DEVICE:-wlP1p1s0}

main_before=$(ip route show table main)
if [[ ${1:-} == --off ]]; then
    sudo nmcli connection modify "$name" connection.autoconnect no
    echo "$name will no longer connect automatically."
    exit 0
fi

if ! nmcli -t -f NAME connection show | grep -qx "$name"; then
    sudo nmcli connection add type wifi ifname "$device" con-name "$name" ssid "$ssid" connection.autoconnect no >/dev/null
    echo "created $name"
fi
# Open network: no security section, no stored credentials.
sudo nmcli connection modify "$name" remove 802-11-wireless-security 2>/dev/null || true
sudo nmcli connection modify "$name" \
    connection.interface-name "$device" 802-11-wireless.ssid "$ssid" \
    ipv4.method auto ipv4.route-table 200 ipv4.routing-rules "priority 32770 iif lo table 200" \
    ipv6.method disabled connection.autoconnect yes

main_after=$(ip route show table main)
if [[ $main_before != "$main_after" ]]; then
    echo "The main routing table changed; leaving autoconnect off." >&2
    sudo nmcli connection modify "$name" connection.autoconnect no
    exit 1
fi
nmcli -f connection.autoconnect,ipv4.route-table,ipv4.routing-rules,ipv6.method connection show "$name"
echo "$name connects automatically whenever \"$ssid\" is in range; the boat network is unchanged."
