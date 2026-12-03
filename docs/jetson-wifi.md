# Jetson Wi-Fi uplink

The Jetson uses the open `IU Guest` network for its own internet access through the Realtek RTL8822CE on `wlP1p1s0`. The wired `Roboat-EAP` profile on `end0` (10.42.43.1/24, shared/NAT for the boat subnet) is unchanged and still carries SSH, Pilot, and the boat network.

## Profile

NetworkManager profile `IU-Guest-Uplink` (UUID `dabc6038-71dd-4763-830b-ced4c8bf82ac`):

| Setting | Value | Why |
| --- | --- | --- |
| `802-11-wireless.ssid` | `IU Guest` | Open network, no security section and no stored credentials |
| `connection.autoconnect` | `no` | Bring it up on purpose. It does not return after a reboot. |
| `ipv4.method` | `auto` | DHCP |
| `ipv4.route-table` | `200` | The DHCP default route and subnet route go to table 200, not `main` |
| `ipv4.routing-rules` | `priority 32770 iif lo table 200` | Only traffic the Jetson originates uses table 200, after `main` (32766) and `default` (32767) |
| `ipv6.method` | `disabled` | Keeps any IPv6 default route out of `main` |

The `main` table still has only the direct `10.42.43.0/24` route on `end0` and the Docker bridge route. Boat-subnet clients and Docker containers have no default route, so forwarded traffic is not sent through campus Wi-Fi. The existing `nm-shared-end0` MASQUERADE rule was not changed. Loose reverse-path filtering (`rp_filter=2`) accepts the replies because the lookup uses `iif lo`. No firewall rules or services were added.

Commands used (on the Jetson):

```sh
sudo nmcli con add type wifi ifname wlP1p1s0 con-name IU-Guest-Uplink ssid "IU Guest" connection.autoconnect no
sudo nmcli con mod IU-Guest-Uplink remove 802-11-wireless-security   # open network, not WEP
sudo nmcli con mod IU-Guest-Uplink ipv4.method auto ipv4.route-table 200 \
    ipv4.routing-rules "priority 32770 iif lo table 200" ipv6.method disabled
sudo nmcli con up IU-Guest-Uplink
```

During the first activation, a transient `systemd-run` timer (`iu-guest-deadman`) would have run `nmcli con down IU-Guest-Uplink` after 10 minutes. It was stopped after the checks passed.

- Bring it up: `sudo nmcli con up IU-Guest-Uplink`
- Take it down or revert: `sudo nmcli con down IU-Guest-Uplink` and, to remove it, `sudo nmcli con delete IU-Guest-Uplink`. Neither command affects `Roboat-EAP`.
- Bring it up at boot (not enabled): `sudo nmcli con mod IU-Guest-Uplink connection.autoconnect yes`

## Evidence (2026-12-02, 23:36–23:38 UTC, laptop on the Roboat network, wired SSH)

- Associated at 5785 MHz, -56 dBm, 400 Mbit/s VHT. DHCP gave a 149.159.x.x/21 address (host bits withheld). `nmcli con up` returned 0.
- DNS on link `wlP1p1s0` resolved `connectivity-check.ubuntu.com`.
- Captive portal: none found. `curl http://connectivity-check.ubuntu.com/`, the URL in the Jetson's NetworkManager `[connectivity]` setting, returned HTTP 204 without a redirect. `sudo nmcli networking connectivity check` returned `full`.
- Jetson HTTPS: `https://github.com/` and `https://pypi.org/simple/` returned 200 with `ssl_verify_result=0`.
- Routing: `ip route get 1.1.1.1` goes via `wlP1p1s0` in table 200. `ip route get 1.1.1.1 from 10.42.43.50 iif end0` and `... from 172.17.0.5 iif docker0` return `Network is unreachable`.
- Boat client: from the laptop's Roboat address, `ping -S 10.42.43.227 1.1.1.1` received `Destination net unreachable` from 10.42.43.1 three times. `curl --interface 10.42.43.227 https://1.1.1.1/` timed out. Only the Jetson has internet through this uplink.
- Wired path unchanged: `end0` connected on `Roboat-EAP`, SSH to 10.42.43.1 worked throughout, and `roboat-live` was active.
- Pilot over HTTPS, verified with the stored local CA `/etc/roboat/tls/roboat-pilot-ca.crt` and read-only GETs only: `/`, `/api/status`, `/api/gcs/overview`, `/api/gcs/health`, and `/api/gcs/cameras` returned 200. Status reported `simulated: true`, `armed: false`, `firmware_armed: false`, `actuator.armed: false`, and requested PWM 0/0. ZED 1 (`/api/camera/1.jpg`), ZED 2 (`/api/camera/2.jpg`), and the OAK-D Pro W (`/api/camera/oak.jpg`) returned valid, non-stale JPEG frames. Pilot was not modified.

## Pending

- Autoconnect is off, so the uplink does not return after a reboot or a drop until someone runs `nmcli con up`. Enabling autoconnect and the reboot behavior have not been tested.
- IU Guest may limit session length or rate. A long-duration check has not been run.
- Windows curl rejected the private CA because it could not check revocation (`schannel: the revocation status is unknown`). Python `ssl` with the same CA file verified the chain and IP. Use `--ssl-no-revoke` with `--cacert` for Windows curl checks.
