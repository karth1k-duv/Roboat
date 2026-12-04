# Jetson Wi-Fi uplink

The Jetson uses the open `IU Guest` network for its own internet access through the Realtek RTL8822CE on `wlP1p1s0`. The wired `Roboat-EAP` profile on `end0` (10.42.43.1/24, shared/NAT for the boat subnet) is unchanged and still carries SSH, Pilot, and the boat network.

## Ground Control easy name

Deploy the Ground Control release with repeatable `--host-alias NAME` support first. Keep Pilot in online Simulation with propulsion and the actuator disarmed and both motor outputs at zero. On the Jetson, run:

```bash
sudo bash ~/roboat-gcs/current/deploy/network/install-easy-name.sh
```

The installer sets the hostname to `roboat` and restarts Avahi to announce `roboat.local`. Pass a different lowercase hostname as the first argument to use that name followed by `.local`. The `100-easy-name.conf` drop-in sets `ROBOAT_HOST_ALIASES`, the comma-separated equivalent of `--host-alias NAME`. The boot-enabled `roboat-https-443.service` redirects inbound TCP traffic for `10.42.43.1:443` to 8443 and adds a destination NAT rule for Jetson-local requests to the same address. The installer verifies trusted HTTPS on both ports using `curl --resolve`.

On each phone and laptop, import the new public CA from `/etc/roboat/tls/roboat-pilot-ca.crt` into the device's trusted root store. Then join the Roboat Wi-Fi and open `https://roboat.local/`. Confirm the phone Monitor and laptop Pilot load, and use `https://10.42.43.1:8443/` if `.local` resolution is unavailable. [Windows CA trust steps](../README.md#set-up-the-easy-name-and-trust-the-ca)

### Roll back the easy name

The installer verifies the staged TLS certificate for the hotspot IP and easy name before swapping it into place. If an installation step then fails, the installer attempts to restore the previous settings and reports each step. The backup lives under `/etc/roboat/easy-name-<timestamp>.<suffix>/` on the TLS filesystem.

For a later rollback, put Pilot in disarmed Simulation and use the rollback commands printed by the installer. Disable and stop `roboat-https-443.service` to remove both NAT rules, then remove its unit file and `roboat-live.service.d/100-easy-name.conf` from `/etc/systemd/system/`. Restore the old hostname, `/etc/hosts`, and `/etc/roboat/tls` from the backup. Run `systemctl daemon-reload` and restart `avahi-daemon` and `roboat-live.service`. Use `https://10.42.43.1:8443/` with the restored CA.

## Profile

NetworkManager profile `IU-Guest-Uplink` (UUID `dabc6038-71dd-4763-830b-ced4c8bf82ac`):

| Setting | Value | Why |
| --- | --- | --- |
| `802-11-wireless.ssid` | `IU Guest` | Open network, no security section and no stored credentials |
| `connection.autoconnect` | `yes` (since 2026-12-04) | Connects whenever IU Guest is in range and stays idle otherwise. Set by [`deploy/network/install-wifi-uplink.sh`](../deploy/network/install-wifi-uplink.sh); `--off` turns it back to `no`. |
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
- Autoconnect is on (2026-12-04). After it was enabled, the main table was unchanged, table 200 had the DHCP default route, the Ubuntu connectivity check returned 204, and Tailscale came back online as `roboat-jetson` (100.107.197.0).

## Evidence (2026-12-02, 23:36–23:38 UTC, laptop on the Roboat network, wired SSH)

- Associated at 5785 MHz, -56 dBm, 400 Mbit/s VHT. DHCP gave a 149.159.x.x/21 address (host bits withheld). `nmcli con up` returned 0.
- DNS on link `wlP1p1s0` resolved `connectivity-check.ubuntu.com`.
- Captive portal: none found. `curl http://connectivity-check.ubuntu.com/`, the URL in the Jetson's NetworkManager `[connectivity]` setting, returned HTTP 204 without a redirect. `sudo nmcli networking connectivity check` returned `full`.
- Jetson HTTPS: `https://github.com/` and `https://pypi.org/simple/` returned 200 with `ssl_verify_result=0`.
- Routing: `ip route get 1.1.1.1` goes via `wlP1p1s0` in table 200. `ip route get 1.1.1.1 from 10.42.43.50 iif end0` and `... from 172.17.0.5 iif docker0` return `Network is unreachable`.
- Boat client: from the laptop's Roboat address, `ping -S 10.42.43.227 1.1.1.1` received `Destination net unreachable` from 10.42.43.1 three times. `curl --interface 10.42.43.227 https://1.1.1.1/` timed out. Only the Jetson has internet through this uplink.
- Wired path unchanged: `end0` connected on `Roboat-EAP`, SSH to 10.42.43.1 worked throughout, and `roboat-live` was active.
- Pilot over HTTPS, verified with the stored local CA `/etc/roboat/tls/roboat-pilot-ca.crt` and read-only GETs only: `/`, `/api/status`, `/api/gcs/overview`, `/api/gcs/health`, and `/api/gcs/cameras` returned 200. Status reported `simulated: true`, `armed: false`, `firmware_armed: false`, `actuator.armed: false`, and requested PWM 0/0. ZED 1 (`/api/camera/1.jpg`), ZED 2 (`/api/camera/2.jpg`), and the OAK-D Pro W (`/api/camera/oak.jpg`) returned valid, non-stale JPEG frames. Pilot was not modified.

## Tailscale backup access

The Jetson is on the team's existing private tailnet as `roboat-jetson`, for backup access while it has the IU Guest uplink. Tailscale 1.104.7 was already installed, and `tailscaled` was already enabled at boot. The stored node login was still valid, so `tailscale up` reached `Running` without a new sign-in. No auth key was used.

```sh
sudo tailscale up --hostname=roboat-jetson --accept-dns=false --accept-routes=false     --ssh=false --advertise-exit-node=false --advertise-routes= --shields-up=false --timeout=60s
```

The Jetson does not accept tailnet DNS (`CorpDNS false`) and does not accept routes. Tailscale SSH, advertised routes, the exit node, Serve, and Funnel are all off. `/etc/resolv.conf`, the `main` table, and the `IU-Guest-Uplink` profile are unchanged. Pilot is not served on the tailnet, and its address is still 10.42.43.1:8443 on the Roboat network.

### Routing fix

tailscaled marks its own sockets with `0x80000`. Its policy rules send marked packets to `main` (5210), then to `default` (5230), and then to `unreachable` (5250). The uplink's default route exists only in table 200 (rule 32770), so all of tailscaled's control and DERP traffic failed with `connect: network is unreachable`. The drop-in `/etc/systemd/system/tailscaled.service.d/50-roboat-uplink-table200.conf` adds one rule each time tailscaled starts and removes it when tailscaled stops:

```
5240: from all fwmark 0x80000/0xff0000 lookup 200
```

Marked traffic to the boat subnet still matches `main` at 5210 and goes out `end0`. Only marked traffic with no `main` route uses the uplink. Unmarked and forwarded traffic is unaffected. `ip route get 1.1.1.1 from 10.42.43.50 iif end0` still returns `Network is unreachable`.

To revert, remove the drop-in, run `sudo systemctl daemon-reload`, run `sudo ip rule del priority 5240`, and restart `tailscaled`. To leave the tailnet without deregistering, run `sudo tailscale down`.

### Evidence (2026-12-02, about 18:45–18:52 EST, wired SSH)

- Before the fix, `tailscale status` reported the node as logged out, with the last control fetch failing with `network is unreachable`. The rule list showed `5250 unreachable` with no table-200 fallback.
- After the fix: `BackendState Running`, `Self.Online true`, hostname `roboat-jetson`, a `.ts.net` name, two Tailscale IPs, and prefs `CorpDNS=false`, `RouteAll=false`, `RunSSH=false`, no advertised routes, and no exit node.
- `tailscale netcheck`: UDP available, nearest DERP Chicago. `tailscale ping -c 3` to the only peer online at the time got pongs through DERP (Dallas), 45–205 ms, and did not establish a direct path.
- `systemctl restart tailscaled` recreated rule 5240 from the drop-in, and the node was online again within about 2 s. No live `network is unreachable` dial errors appeared after the restart. The only remaining ones were older buffered log lines being uploaded.
- Firewall: tailscaled added its standard `ts-input`, `ts-forward`, and `ts-postrouting` chains. The `ts-postrouting` MASQUERADE matches only Tailscale's `0x40000` mark. The `nm-shared-end0` MASQUERADE is still present.
- Pilot over trusted HTTPS from Windows, with no certificate bypass: `/`, `/api/gcs/health`, and `/api/gcs/overview` returned 200. `/api/status` reported `simulated: true`, `armed: false`, `firmware_armed: false`, actuator `armed: false`, and requested PWM 0/0. `POST /api/arm` without the password returned 401. `roboat-live`, `roboat-monitor`, `roboat-oak-preview`, and `roboat-propulsion-lab` were active.

## Pending

- Autoconnect is off, so the uplink does not return after a reboot or a drop until someone runs `nmcli con up`. Enabling autoconnect and the reboot behavior have not been tested.
- IU Guest may limit session length or rate. A long-duration check has not been run.
- Windows curl rejected the private CA because it could not check revocation (`schannel: the revocation status is unknown`). Python `ssl` with the same CA file verified the chain and IP. Use `--ssl-no-revoke` with `--cacert` for Windows curl checks.
- Tailscale needs the uplink. With autoconnect off, `roboat-jetson` stays offline on the tailnet after a reboot until someone brings up `IU-Guest-Uplink` over the wired path. Tailscale cannot replace the wired path for that step.
- The Windows laptop's Tailscale client (1.104.5) is installed and running but logged out. SSH from the laptop over the tailnet and the laptop-to-Jetson path type (direct or DERP) have not been checked. Both need the user to sign in to the laptop.
- tailscaled health warning: the Jetson kernel or iptables-nft lacks `connmark`, so the CONNMARK restore rule was not installed. That rule matters only for subnet-router or exit-node reply routing, and neither is enabled.
