# OAK PoE address discovery

`roboat/sensors/oak_discovery.py` finds the IPv4 address and device ID that the [OAK preview provider](ground-control.md#optional-hardware-tools) requires. It makes one bounded call to the DepthAI v3 `Device.getAllAvailableDevices()` and lists the TCP/IP entries. It is read-only. It does not scan subnets, open a device, start a pipeline, change camera or host network settings, or choose a camera.

## Run it

On the Jetson, use the isolated DepthAI environment. The discovery helper has no package imports and can run as a standalone file.

```bash
~/roboat-gcs/hardware/oak-venv/bin/python ~/roboat-gcs/hardware/oak_discovery.py
~/roboat-gcs/hardware/oak-venv/bin/python ~/roboat-gcs/hardware/oak_discovery.py --json --timeout 15
```

From a repository checkout: `python -m roboat.sensors.oak_discovery [--json] [--timeout SECONDS]`.

The standalone helper is in the Jetson's hardware directory. The preview service runs its provider from the active release.

| Exit | Meaning |
| --- | --- |
| 0 | One or more PoE cameras listed |
| 1 | DepthAI answered, but no PoE entries had a usable unicast IPv4 address |
| 2 | DepthAI v3 is missing, or `--timeout` is outside (0, 60] seconds |
| 3 | Enumeration raised an error or did not return within the timeout |

Rows are deduplicated by address and device ID and sorted by address. Each distinct camera is listed. USB and unusable entries are printed as `skipped:` with the reason. `BOOTED` means another process or host may already own the camera. Stop that owner before starting the preview provider.

After you match the device ID to the camera label, pass both values explicitly:

```bash
cd ~/roboat-gcs/current
~/roboat-gcs/hardware/oak-venv/bin/python -m roboat.sensors.oak_preview \
  --ip <IP> --device-id <DEVICE ID> --output <shared-jpeg>
```

## When there is no DHCP server

Luxonis documents a static fallback address of `169.254.1.222` for PoE cameras that receive no DHCP lease. That fallback has not been checked on this camera. A `169.254.x.x` row triggers a note in the output.

These commands only read the host network state:

```bash
ip -br -4 addr show                  # Is any interface on 169.254.0.0/16 or the camera subnet?
ip -4 route get 169.254.1.222        # Which interface would carry traffic to the fallback address?
ip neigh show | grep -i 169.254      # Has the camera answered ARP on that link?
ethtool <iface> | grep -i 'link detected'   # Is the PoE switch or injector port up?
```

Discovery uses broadcasts, so a camera can be listed even when the host has no address in its subnet. Opening it still needs a route. Giving the Jetson a link-local address or running a DHCP server changes the network. Do it only as a separate, operator-approved step that can be rolled back. This tool never does it.

## Verification status

- The offline tests in `tests/test_oak_discovery.py` cover deduplication, multiple devices, skipped entries, missing SDK, no devices, SDK errors, the timeout bound, exit codes, and a check that no device is opened.
- DepthAI enumeration found the Roboat OAK before its preview provider started. The provider opened that address and device ID and served verified frames. The standalone helper returned no available device while the provider was running, and the Ground Control OAK preview stayed online.
