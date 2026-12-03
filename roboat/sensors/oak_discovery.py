"""List OAK PoE cameras that DepthAI can see, without opening or configuring them.

This is a bounded, one-shot, read-only helper for finding the explicit IPv4
address and device ID that ``roboat.sensors.oak_preview`` requires. It calls
only the DepthAI v3 static ``Device.getAllAvailableDevices()`` enumeration,
which uses the SDK's own broadcast discovery. It never scans a subnet, opens a
device, starts a pipeline, changes camera or host network settings, or picks a
camera on the operator's behalf. DepthAI is imported lazily so other hosts and
CI can import this module without it. The file has no package imports, so it
can also run as a standalone copy beside ``oak_preview.py``.

Exit codes: 0 one or more PoE cameras listed, 1 none found, 2 DepthAI v3
missing or bad arguments, 3 enumeration failed or timed out.
"""

import argparse
import ipaddress
import json
import sys
import threading


DEFAULT_TIMEOUT = 10.0
MAX_TIMEOUT = 60.0
TCP_IP = "TCP_IP"
EXIT_FOUND, EXIT_NONE, EXIT_UNAVAILABLE, EXIT_FAILED = 0, 1, 2, 3


class DiscoveryUnavailable(RuntimeError):
    """DepthAI v3 enumeration is not available on this host."""


class DiscoveryFailed(RuntimeError):
    """Enumeration raised an error or did not return in time."""


def _load_depthai():
    try:
        import depthai
    except (ImportError, OSError) as error:
        raise DiscoveryUnavailable(f"DepthAI v3 is not installed: {error}") from error
    device = getattr(depthai, "Device", None)
    if not hasattr(depthai, "node") or not callable(getattr(device, "getAllAvailableDevices", None)):
        raise DiscoveryUnavailable(
            "Installed DepthAI does not provide v3 Device.getAllAvailableDevices")
    return depthai


def _enum_name(value):
    """Return a short enum label such as BOOTED or TCP_IP, or None."""
    if value is None:
        return None
    name = getattr(value, "name", None)
    text = name if isinstance(name, str) and name else str(value)
    text = text.rsplit(".", 1)[-1]
    return text[len("X_LINK_"):] if text.startswith("X_LINK_") else text


def _device_id(info):
    for attribute in ("deviceId", "mxid"):
        value = getattr(info, attribute, None)
        if isinstance(value, str) and value:
            return value
    for method in ("getDeviceId", "getMxId"):
        getter = getattr(info, method, None)
        if callable(getter):
            try:
                value = getter()
            except Exception:
                continue
            if isinstance(value, str) and value:
                return value
    return None


def _usable_ip(name):
    """Return a unicast IPv4 string, or None. Matches ``oak_preview.parse_camera_ip``."""
    if not isinstance(name, str):
        return None
    try:
        ip = ipaddress.IPv4Address(name.strip())
    except ipaddress.AddressValueError:
        return None
    # Link-local stays allowed; PoE cameras fall back to it without DHCP.
    if ip.is_unspecified or ip.is_loopback or ip.is_multicast or ip.is_reserved:
        return None
    return str(ip)


def normalize(infos):
    """Turn DepthAI DeviceInfo objects into deduplicated PoE rows.

    Returns ``(rows, skipped)``. Each row has ``ip``, ``device_id``, ``state``,
    ``protocol``, and ``platform``. Rows are unique by ``(ip, device_id)`` and
    sorted by address. ``skipped`` lists non-PoE or unusable entries with a
    reason so nothing disappears silently.
    """
    rows, skipped, seen = [], [], set()
    for info in infos or ():
        name = getattr(info, "name", None)
        protocol = _enum_name(getattr(info, "protocol", None))
        device_id = _device_id(info)
        ip = _usable_ip(name)
        if protocol is not None and protocol != TCP_IP:
            skipped.append({"name": name, "device_id": device_id, "protocol": protocol,
                            "reason": "not a TCP/IP (PoE) device"})
            continue
        if ip is None:
            skipped.append({"name": name, "device_id": device_id, "protocol": protocol,
                            "reason": "no usable unicast IPv4 address"})
            continue
        key = (ip, device_id)
        if key in seen:
            continue
        seen.add(key)
        rows.append({
            "ip": ip,
            "device_id": device_id,
            "state": _enum_name(getattr(info, "state", None)),
            "protocol": protocol or "unknown",
            "platform": _enum_name(getattr(info, "platform", None)),
        })
    rows.sort(key=lambda row: (ipaddress.IPv4Address(row["ip"]), row["device_id"] or ""))
    return rows, skipped


def enumerate_devices(dai=None, timeout=DEFAULT_TIMEOUT):
    """Call ``Device.getAllAvailableDevices`` once, bounded by ``timeout`` seconds."""
    timeout = float(timeout)
    if not 0 < timeout <= MAX_TIMEOUT:
        raise ValueError(f"timeout must be in (0, {MAX_TIMEOUT:g}] seconds")
    if dai is None:
        dai = _load_depthai()
    result = {}

    def call():
        try:
            result["devices"] = list(dai.Device.getAllAvailableDevices())
        except BaseException as error:  # Reported to the caller below.
            result["error"] = error

    # A daemon thread lets a stuck SDK call be abandoned when the CLI exits.
    worker = threading.Thread(target=call, name="oak-discovery", daemon=True)
    worker.start()
    worker.join(timeout)
    if worker.is_alive():
        raise DiscoveryFailed(f"DepthAI enumeration did not return within {timeout:g} s")
    if "error" in result:
        error = result["error"]
        raise DiscoveryFailed(f"DepthAI enumeration failed: {error}") from error
    return result["devices"]


def discover(dai=None, timeout=DEFAULT_TIMEOUT):
    """Return a report dict with ``status``, ``devices``, ``skipped``, and ``error``."""
    report = {"status": None, "devices": [], "skipped": [], "error": None}
    try:
        infos = enumerate_devices(dai, timeout)
    except DiscoveryUnavailable as error:
        report.update(status="sdk_unavailable", error=str(error))
        return report
    except DiscoveryFailed as error:
        report.update(status="failed", error=str(error))
        return report
    rows, skipped = normalize(infos)
    report.update(status="found" if rows else "none", devices=rows, skipped=skipped)
    return report


EXIT_CODES = {"found": EXIT_FOUND, "none": EXIT_NONE,
              "sdk_unavailable": EXIT_UNAVAILABLE, "failed": EXIT_FAILED}


def _notes(rows):
    notes = []
    if len(rows) > 1:
        notes.append(f"{len(rows)} PoE devices listed. Discovery does not choose one; "
                     "confirm the camera by its device ID label before use.")
    if any(row["state"] == "BOOTED" for row in rows):
        notes.append("BOOTED means another process or host may already own that camera.")
    if any(ipaddress.IPv4Address(row["ip"]).is_link_local for row in rows):
        notes.append("A 169.254.x.x address usually means the camera found no DHCP server. "
                     "The host needs a route to that range before it can open the camera.")
    return notes


def format_text(report):
    status = report["status"]
    lines = []
    if status == "sdk_unavailable":
        lines.append(f"oak_discovery: DepthAI v3 unavailable: {report['error']}")
    elif status == "failed":
        lines.append(f"oak_discovery: {report['error']}")
    elif status == "none":
        lines.append("oak_discovery: no OAK PoE devices with a usable IPv4 address were reported.")
    else:
        lines.append(f"{'IP':<16} {'DEVICE ID':<22} {'STATE':<14} PLATFORM")
        for row in report["devices"]:
            lines.append(f"{row['ip']:<16} {row['device_id'] or '-':<22} "
                         f"{row['state'] or '-':<14} {row['platform'] or '-'}")
        lines.extend(f"note: {note}" for note in _notes(report["devices"]))
        lines.append("Pass the chosen values explicitly: "
                     "oak_preview --ip <IP> --device-id <DEVICE ID> --output <FILE>")
    for entry in report["skipped"]:
        lines.append(f"skipped: {entry['name']!r} ({entry['protocol'] or 'unknown'}): "
                     f"{entry['reason']}")
    return "\n".join(lines)


def main(argv=None, dai=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT,
                        help=f"seconds to wait for enumeration, at most {MAX_TIMEOUT:g}")
    parser.add_argument("--json", action="store_true", help="print one JSON report")
    args = parser.parse_args(argv)
    if not 0 < args.timeout <= MAX_TIMEOUT:
        print(f"oak_discovery: timeout must be in (0, {MAX_TIMEOUT:g}] seconds", file=sys.stderr)
        return EXIT_UNAVAILABLE
    report = discover(dai, args.timeout)
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        stream = sys.stdout if report["status"] in ("found", "none") else sys.stderr
        print(format_text(report), file=stream)
    return EXIT_CODES[report["status"]]


if __name__ == "__main__":
    sys.exit(main())
