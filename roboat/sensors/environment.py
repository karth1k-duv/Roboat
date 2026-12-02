"""Validate version-one ESP32 light samples shared by USB and Wi-Fi."""

import re

from roboat.core.records import Record


FIELDS = {"schema_version", "device_id", "boot_id", "sequence", "uptime_ms",
          "transmit_uptime_ms", "lux", "valid"}


def decode_sample(packet, run_id, revision, received_seconds):
    if (not isinstance(packet, dict) or set(packet) != FIELDS
            or type(packet["schema_version"]) is not int or packet["schema_version"] != 1):
        raise ValueError("Expected a version-one ESP32 sample.")
    for name in ("device_id", "boot_id"):
        if not isinstance(packet[name], str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,48}", packet[name]):
            raise ValueError(f"Invalid {name}.")
    for name in ("sequence", "uptime_ms", "transmit_uptime_ms"):
        if type(packet[name]) is not int or not 0 <= packet[name] <= 2**53 - 1:
            raise ValueError(f"Invalid {name}.")
    uptime = packet["uptime_ms"]
    sent = packet["transmit_uptime_ms"]
    if sent < uptime:
        raise ValueError("Transmit uptime precedes capture.")
    value = packet["lux"]
    valid = packet["valid"]
    if type(valid) is not bool or (valid and (
        type(value) not in (float, int) or not 0 <= value < float("inf")
    )) or (not valid and value is not None):
        raise ValueError("Valid samples need a finite nonnegative lux value; invalid samples use null.")
    return Record(run_id, "esp32:" + packet["device_id"], packet["sequence"], uptime / 1000,
                  revision, "illuminance", valid, {
                      "boot_id": packet["boot_id"], "lux": value, "uptime_ms": uptime,
                      "time_domain": "device_uptime", "received_seconds": received_seconds,
                      "capture_age_at_send_seconds": (sent - uptime) / 1000,
                  })
