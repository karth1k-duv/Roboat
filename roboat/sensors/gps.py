"""Read u-blox GNSS measurements from an explicitly selected NMEA serial port."""

import argparse
from datetime import datetime, timezone
import json
import math
import os
import re
from threading import Event, Timer
import time


READ_TIMEOUT_SECONDS = 0.25
MAX_NMEA_BYTES = 256
STALE_SECONDS = 3.0
KNOTS_TO_MPS = 1852 / 3600
_REAL_FIX_MODES = {"", "A", "D", "F", "P", "R"}
_NON_GNSS_MODES = {"E", "M", "N", "S"}


def _coordinate(text, hemisphere, degree_digits, bounds):
    if hemisphere not in bounds or not re.fullmatch(rf"\d{{{degree_digits + 2}}}(?:\.\d+)?", text):
        raise ValueError("Invalid coordinate.")
    degrees = int(text[:degree_digits])
    minutes = float(text[degree_digits:])
    limit = 90 if degree_digits == 2 else 180
    if not 0 <= minutes < 60 or degrees > limit or (degrees == limit and minutes):
        raise ValueError("Coordinate outside geographic bounds.")
    return bounds[hemisphere] * (degrees + minutes / 60)


def _rmc_epoch(day, utc):
    if not day or not utc:
        return None
    if not re.fullmatch(r"\d{6}", day) or not re.fullmatch(r"\d{6}(?:\.\d{1,6})?", utc):
        raise ValueError("Invalid GNSS date or time.")
    format_utc = "%d%m%y%H%M%S.%f" if "." in utc else "%d%m%y%H%M%S"
    return datetime.strptime(day + utc, format_utc).replace(tzinfo=timezone.utc).timestamp()


def _unavailable(status, received):
    return received, False, {
        "status": status, "fix": False, "latitude_deg": None, "longitude_deg": None,
        "ground_speed_mps": None, "course_over_ground_deg": None, "gnss_utc_seconds": None,
        "received_seconds": received, "time_source": "host_receive",
    }


def decode_rmc(sentence, received_seconds):
    """Decode a checksummed RMC sentence, or return None for untrusted or unrelated input.

    Capture time uses RMC UTC for a valid fix if it agrees with the host clock
    within five seconds. Receiver UTC and host receipt time are retained.
    """
    try:
        line = sentence.decode("ascii").strip() if isinstance(sentence, bytes) else sentence.strip()
        payload, check = line[1:].split("*")
        if not line.startswith("$") or not re.fullmatch(r"[0-9A-Fa-f]{2}", check):
            return None
        checksum = 0
        for char in payload:
            checksum ^= ord(char)
        if checksum != int(check, 16):
            return None
    except (UnicodeError, ValueError):
        return None

    fields = payload.split(",")
    if not re.fullmatch(r"[A-Z]{2}RMC", fields[0]):
        return None
    if len(fields) < 10 or fields[2] not in {"A", "V"}:
        return _unavailable("malformed_rmc", received_seconds)
    mode = fields[12] if len(fields) > 12 else ""
    if fields[2] == "V" or mode in _NON_GNSS_MODES:
        return _unavailable("no_fix", received_seconds)
    if mode not in _REAL_FIX_MODES:
        return _unavailable("malformed_rmc", received_seconds)

    try:
        latitude = _coordinate(fields[3], fields[4], 2, {"N": 1, "S": -1})
        longitude = _coordinate(fields[5], fields[6], 3, {"E": 1, "W": -1})
        knots = float(fields[7]) if fields[7] else None
        course = float(fields[8]) if fields[8] else None
        if ((knots is not None and (not math.isfinite(knots) or knots < 0))
                or (course is not None and not 0 <= course <= 360)):
            return _unavailable("malformed_rmc", received_seconds)
        epoch = _rmc_epoch(fields[9], fields[1])
    except ValueError:
        return _unavailable("malformed_rmc", received_seconds)

    use_gnss_time = epoch is not None and abs(epoch - received_seconds) <= 5
    return epoch if use_gnss_time else received_seconds, True, {
        "status": "fix", "fix": True, "latitude_deg": latitude, "longitude_deg": longitude,
        "ground_speed_mps": knots * KNOTS_TO_MPS if knots is not None else None,
        "course_over_ground_deg": course % 360 if course is not None else None,
        "gnss_utc_seconds": epoch, "received_seconds": received_seconds,
        "time_source": "gnss_utc" if use_gnss_time else "host_receive",
    }


def _is_actuator_serial(device):
    # Opening a controller port can reset the board through DTR even without writes.
    if any(name in os.path.basename(device).lower() for name in ("arduino", "elegoo")):
        return True

    try:
        from serial.tools import list_ports
    except ImportError:
        return False

    path = os.path.normcase(os.path.realpath(device))
    for port in list_ports.comports():
        if os.path.normcase(os.path.realpath(port.device)) != path:
            continue
        name = f"{port.manufacturer or ''} {port.product or ''}".lower()
        if port.vid in {0x2341, 0x2A03} or "arduino" in name or "elegoo" in name:
            return True
    return False


def iter_gps(device, baud=38400, shutdown=None):
    """Yield (capture_seconds, valid, data). Stop when shutdown is set."""
    done = Event() if shutdown is None else shutdown
    if done.is_set():
        return
    try:
        import serial
    except ImportError:
        yield _unavailable("pyserial_missing", time.time())
        return

    options = {"exclusive": True} if os.name == "posix" else {}
    while not done.is_set():
        try:
            if _is_actuator_serial(device):
                yield _unavailable("controller_serial_rejected", time.time())
                return
            with serial.Serial(device, baudrate=baud, timeout=READ_TIMEOUT_SECONDS, **options) as port:
                last_rmc = time.monotonic()
                stale = False
                partial = b""
                while not done.is_set():
                    chunk = port.read_until(size=MAX_NMEA_BYTES)
                    if done.is_set():
                        break
                    now = time.monotonic()
                    # Serial timeouts can return part of a sentence. A new start
                    # marker resynchronizes the stream after noise or overflow.
                    start = chunk.rfind(b"$")
                    if start >= 0:
                        partial = chunk[start:]
                    elif partial:
                        partial += chunk

                    sample = None
                    if len(partial) > MAX_NMEA_BYTES:
                        partial = b""
                    elif partial.endswith(b"\n"):
                        sample = decode_rmc(partial, time.time())
                        partial = b""
                    if sample is not None:
                        last_rmc, stale = now, False
                        yield sample
                    elif not stale and now - last_rmc >= STALE_SECONDS:
                        stale = True
                        yield _unavailable("stale", time.time())
        except (serial.SerialException, OSError):
            yield _unavailable("serial_unavailable", time.time())
            done.wait(1)


def main():
    parser = argparse.ArgumentParser(description="Probe a configured GPS without printing location.")
    parser.add_argument("device")
    parser.add_argument("--baud", type=int, default=38400)
    parser.add_argument("--seconds", type=float, default=8)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or args.baud <= 0:
        parser.error("Use positive baud and duration values.")

    done = Event()
    timer = Timer(args.seconds, done.set)
    timer.start()
    counts = {}
    last_speed = None
    try:
        for _, valid, data in iter_gps(args.device, args.baud, done):
            status = data["status"]
            counts[status] = counts.get(status, 0) + 1
            last_speed = data["ground_speed_mps"] if valid else None
    finally:
        timer.cancel()
    print(json.dumps({"samples": counts, "last_ground_speed_mps": last_speed}))
    return 0 if counts.get("fix") else 1


if __name__ == "__main__":
    raise SystemExit(main())
