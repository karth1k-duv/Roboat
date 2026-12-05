"""Read u-blox GNSS measurements from an explicitly selected NMEA serial port."""

import argparse
from collections import deque
from datetime import datetime, timezone
import json
import math
import os
import re
import struct
from threading import Event, Timer
import time

from roboat.core.sensor_settings import GPS_RATES, SensorSettingsWatcher, value_or


READ_TIMEOUT_SECONDS = 0.25
MAX_NMEA_BYTES = 256
STALE_SECONDS = 3.0
QUALITY_MAX_AGE_SECONDS = 2.0
UTC_DAY_SECONDS = 86400
KNOTS_TO_MPS = 1852 / 3600
_REAL_FIX_MODES = {"", "A", "D", "F", "P", "R"}
_NON_GNSS_MODES = {"E", "M", "N", "S"}
GPS_RATE_CHOICES = range(1, 11)
_UBX_SYNC = b"\xb5\x62"
_SERIAL_MARKER = re.compile(rb"\$|\xb5\x62")
_RATE_ACK = bytes.fromhex("b5 62 05 01 02 00 06 08 16 3f")
_RATE_NAK = bytes.fromhex("b5 62 05 00 02 00 06 08 15 3a")
_CONFIG_ACK_SECONDS = 2.0
# u-blox M9 SPG 4.04 Interface Description (UBX-21022436), CFG-MSGOUT keys.
CFG_MSGOUT_NMEA_ID_GST_USB = 0x209100D6


def _ubx_frame(message_class, message_id, payload):
    body = struct.pack("<BBH", message_class, message_id, len(payload)) + payload
    ck_a = ck_b = 0
    for byte in body:
        ck_a = (ck_a + byte) & 0xff
        ck_b = (ck_b + ck_a) & 0xff
    return _UBX_SYNC + body + bytes((ck_a, ck_b))


_GST_ACK = _ubx_frame(0x05, 0x01, b"\x06\x8a")
_GST_NAK = _ubx_frame(0x05, 0x00, b"\x06\x8a")


def ubx_cfg_rate(rate_hz):
    """Build a volatile u-blox measurement/navigation rate command."""
    if type(rate_hz) is not int or rate_hz not in GPS_RATE_CHOICES:
        raise ValueError("GPS rate must be an integer from 1 to 10 Hz.")
    return _ubx_frame(0x06, 0x08, struct.pack("<HHH", round(1000 / rate_hz), 1, 1))


def ubx_enable_gst_usb():
    """Enable NMEA GST once per navigation solution on USB, in RAM only."""
    # VALSET version 0, RAM layer bit 0, two reserved bytes, one U1 value.
    return _ubx_frame(0x06, 0x8A, struct.pack("<BBHIB", 0, 1, 0, CFG_MSGOUT_NMEA_ID_GST_USB, 1))


def _serial_messages(pending, chunk):
    """Extract NMEA sentences and configuration acknowledgements from the serial stream."""
    pending.extend(chunk)
    while pending:
        marker = _SERIAL_MARKER.search(pending)
        if marker is None:
            # The two-byte UBX sync marker can span serial reads.
            pending[:] = pending[-1:] if pending[-1] == _UBX_SYNC[0] else b""
            return
        del pending[:marker.start()]
        if pending.startswith(_UBX_SYNC):
            if len(pending) < 6:
                return
            size = 8 + int.from_bytes(pending[4:6], "little")
            if len(pending) < size:
                return
            frame = bytes(pending[:size])
            del pending[:size]
            if frame in (_RATE_ACK, _RATE_NAK, _GST_ACK, _GST_NAK):
                yield frame
            continue

        end = pending.find(b"\n") + 1
        restart = _SERIAL_MARKER.search(pending, 1, end or len(pending))
        if restart is not None:
            del pending[:restart.start()]
        elif end:
            sentence = bytes(pending[:end])
            del pending[:end]
            if end <= MAX_NMEA_BYTES:
                yield sentence
        else:
            if len(pending) >= MAX_NMEA_BYTES:
                pending[:] = pending[-1:] if pending[-1] == _UBX_SYNC[0] else b""
            return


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


def _utc_seconds_of_day(utc):
    if not re.fullmatch(r"\d{6}(?:\.\d{1,6})?", utc):
        raise ValueError("Invalid GST time.")
    stamp = datetime.strptime(utc, "%H%M%S.%f" if "." in utc else "%H%M%S")
    return stamp.hour * 3600 + stamp.minute * 60 + stamp.second + stamp.microsecond / 1e6


def _unavailable(status, received):
    return received, False, {
        "status": status, "fix": False, "latitude_deg": None, "longitude_deg": None,
        "ground_speed_mps": None, "course_over_ground_deg": None, "gnss_utc_seconds": None,
        "received_seconds": received, "time_source": "host_receive",
    }


def _nmea_fields(sentence):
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

    return payload.split(",")


def decode_rmc(sentence, received_seconds):
    """Decode RMC using host receipt time and preserve receiver UTC separately."""
    return _decode_rmc_fields(_nmea_fields(sentence), received_seconds)


def _decode_rmc_fields(fields, received_seconds):
    if not fields:
        return None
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

    return received_seconds, True, {
        "status": "fix", "fix": True, "latitude_deg": latitude, "longitude_deg": longitude,
        "ground_speed_mps": knots * KNOTS_TO_MPS if knots is not None else None,
        "course_over_ground_deg": course % 360 if course is not None else None,
        "gnss_utc_seconds": epoch, "received_seconds": received_seconds,
        "time_source": "host_receive",
    }


def _decode_quality(fields):
    """Read reported GGA quality or GST position error from a checksummed sentence.

    GGA keeps fix quality 0 and the receiver's used-satellite count so a no-fix
    sample can explain itself. Each value is kept only when the receiver reported it.
    """
    message = fields[0][-3:]
    try:
        if message == "GGA":
            fix = int(fields[6])
            if not 0 <= fix <= 8:
                return {}
            values = {"fix_quality": fix}
            if fields[7]:
                satellites = int(fields[7])
                if 0 <= satellites <= 99:
                    values["satellites"] = satellites
            if fields[8]:
                hdop = float(fields[8])
                if 0 <= hdop < 1000:
                    values["hdop"] = hdop
            return values
        elif message == "GST":
            latitude_error, longitude_error = float(fields[6]), float(fields[7])
            if 0 <= latitude_error < 1000 and 0 <= longitude_error < 1000:
                return {"utc_seconds_of_day": _utc_seconds_of_day(fields[1]),
                        "horizontal_accuracy_m": math.hypot(latitude_error, longitude_error),
                        "accuracy_source": "nmea_gst_horizontal_rms"}
    except (IndexError, ValueError):
        pass
    return {}


def _decode_gsv(fields):
    """Return (talker, signal_id, satellites_in_view) from a checksummed GSV sentence."""
    try:
        total, number, in_view = int(fields[1]), int(fields[2]), int(fields[3])
    except (IndexError, ValueError):
        return None
    if not 1 <= number <= total <= 9 or not 0 <= in_view <= 99:
        return None
    # NMEA 4.10 appends a signal ID after the satellite blocks. The same satellite
    # appears once per signal, so counts are never summed across signal IDs.
    signal = fields[-1] if (len(fields) - 4) % 4 == 1 else ""
    return fields[0][:2], signal, in_view


def _satellites_in_view(views, now):
    """Count satellites in view per constellation without double counting talkers."""
    talkers = {}
    for (talker, _), (stamp, count) in views.items():
        if now - stamp < QUALITY_MAX_AGE_SECONDS:
            talkers[talker] = max(count, talkers.get(talker, 0))
    if not talkers:
        return {}
    # A combined GN report repeats satellites already listed by constellation talkers.
    constellations = {talker: count for talker, count in talkers.items() if talker != "GN"}
    chosen = constellations or talkers
    return {"satellites_in_view": sum(chosen.values()),
            "satellites_in_view_by_talker": dict(sorted(chosen.items()))}


def _enrich(sample, gga, gst, views, now, nav_period, gst_received):
    """Attach receiver quality and match GST accuracy by the fix's UTC epoch."""
    _, valid, data = sample
    stamp, gga = gga
    if now - stamp >= QUALITY_MAX_AGE_SECONDS:
        gga = {}
    if gst_received is not None:
        data["gst_received_seconds"] = gst_received
    if valid:
        if gga.get("fix_quality", 0) > 0 and "satellites" in gga and "hdop" in gga:
            data.update(gga)
        epoch = data["gnss_utc_seconds"]
        if epoch is not None:
            delta, values = min(
                ((abs(math.remainder(epoch % UTC_DAY_SECONDS - values["utc_seconds_of_day"], UTC_DAY_SECONDS)), values)
                 for stamp, values in gst if now - stamp < QUALITY_MAX_AGE_SECONDS),
                key=lambda match: match[0], default=(math.inf, None),
            )
            if delta <= nav_period + 1e-6:
                data.update(horizontal_accuracy_m=values["horizontal_accuracy_m"],
                            accuracy_source=values["accuracy_source"])
        if "horizontal_accuracy_m" not in data and data.get("hdop", 0) > 0:
            data["accuracy_source"] = "estimated"
    elif data["status"] == "no_fix":
        data.update({key: gga[key] for key in ("fix_quality", "satellites") if key in gga})
    else:
        return
    data.update(_satellites_in_view(views, now))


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


class _RateControl:
    """One volatile command at a time on the recorder's existing GPS port."""

    def __init__(self):
        self.requested = self.pending = self.applied = self.reason = None
        self.deadline = 0
        self.candidates = ()
        self.arrivals = deque(maxlen=16)

    def update(self, port, desired, now):
        if self.pending is not None:
            if now < self.deadline:
                return
            self.reason = f"No receiver acknowledgement for {self.pending} Hz"
            self.pending = self.applied = None
            self.candidates = ()
        if desired != self.requested:
            self.requested = desired
            self.reason = None
            self.candidates = (desired, *(rate for rate in GPS_RATES if rate < desired))
        if self.candidates:
            self.pending, *self.candidates = self.candidates
            command = ubx_cfg_rate(self.pending)
            if port.write(command) != len(command):
                raise OSError("Incomplete GPS rate command.")
            self.deadline = now + _CONFIG_ACK_SECONDS
            self.arrivals.clear()

    def reply(self, message):
        if self.pending is None:
            return
        if message == _RATE_ACK:
            self.applied = self.pending
            self.candidates = ()
        else:
            self.reason = self.reason or f"Receiver rejected {self.pending} Hz"
        self.pending = None

    def diagnostics(self, now):
        self.arrivals.append(now)
        elapsed = self.arrivals[-1] - self.arrivals[0]
        return {
            "configured_rate_hz": self.applied,
            "observed_rate_hz": round((len(self.arrivals) - 1) / elapsed, 2) if elapsed >= 1 else None,
            "rate_fallback_reason": self.reason,
        }


def iter_gps(device, baud=38400, shutdown=None, *, rate_hz=None, sensor_settings=None, on_gst=None):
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
    if rate_hz is not None:
        ubx_cfg_rate(rate_hz)
    configure_rate = rate_hz is not None or sensor_settings is not None
    if configure_rate:
        options["write_timeout"] = READ_TIMEOUT_SECONDS
    watcher = SensorSettingsWatcher(sensor_settings)
    gst_received = None
    while not done.is_set():
        try:
            if _is_actuator_serial(device):
                yield _unavailable("controller_serial_rejected", time.time())
                return
            with serial.Serial(device, baudrate=baud, timeout=READ_TIMEOUT_SECONDS, **options) as port:
                if configure_rate:
                    command = ubx_enable_gst_usb()
                    if port.write(command) != len(command):
                        raise OSError("Incomplete GPS GST command.")
                rate_control = _RateControl()
                last_rmc = time.monotonic()
                gst_deadline = last_rmc + _CONFIG_ACK_SECONDS
                gst_config = "pending"
                stale = False
                pending = bytearray()
                gga = 0, {}
                gst = deque(maxlen=24)
                previous_epoch, observed_period = None, 0
                views = {}
                while not done.is_set():
                    if configure_rate:
                        desired = value_or(watcher.poll()["gps"]["rate_hz"], rate_hz or GPS_RATES[0])
                        rate_control.update(port, desired, time.monotonic())
                    chunk = port.read_until(size=MAX_NMEA_BYTES)
                    if done.is_set():
                        break
                    now = time.monotonic()
                    if gst_config == "pending" and now >= gst_deadline:
                        gst_config = "timeout"
                    for sentence in _serial_messages(pending, chunk):
                        if sentence in (_GST_ACK, _GST_NAK):
                            gst_config = "ack" if sentence == _GST_ACK else "nak"
                            continue
                        if sentence in (_RATE_ACK, _RATE_NAK):
                            rate_control.reply(sentence)
                            continue
                        fields = _nmea_fields(sentence)
                        message = fields[0][-3:] if fields else ""
                        if message == "GST":
                            gst_received = time.time()
                            if on_gst is not None:
                                on_gst(gst_received)
                            if values := _decode_quality(fields):
                                gst.appendleft((now, values))
                        elif message == "GGA":
                            gga = now, _decode_quality(fields)
                        elif message == "GSV":
                            view = _decode_gsv(fields)
                            if view:
                                views[view[:2]] = now, view[2]
                        else:
                            sample = _decode_rmc_fields(fields, time.time())
                            if sample is not None:
                                last_rmc, stale = now, False
                                epoch = sample[2]["gnss_utc_seconds"]
                                if epoch is not None and previous_epoch is not None:
                                    interval = epoch - previous_epoch
                                    if 0 < interval <= 1:
                                        observed_period = min(observed_period or interval, interval)
                                previous_epoch = epoch
                                period = (round(1000 / rate_control.applied) / 1000
                                          if rate_control.applied else observed_period)
                                _enrich(sample, gga, gst, views, now, period, gst_received)
                                if configure_rate:
                                    sample[2].update(rate_control.diagnostics(now))
                                    sample[2]["gst_config_status"] = gst_config
                                yield sample
                    if not stale and now - last_rmc >= STALE_SECONDS:
                        stale = True
                        yield _unavailable("stale", time.time())
        except (serial.SerialException, OSError):
            yield _unavailable("serial_unavailable", time.time())
            done.wait(1)


def _empty_diagnostics():
    return {"last_rmc_status": None, "fix_quality": None, "satellites_used": None,
            "max_satellites_used": None, "hdop": None, "satellites_in_view": None,
            "satellites_in_view_by_talker": None}


def _update_diagnostics(summary, data):
    """Copy only non-location receiver health from the latest RMC-derived sample."""
    if data["status"] not in ("fix", "no_fix"):
        return
    used = data.get("satellites")
    summary.update({
        "last_rmc_status": data["status"], "fix_quality": data.get("fix_quality"),
        "satellites_used": used, "hdop": data.get("hdop"),
        "satellites_in_view": data.get("satellites_in_view"),
        "satellites_in_view_by_talker": data.get("satellites_in_view_by_talker"),
    })
    if used is not None:
        summary["max_satellites_used"] = max(used, summary["max_satellites_used"] or 0)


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
    diagnostics = _empty_diagnostics()
    try:
        for _, valid, data in iter_gps(args.device, args.baud, done):
            status = data["status"]
            counts[status] = counts.get(status, 0) + 1
            last_speed = data["ground_speed_mps"] if valid else None
            _update_diagnostics(diagnostics, data)
    finally:
        timer.cancel()
    print(json.dumps({"samples": counts, "last_ground_speed_mps": last_speed,
                      "diagnostics": diagnostics}))
    return 0 if counts.get("fix") else 1

if __name__ == "__main__":
    raise SystemExit(main())
