"""Read bounded Pilot navigation inputs without opening a hardware device."""

import json

from roboat.autonomy.compass import MAX_HEADING_AGE_S
from roboat.autonomy.goto import Fix, Point, Yaw, finite, offset
from roboat.core.records import Record
from roboat.sensors.zed_hid_imu import PILOT_PORTS

HDOP_TO_METERS = 3


def mapping(value):
    return value if isinstance(value, dict) else {}


def read_gps(snapshot):
    if not snapshot or snapshot.get("simulated") is not False:
        return None
    record = mapping(snapshot.get("gps"))
    data = mapping(record.get("data"))
    if data.get("provenance") == "simulated":
        return None
    accuracy = data.get("horizontal_accuracy_m")
    hdop = data.get("hdop")
    estimated = accuracy is None and finite(hdop) and hdop > 0
    if estimated:
        # Receivers without GST only report HDOP; standalone GNSS error is roughly HDOP x 3 m.
        accuracy = hdop * HDOP_TO_METERS
    return Fix(
        Point(data.get("latitude_deg"), data.get("longitude_deg")), record.get("capture_seconds"),
        accuracy, data.get("ground_speed_mps"), data.get("course_over_ground_deg"),
        valid=record.get("valid") is True and data.get("fix") is True,
        accuracy_estimated=estimated,
        gst_received_seconds=snapshot.get("gst_received_seconds") or data.get("gst_received_seconds"),
        accuracy_from_gst=finite(accuracy) and not estimated and data.get("accuracy_source") == "nmea_gst_horizontal_rms",
        epoch=data.get("gnss_utc_seconds"),
    )


def read_json(path, limit):
    with path.open("rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError("Navigation file is too large.")
    return json.loads(data)


def read_imu_sample(directory, now, *, identity=None):
    """Return (identity, capture, magnetometer_ut, acceleration_mps2, yaw_rate_dps) for a ZED."""
    if directory is None:
        return None
    for source in (identity,) if identity in PILOT_PORTS.values() else PILOT_PORTS.values():
        try:
            data = mapping(read_json(directory / f"{source}-imu.json", 4096))
        except (OSError, ValueError, RecursionError):
            continue
        capture = data.get("capture_seconds")
        serial = data.get("serial_number")
        camera = f"serial:{serial.strip()}" if isinstance(serial, str) and serial.strip() else source
        if (identity is None or identity == camera) and (data.get("valid", True) is True
                and finite(capture) and now - MAX_HEADING_AGE_S <= capture <= now):
            return camera, capture, data.get("magnetometer_ut"), data.get("acceleration_mps2"), data.get("yaw_rate_dps")
    return None


def read_yaw(directory, now, preferred=None):
    if directory is None:
        return None
    sources = ("oak", *PILOT_PORTS.values()) if preferred is None else (preferred,)
    for source in sources:
        try:
            data = mapping(read_json(directory / f"{source}-imu.json", 4096))
        except (OSError, ValueError, RecursionError):
            continue
        capture, yaw = data.get("capture_seconds"), data.get("yaw_rate_dps")
        if (data.get("schema_version") == 1 and data.get("valid", source == "oak") is True
                and data.get("yaw_reference") == "gravity_aligned_up"
                and finite(capture) and now - 0.3 < capture <= now and finite(yaw) and abs(yaw) <= 360):
            # Both sidecars use positive rotation about up. Compass heading increases clockwise.
            return Yaw(-yaw, capture, source)
    return None


def read_zed_yaw_batch(directory, now, *, preferred=None, after=None, calibration=None):
    """Recover every retained report, including samples between Pilot ticks."""
    if directory is None:
        return (), None
    for source in (preferred,) if preferred else PILOT_PORTS.values():
        try:
            data = mapping(read_json(directory / f"{source}-yaw.json", 98000))
            samples = data.get("samples")
            stream, revision = data.get("stream_id"), data.get("revision")
            if (data.get("schema_version") != 1 or data.get("source") != source
                    or not all(isinstance(v, str) and v.strip() for v in (stream, revision))
                    or not isinstance(samples, list) or not 1 <= len(samples) <= 768):
                continue
            latest = samples[-1]
            if not isinstance(latest, list) or len(latest) != 4 or not finite(latest[1]) or not 0 <= now - latest[1] <= 0.25:
                continue
            records = []
            for row in samples:
                if not isinstance(row, list) or len(row) != 4:
                    raise ValueError("Invalid ZED sample.")
                sequence, captured, device_ns, yaw = row
                if (type(sequence) is not int or sequence <= 0 or not finite(captured)
                        or type(device_ns) is not int or not 0 <= device_ns < 2**64):
                    raise ValueError("Invalid ZED sample header.")
                if after and stream == after[0] and sequence <= after[1]:
                    continue
                if captured <= now:
                    valid = finite(yaw) and abs(yaw) <= 360
                    records.append(Record(stream, source, sequence, captured, revision, "zed_yaw", valid, {
                        "yaw_rate_dps": -yaw if valid else None, "device_seconds": device_ns / 1e9,
                    }))
        except (OSError, ValueError, RecursionError):
            continue
        magnetometer = None
        serial = data.get("serial_number")
        identity = f"serial:{serial.strip()}" if isinstance(serial, str) and serial.strip() else source
        mag = data.get("magnetometer")
        if calibration and calibration.source == identity and isinstance(mag, list) and len(mag) == 4:
            seq, capture, magnetic, accel = mag
            if type(seq) is int and seq > 0 and finite(capture) and 0 <= now - capture <= 0.25:
                heading = calibration.sensor_heading(magnetic, accel)
                if heading is not None:
                    magnetometer = Record(stream, source, seq, capture, revision, "local_magnetometer",
                                          True, {"heading_deg": heading})
        return records, magnetometer
    return (), None


def read_geofence(path):
    if path is None:
        return ()
    try:
        data = mapping(read_json(path, 16384))
    except FileNotFoundError:
        return ()
    vertices = data.get("polygon")
    if not isinstance(vertices, list) or not 3 <= len(vertices) <= 101:
        raise ValueError("Geofence needs 3 to 100 vertices.")
    points = tuple(Point(mapping(vertex).get("lat"), mapping(vertex).get("lon")) for vertex in vertices)
    if points[0] == points[-1]:
        points = points[:-1]
    if (not 3 <= len(points) <= 100 or not all(p.valid and abs(p.lat) < 85 for p in points)
            or len(set(points)) != len(points)):
        raise ValueError("Geofence vertices must be distinct valid coordinates.")
    xy = [offset(points[0], point) for point in points]
    edges = list(zip(xy, xy[1:] + xy[:1]))
    area = sum(ax * by - ay * bx for (ax, ay), (bx, by) in edges)
    if abs(area) < 1:
        raise ValueError("Geofence polygon has no usable area.")
    for index, (a, b) in enumerate(edges):
        end = len(edges) - 1 if index == 0 else len(edges)
        if any(intersects(a, b, c, d) for c, d in edges[index + 2:end]):
            raise ValueError("Geofence edges cannot intersect.")
    return points


def intersects(a, b, c, d):
    def cross(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    overlaps = all(max(min(a[i], b[i]), min(c[i], d[i])) <= min(max(a[i], b[i]), max(c[i], d[i]))
                   for i in (0, 1))
    return overlaps and cross(a, b, c) * cross(a, b, d) <= 0 and cross(c, d, a) * cross(c, d, b) <= 0
