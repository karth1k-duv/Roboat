"""Produce reproducible propulsion reports from recorded observations."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from dataclasses import replace
import json
import math
from pathlib import Path
from itertools import accumulate
from statistics import fmean

from roboat.core.records import read_records


GPS_GAP_S = 1.5
IMU_GAP_S = 0.25
SUSTAINED_WINDOW_S = 3.0
STOP_SPEED_MPS = 0.2
STOP_HOLD_S = 1.0
SERIES_LIMIT = 1200
GCS_SERIES = {
    "accuracy": ("gps", ("horizontal_accuracy_m",), 3.0),
    "latency": ("network", ("latency_ms", "round_trip_ms"), 3.0),
    "cpu": ("system", ("cpu_percent",), 5.0),
    "gpu": ("system", ("gpu_percent",), 5.0),
    "frame_rate": ("camera", ("capture_fps", "frame_rate_hz", "preview_fps"), 3.0),
    "voltage": ("measurements", ("voltage_v",), 3.0),
    "current": ("measurements", ("current_a",), 3.0),
    "rpm": ("measurements", ("rpm",), 3.0),
    "temperature": ("measurements", ("temperature_c",), 3.0),
}


def number(value):
    if type(value) in (int, float) and math.isfinite(value):
        return value
    return None


def segments(records, kind, field, max_gap):
    """Break numerical time series at invalid, stale or discontinuous samples."""
    result = []
    current = []
    previous_source = None
    for record in records:
        if record.kind != kind:
            continue
        value = number(record.data.get(field)) if record.valid else None
        time = record.capture_seconds
        if current and (value is None or record.source != previous_source
                        or time - current[-1][0] > max_gap):
            result.append(current)
            current = []
        if value is not None:
            if current and time == current[-1][0]:
                continue
            current.append((time, value))
            previous_source = record.source
    if current:
        result.append(current)
    return result


def integrate(points):
    return sum((tb - ta) * (va + vb) / 2 for (ta, va), (tb, vb) in zip(points, points[1:]))


def value_at(points, time, index):
    tb, vb = points[index]
    if tb == time:
        return vb
    ta, va = points[index - 1]
    return va + (vb - va) * (time - ta) / (tb - ta)


def sustained_speed(speed):
    highest = None
    for segment in speed:
        first, last = segment[0][0], segment[-1][0]
        if last - first < SUSTAINED_WINDOW_S:
            continue
        areas = list(accumulate((tb - ta) * (va + vb) / 2
                                for (ta, va), (tb, vb) in zip(segment, segment[1:])))
        areas.insert(0, 0.0)

        def area_at(time):
            time = min(last, max(first, time))
            index = bisect_left(segment, (time,))
            t, v = segment[index]
            return areas[index] - (t - time) * (v + value_at(segment, time, index)) / 2

        window_ends = {time for time, _ in segment if time - first >= SUSTAINED_WINDOW_S}
        window_ends.update(time + SUSTAINED_WINDOW_S for time, _ in segment if last - time >= SUSTAINED_WINDOW_S)
        peak = max((area_at(end) - area_at(end - SUSTAINED_WINDOW_S)) / SUSTAINED_WINDOW_S
                   for end in window_ends)
        highest = peak if highest is None else max(highest, peak)
    return highest


def stop_result(records, speed):
    was_driving = False
    stopped_at = None
    for record in records:
        if record.kind != "motor":
            continue
        left = number(record.data.get("requested_left_pwm")) if record.valid else None
        right = number(record.data.get("requested_right_pwm")) if record.valid else None
        if left is None or right is None:
            was_driving = False
            continue
        driving = bool(left or right)
        if was_driving and not driving:
            received = number(record.data.get("status_received_seconds"))
            stopped_at = record.capture_seconds if received is None else received
            break
        was_driving = driving
    if stopped_at is None:
        return None, None
    for segment in speed:
        if not segment[0][0] <= stopped_at <= segment[-1][0]:
            continue
        low_since = None
        first = bisect_left(segment, (stopped_at,))
        travelled = [(stopped_at, value_at(segment, stopped_at, first))]
        for time, value in segment[first:]:
            if time > stopped_at:
                travelled.append((time, value))
            if value > STOP_SPEED_MPS:
                low_since = None
                continue
            if low_since is None:
                low_since = time
            if time - low_since >= STOP_HOLD_S:
                distance = integrate([point for point in travelled if point[0] <= low_since])
                return low_since - stopped_at, distance
    return None, None


def power_report(records):
    channels = defaultdict(list)
    for record in records:
        if record.kind != "measurements" or not record.valid:
            continue
        data = record.data
        if data.get("provenance") not in ("measured", "estimated", "simulated"):
            continue
        asset = data.get("asset_id")
        if isinstance(asset, str) and asset:
            channels[(asset, data["provenance"])].append(record)
    reports = []
    for (asset, provenance), rows in channels.items():
        amps = [value for row in rows if (value := number(row.data.get("current_a"))) is not None]
        rpm = [abs(value) for row in rows if (value := number(row.data.get("rpm"))) is not None]
        temp = [value for row in rows if (value := number(row.data.get("temperature_c"))) is not None]
        power = []
        for row in rows:
            volts = number(row.data.get("voltage_v"))
            current = number(row.data.get("current_a"))
            data = {"watts": volts * current} if volts is not None and current is not None else {}
            power.append(replace(row, valid=bool(data), data=data))
        paired = segments(power, "measurements", "watts", 1.0)
        duration = sum(values[-1][0] - values[0][0] for values in paired)
        energy = sum(integrate(values) for values in paired)
        reports.append({
            "asset_id": asset,
            "provenance": provenance,
            "peak_current_a": max(amps, default=None),
            "peak_rpm": max(rpm, default=None),
            "peak_temperature_c": max(temp, default=None),
            "average_power_w": energy / duration if duration else None,
            "energy_wh": energy / 3600 if duration else None,
            "paired_duration_s": duration,
        })
    return reports


def chart(groups, start):
    series = []
    for group in groups:
        if series:
            series.append({"t": group[0][0] - start, "value": None})
        series.extend({"t": time - start, "value": value} for time, value in group)
    if len(series) > SERIES_LIMIT:
        # Select uniformly from the ordered samples, including both endpoints.
        return [series[i * (len(series) - 1) // (SERIES_LIMIT - 1)] for i in range(SERIES_LIMIT)]
    return series


def analyze(records):
    rows = sorted(records, key=lambda record: record.capture_seconds)
    start = rows[0].capture_seconds if rows else 0.0
    speed = segments(rows, "gps", "ground_speed_mps", GPS_GAP_S)
    yaw = segments(rows, "imu", "yaw_rate_dps", IMU_GAP_S)
    speed_values = [value for group in speed for _, value in group]
    rates = [(vb - va) / (tb - ta) for group in speed
             for (ta, va), (tb, vb) in zip(group, group[1:]) if tb - ta >= 0.05]
    stopped_in, stop_distance = stop_result(rows, speed)
    counts = Counter(row.kind for row in rows)
    valid = Counter(row.kind for row in rows if row.valid)
    series = {"speed": chart(speed, start), "yaw": chart(yaw, start)}
    for name, (kind, fields, limit) in GCS_SERIES.items():
        source = next((row.source for row in rows if row.kind == kind and row.valid
                       and any(number(row.data.get(field)) is not None for field in fields)), None)
        if source is None:
            continue
        samples = []
        for row in rows:
            if row.source == source and row.kind == kind:
                value = next((value for field in fields if (value := number(row.data.get(field))) is not None), None)
                samples.append(replace(row, data={name: value}))
        series[name] = chart(segments(samples, kind, name, limit), start)
    return {
        "run_id": rows[0].run_id if rows else None,
        "revision": rows[0].revision if rows else None,
        "duration_s": rows[-1].capture_seconds - start if rows else 0.0,
        "metrics": {
            "peak_speed_mps": max(speed_values, default=None),
            "mean_speed_mps": fmean(speed_values) if speed_values else None,
            "sustained_speed_mps": sustained_speed(speed),
            "peak_acceleration_mps2": max(rates, default=None),
            "peak_deceleration_mps2": max((-rate for rate in rates), default=None),
            "peak_yaw_rate_dps": max((abs(value) for group in yaw for _, value in group), default=None),
            "integrated_sensor_yaw_deg": sum(integrate(group) for group in yaw)
            if any(len(group) > 1 for group in yaw) else None,
            "estimated_stop_time_s": stopped_in,
            "estimated_stop_distance_m": stop_distance,
        },
        "electrical_and_rpm": power_report(rows),
        "quality": {kind: {"valid": valid[kind], "total": count} for kind, count in counts.items()},
        "series": series,
        "method": {
            "speed": "Receiver ground speed. Sustained speed uses continuous 3 s windows.",
            "acceleration": "Estimated from changes in receiver ground speed.",
            "yaw": "ZED sensor positive Z; verify mounting before interpreting as vessel yaw.",
            "stop": "Estimated from the first observed neutral PWM target and 1 s at or below 0.2 m/s.",
            "power": "Integrates paired voltage and current by asset and provenance; gaps over 1 s are excluded.",
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", nargs="+", type=Path,
                        help="JSONL file or run host directory containing a recording")
    args = parser.parse_args()
    reports = []
    try:
        for path in args.recording:
            manifest_path = path / "manifest.json" if path.is_dir() else path.parent / "manifest.json"
            if path.is_dir():
                files = sorted(path.glob("*.jsonl"))
                if len(files) != 1:
                    raise ValueError(f"Expected one recording in {path}, found {len(files)}")
                path = files[0]
            with path.open(encoding="utf-8") as stream:
                report = analyze(read_records(stream))
            if manifest_path.is_file():
                metadata = json.loads(manifest_path.read_text(encoding="utf-8")).get("metadata", {})
                report.update({key: metadata.get(key) for key in ("configuration", "test_type", "simulated")})
            reports.append(report)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(reports[0] if len(reports) == 1 else {"runs": reports}, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
