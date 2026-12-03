"""Offline receiver signal trace analysis from a logic-analyzer CSV export.

Reads a CSV file that was already captured. This module never opens a serial
port, GPIO, analyzer, or board pin and never produces motor or ESC output.

Examples:
  python -m roboat.propulsion.receiver_trace analyze trace.csv --run-id bench-01 --revision abc1234
  python -m roboat.propulsion.receiver_trace analyze trace.csv --run-id bench-01 --revision abc1234 \
      --tx-off-at 12.5 --label "Channel 0=receiver CH1, side unverified"
  python -m roboat.propulsion.receiver_trace synthesize synthetic.csv --width-us W --period-us P --duration-s D

The report states what the trace shows: pulse widths, periods, polarity, and
what happened after the operator-marked transmitter-off time. It has no built-in
pulse, neutral, frequency, or failsafe thresholds. Optional --expect-* ranges
come from the operator and are labeled that way. Files made with `synthesize`
carry a SYNTHETIC marker, and their reports are flagged as synthetic.
"""

import argparse
import csv
import hashlib
import io
import json
from math import isfinite
from pathlib import Path
from statistics import median
import sys

from roboat.core.records import Record

KIND = "receiver_signal_trace"
SYNTHETIC_MARKER = "SYNTHETIC"
TIME_SCALE = {"s": 1.0, "ms": 1e-3, "us": 1e-6}
SIDE_IDENTITY = "unverified"


def parse_trace(text, time_column=None, channels=None, time_unit="s"):
    """Parse a digital CSV into time (seconds) and 0/1 levels per channel.

    Lines starting with '#' or ';' are comments. A comment containing SYNTHETIC
    marks the trace synthetic. Rows may be transitions only or every sample.
    """
    if time_unit not in TIME_SCALE:
        raise ValueError(f"Time unit must be one of {', '.join(TIME_SCALE)}.")
    scale = TIME_SCALE[time_unit]
    synthetic = False
    data_lines = []
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        if stripped[0] in "#;":
            synthetic = synthetic or SYNTHETIC_MARKER in stripped.upper()
            continue
        data_lines.append(line)
    rows = list(csv.reader(data_lines))
    if len(rows) < 3:
        raise ValueError("Trace needs a header and at least two data rows.")
    header = [name.strip() for name in rows[0]]
    if len(set(header)) != len(header):
        raise ValueError("CSV header has duplicate column names.")
    time_name = time_column or header[0]
    if time_name not in header:
        raise ValueError(f"Time column {time_name!r} is not in the header.")
    names = channels or [name for name in header if name != time_name]
    missing = [name for name in names if name not in header]
    if missing or not names:
        raise ValueError(f"Channel columns not found: {', '.join(missing) or 'none given'}.")
    if time_name in names:
        raise ValueError("The time column cannot also be a channel.")
    time_index = header.index(time_name)
    indexes = [header.index(name) for name in names]
    times = []
    levels = {name: [] for name in names}
    for number, row in enumerate(rows[1:], start=2):
        if len(row) != len(header):
            raise ValueError(f"Data row {number} has {len(row)} columns; expected {len(header)}.")
        try:
            moment = float(row[time_index]) * scale
        except ValueError:
            raise ValueError(f"Data row {number} has a non-numeric time.") from None
        if not isfinite(moment):
            raise ValueError(f"Data row {number} has a non-finite time.")
        if times and moment < times[-1]:
            raise ValueError(f"Data row {number} moves backwards in time.")
        times.append(moment)
        for name, index in zip(names, indexes):
            value = row[index].strip()
            if value not in ("0", "1"):
                raise ValueError(f"Data row {number}, column {name!r} must be 0 or 1.")
            levels[name].append(int(value))
    if times[-1] <= times[0]:
        raise ValueError("Trace must span a positive duration.")
    return {"times": times, "levels": levels, "synthetic": synthetic,
            "time_column": time_name, "channels": names}


def _stats(values):
    if not values:
        return None
    return {"count": len(values), "min": round(min(values), 3),
            "median": round(median(values), 3), "max": round(max(values), 3)}


def _transitions(times, levels):
    """Return (time, new_level) for each level change, after the initial level."""
    edges = []
    for moment, level, previous in zip(times[1:], levels[1:], levels):
        if level != previous:
            edges.append((moment, level))
    return edges


def _in_range(stats, bounds):
    if bounds is None:
        return "not_evaluated"
    if stats is None:
        return "no_pulses"
    low, high = bounds
    return "within" if low <= stats["min"] and stats["max"] <= high else "outside"


def analyze_channel(times, levels, tx_off_seconds=None, expect_width_us=None, expect_period_us=None):
    """Describe one digital channel without assuming any receiver or ESC behavior."""
    start, end = times[0], times[-1]
    edges = _transitions(times, levels)
    high_seconds = 0.0
    for (moment, level), following in zip(zip(times, levels), times[1:]):
        if level:
            high_seconds += following - moment
    high_fraction = high_seconds / (end - start)
    report = {
        "trace_start_seconds": start, "trace_end_seconds": end,
        "initial_level": levels[0], "final_level": levels[-1],
        "transition_count": len(edges), "high_fraction": round(high_fraction, 6),
    }
    if not edges:
        report.update(polarity="unknown", observation=f"constant_{'high' if levels[0] else 'low'}",
                      pulse_width_us=None, period_us=None, frequency_hz=None)
        pulses = []
    else:
        # Idle is the level the line spends most time at; pulses are the other level.
        idle = 1 if high_fraction > 0.5 else 0
        report["polarity"] = "active_low" if idle else "active_high"
        report["polarity_basis"] = "inferred from the level held for most of the trace"
        pulses = []
        opened = None
        for moment, level in edges:
            if level != idle:
                opened = moment
            elif opened is not None:
                pulses.append((opened, moment))
                opened = None
        widths = [(stop - begin) * 1e6 for begin, stop in pulses]
        periods = [(b[0] - a[0]) * 1e6 for a, b in zip(pulses, pulses[1:])]
        report["observation"] = "pulses" if pulses else "edges_without_complete_pulse"
        report["pulse_width_us"] = _stats(widths)
        report["period_us"] = _stats(periods)
        report["frequency_hz"] = round(1e6 / report["period_us"]["median"], 3) if periods else None
    report["expected_width_check"] = _in_range(report["pulse_width_us"], expect_width_us)
    report["expected_period_check"] = _in_range(report["period_us"], expect_period_us)
    if tx_off_seconds is not None:
        report["transmitter_off"] = _after_loss(pulses, levels[-1], start, end, tx_off_seconds)
    return report


def _after_loss(pulses, final_level, start, end, tx_off):
    if not start < tx_off < end:
        raise ValueError("Transmitter-off time must fall inside the trace.")
    before = [p for p in pulses if p[0] < tx_off]
    after = [p for p in pulses if p[0] >= tx_off]

    def widths(group):
        return _stats([(stop - begin) * 1e6 for begin, stop in group])

    def periods(group):
        return _stats([(b[0] - a[0]) * 1e6 for a, b in zip(group, group[1:])])

    result = {
        "marked_at_seconds": tx_off, "marker_source": "operator",
        "observed_after_seconds": round(end - tx_off, 6),
        "before": {"pulse_width_us": widths(before), "period_us": periods(before)},
        "after": {"pulse_width_us": widths(after), "period_us": periods(after)},
        "final_level": final_level,
    }
    if after:
        result["observation"] = "pulses_continued"
        if before:
            result["median_width_change_us"] = round(
                result["after"]["pulse_width_us"]["median"] - result["before"]["pulse_width_us"]["median"], 3)
        result["last_pulse_end_after_marker_seconds"] = round(after[-1][1] - tx_off, 6)
    else:
        result["observation"] = "no_pulses_after_marker"
        result["last_pulse_end_after_marker_seconds"] = (
            round(before[-1][1] - tx_off, 6) if before else None)
    return result


def _bounds(values, name):
    if values is None:
        return None
    low, high = values
    if not (isfinite(low) and isfinite(high)) or low < 0 or high < low:
        raise ValueError(f"{name} must be finite, nonnegative, and ordered MIN MAX.")
    return (low, high)


def analyze_file(path, run_id, revision, *, time_column=None, channels=None, time_unit="s",
                 tx_off_at=None, labels=None, expect_width_us=None, expect_period_us=None,
                 capture_seconds=0.0):
    """Return one Record per channel for a supplied trace file."""
    raw = Path(path).read_bytes()
    trace = parse_trace(raw.decode("utf-8-sig"), time_column, channels, time_unit)
    labels = labels or {}
    unknown = set(labels) - set(trace["channels"])
    if unknown:
        raise ValueError(f"Labels name unknown channels: {', '.join(sorted(unknown))}.")
    tx_off = None if tx_off_at is None else tx_off_at * TIME_SCALE[time_unit]
    width_bounds = _bounds(expect_width_us, "Expected width")
    period_bounds = _bounds(expect_period_us, "Expected period")
    times = trace["times"]
    gaps = [b - a for a, b in zip(times, times[1:]) if b > a]
    records = []
    for sequence, name in enumerate(trace["channels"]):
        data = {
            "evidence": "synthetic" if trace["synthetic"] else "supplied_trace",
            "hardware_evidence": not trace["synthetic"],
            "file": Path(path).name, "sha256": hashlib.sha256(raw).hexdigest(),
            "channel": name, "label": labels.get(name), "side_identity": SIDE_IDENTITY,
            "time_column": trace["time_column"], "time_unit": time_unit,
            "smallest_row_interval_us": round(min(gaps) * 1e6, 3),
            "capture_time_source": "operator" if capture_seconds else "unrecorded",
            "thresholds": {"width_us": width_bounds, "period_us": period_bounds,
                           "source": "operator" if width_bounds or period_bounds else None},
            **analyze_channel(times, trace["levels"][name], tx_off, width_bounds, period_bounds),
        }
        records.append(Record(run_id, f"logic-analyzer:{name}", sequence, float(capture_seconds),
                              revision, KIND, True, data))
    return records


def synthesize(width_us, period_us, duration_s, stop_at_s=None):
    """Return a SYNTHETIC transition CSV; every timing value comes from the caller."""
    if not all(isfinite(v) and v > 0 for v in (width_us, period_us, duration_s)):
        raise ValueError("Width, period, and duration must be finite and positive.")
    if width_us >= period_us:
        raise ValueError("Width must be shorter than the period.")
    if stop_at_s is not None and not (isfinite(stop_at_s) and 0 < stop_at_s < duration_s):
        raise ValueError("Stop time must fall inside the duration.")
    out = io.StringIO()
    out.write("# SYNTHETIC trace from roboat.propulsion.receiver_trace; not hardware evidence.\n")
    out.write("Time [s],Channel 0\n0,0\n")
    width, period = width_us * 1e-6, period_us * 1e-6
    begin = period / 2
    limit = duration_s if stop_at_s is None else stop_at_s
    while begin + width < limit:
        out.write(f"{begin:.9f},1\n{begin + width:.9f},0\n")
        begin += period
    out.write(f"{duration_s:.9f},0\n")
    return out.getvalue()


def _label(text):
    name, separator, value = text.partition("=")
    if not separator or not name.strip() or not value.strip():
        raise argparse.ArgumentTypeError("Use CHANNEL=TEXT.")
    return name.strip(), value.strip()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    analyze = commands.add_parser("analyze", help="report pulses in a supplied CSV trace")
    analyze.add_argument("csv")
    analyze.add_argument("--run-id", required=True)
    analyze.add_argument("--revision", required=True, help="software revision recorded with the report")
    analyze.add_argument("--time-column", help="defaults to the first column")
    analyze.add_argument("--channel", action="append", help="channel column; repeat; defaults to all others")
    analyze.add_argument("--time-unit", choices=sorted(TIME_SCALE), default="s")
    analyze.add_argument("--tx-off-at", type=float, help="operator-marked transmitter-off time, in --time-unit")
    analyze.add_argument("--label", action="append", type=_label, default=[], help="CHANNEL=TEXT")
    analyze.add_argument("--expect-width-us", type=float, nargs=2, metavar=("MIN", "MAX"))
    analyze.add_argument("--expect-period-us", type=float, nargs=2, metavar=("MIN", "MAX"))
    analyze.add_argument("--capture-seconds", type=float, default=0.0, help="capture epoch seconds, if known")
    analyze.add_argument("--output", help="write JSON Lines here instead of standard output")
    make = commands.add_parser("synthesize", help="write a SYNTHETIC test trace (not hardware evidence)")
    make.add_argument("output")
    make.add_argument("--width-us", type=float, required=True)
    make.add_argument("--period-us", type=float, required=True)
    make.add_argument("--duration-s", type=float, required=True)
    make.add_argument("--stop-at-s", type=float, help="stop pulsing here and hold low")
    args = parser.parse_args(argv)
    try:
        if args.command == "synthesize":
            Path(args.output).write_text(
                synthesize(args.width_us, args.period_us, args.duration_s, args.stop_at_s), encoding="utf-8")
            return 0
        if not isfinite(args.capture_seconds) or args.capture_seconds < 0:
            raise ValueError("Capture seconds must be finite and nonnegative.")
        records = analyze_file(
            args.csv, args.run_id, args.revision, time_column=args.time_column, channels=args.channel,
            time_unit=args.time_unit, tx_off_at=args.tx_off_at, labels=dict(args.label),
            expect_width_us=args.expect_width_us, expect_period_us=args.expect_period_us,
            capture_seconds=args.capture_seconds)
        lines = "".join(record.to_json() + "\n" for record in records)
        if args.output:
            Path(args.output).write_text(lines, encoding="utf-8")
        else:
            sys.stdout.write(lines)
        return 0
    except (OSError, UnicodeDecodeError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    sys.exit(main())
