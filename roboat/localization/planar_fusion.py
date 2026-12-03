"""Fuse a ZED pose stream with an optional independent gyro, offline and deterministically.

The filter estimates planar position and yaw in the pose stream's frame.
Position comes only from the current valid visual pose and is never held or
extrapolated. Yaw follows the visual heading. When an independent gyro shares
the pose clock and body frame, the gyro predicts yaw between visual
corrections and bridges short visual dropouts.

GPS is not used. A later version can add GPS as an observation after the
local frame has an explicitly surveyed origin and heading.
"""

import argparse
from dataclasses import asdict, dataclass, fields
import json
from math import isfinite, radians
from pathlib import Path
import sys

from roboat.core.records import Record, read_records, write_record
from roboat.localization.pose import (
    CONVENTION, FUSED_CONTRACT, FUSED_KIND, TRACKING_KIND, finite, tracking_pose, wrap_angle,
)

SOURCE = "planar_fusion"
GYRO_KIND = "imu"


@dataclass(frozen=True)
class FusionConfig:
    """Filter settings. The defaults are placeholders until bench calibration."""

    visual_yaw_std_rad: float = 0.05
    gyro_yaw_rate_noise_rad_s: float = 0.02
    gyro_bias_rad_s: float = 0.0
    max_gyro_gap_s: float = 0.1
    max_prediction_s: float = 1.0
    calibrated: bool = False

    def __post_init__(self):
        for item in fields(self):
            value = getattr(self, item.name)
            if item.name == "calibrated":
                if type(value) is not bool:
                    raise ValueError("calibrated must be a boolean.")
            elif type(value) not in (int, float) or not isfinite(value):
                raise ValueError(f"{item.name} must be a finite number.")
            elif item.name != "gyro_bias_rad_s" and value <= 0:
                raise ValueError(f"{item.name} must be positive.")


@dataclass(frozen=True)
class GyroDeclaration:
    """Explicit identity for gyro records that do not carry it themselves.

    A declaration only fills a missing field. A record that states a
    different clock, body frame, or IMU still fails the check.
    """

    clock: str | None = None
    body_frame: str | None = None
    imu_id: str | None = None


def _single_stream(records, kind, label):
    stream, ignored = [], {}
    for record in records:
        if record.kind == kind:
            stream.append(record)
        else:
            ignored[record.kind] = ignored.get(record.kind, 0) + 1
    if len({record.source for record in stream}) > 1:
        raise ValueError(f"{label} records come from several sources; select one.")
    for previous, record in zip(stream, stream[1:]):
        if record.capture_seconds <= previous.capture_seconds or record.sequence <= previous.sequence:
            raise ValueError(f"{label} sequence {record.sequence} is not after sequence "
                             f"{previous.sequence} in capture time and sequence.")
    return stream, ignored


def _pose_identity(poses):
    identity = None
    for record in poses:
        current = tuple(record.data.get(name) for name in ("frame", "body_frame", "clock"))
        if identity is None:
            identity = current
        elif current != identity:
            raise ValueError(f"Pose sequence {record.sequence} changes frame, body frame, or clock.")
    return identity


def _gyro_identity(record, declaration):
    data = record.data
    serial = data.get("serial_number")
    derived_imu = f"zed:{serial}" if type(serial) is int else None
    return (data.get("clock", declaration.clock),
            data.get("body_frame", declaration.body_frame),
            data.get("imu_id", derived_imu or declaration.imu_id))


def _gyro_rate(record):
    """Return yaw rate in rad/s, or None when the sample is unusable."""
    if not record.valid or record.data.get("calibrated") is False:
        return None
    try:
        if "yaw_rate_rad_s" in record.data:
            return finite(record.data["yaw_rate_rad_s"], "yaw_rate_rad_s")
        return radians(finite(record.data.get("yaw_rate_dps"), "yaw_rate_dps"))
    except ValueError:
        return None


def check_gyro(poses, gyros, declaration):
    """Reject gyro input that is not same-clock, same-frame, and independent."""
    if not poses or not gyros:
        return
    frame, body_frame, clock = _pose_identity(poses)
    sdk_fused = {record.data.get("sdk_imu_fusion", True) is not False for record in poses}
    pose_imus = {record.data.get("imu_id") for record in poses}
    for record in gyros:
        gyro_clock, gyro_frame, imu_id = _gyro_identity(record, declaration)
        where = f"Gyro sequence {record.sequence}"
        if gyro_clock != clock:
            raise ValueError(f"{where} clock {gyro_clock!r} is not pose clock {clock!r}. "
                             "Declare a common clock only if both streams share one.")
        if gyro_frame != body_frame:
            raise ValueError(f"{where} body frame {gyro_frame!r} is not pose body frame "
                             f"{body_frame!r}. Declare it only after checking axis alignment.")
        if not isinstance(imu_id, str) or not imu_id.strip():
            raise ValueError(f"{where} has no IMU identity, so independence is unknown.")
        if True in sdk_fused and (imu_id in pose_imus or None in pose_imus):
            raise ValueError(f"{where} IMU {imu_id!r} may already be fused into the visual pose. "
                             "Use an independent IMU or record visual-only tracking.")


def _provenance(record):
    return {"run_id": record.run_id, "source": record.source, "sequence": record.sequence,
            "capture_seconds": record.capture_seconds, "revision": record.revision}


class PlanarFilter:
    """One-state yaw filter with gyro prediction and visual correction."""

    def __init__(self, config, use_gyro):
        self.config = config
        self.use_gyro = use_gyro
        self.yaw = self.variance = self.time = self.corrected = None
        self.continuous = False
        self.gyro = None  # (capture_seconds, rate, record)
        self.gyro_used = None

    def advance(self, to_time):
        if self.yaw is None or not self.continuous:
            return
        if self.gyro is None or to_time - self.gyro[0] > self.config.max_gyro_gap_s:
            self.continuous = False
            return
        dt = to_time - self.time
        if dt > 0:
            self.yaw = wrap_angle(self.yaw + (self.gyro[1] - self.config.gyro_bias_rad_s) * dt)
            self.variance += self.config.gyro_yaw_rate_noise_rad_s ** 2 * dt
            self.time = to_time
            self.gyro_used = self.gyro[2]

    def gyro_sample(self, record, rate):
        self.advance(record.capture_seconds)
        if rate is not None:
            self.gyro = (record.capture_seconds, rate, record)

    def visual(self, time, yaw):
        """Return (yaw or None, heading_source)."""
        if not self.use_gyro:
            return (wrap_angle(yaw), "visual") if yaw is not None else (None, "none")
        self.advance(time)
        noise = self.config.visual_yaw_std_rad ** 2
        if yaw is not None:
            if self.yaw is None or not self.continuous:
                self.yaw, self.variance, source = wrap_angle(yaw), noise, "visual"
                self.continuous, self.gyro_used = True, None
            else:
                gain = self.variance / (self.variance + noise)
                self.yaw = wrap_angle(self.yaw + gain * wrap_angle(yaw - self.yaw))
                self.variance *= 1 - gain
                source = "visual_gyro"
            self.time = self.corrected = time
            return self.yaw, source
        if (self.yaw is not None and self.continuous
                and time - self.corrected <= self.config.max_prediction_s):
            return self.yaw, "gyro_prediction"
        return None, "none"


def fuse(pose_records, gyro_records=(), *, revision, config=FusionConfig(),
         declaration=GyroDeclaration(), summary=None):
    """Yield planar_pose records, one per pose_tracking record."""
    poses, ignored = _single_stream(pose_records, TRACKING_KIND, "Pose")
    if not poses:
        raise ValueError("No pose_tracking records to fuse.")
    gyros, gyro_ignored = _single_stream(gyro_records, GYRO_KIND, "Gyro")
    for kind, count in gyro_ignored.items():
        ignored[kind] = ignored.get(kind, 0) + count
    frame, body_frame, clock = _pose_identity(poses)
    check_gyro(poses, gyros, declaration)
    use_gyro = bool(gyros)
    state = PlanarFilter(config, use_gyro)
    stats = {"poses": len(poses), "gyro_samples": len(gyros), "ignored": ignored,
             "pose_sequence_gaps": 0, "outputs": 0, "valid_outputs": 0, "heading_sources": {}}

    # Gyro samples at the same instant are applied before the visual update.
    events = sorted([(record.capture_seconds, 0, index, record) for index, record in enumerate(gyros)]
                    + [(record.capture_seconds, 1, index, record) for index, record in enumerate(poses)],
                    key=lambda event: event[:3])
    previous_pose = None
    for capture, is_pose, _, record in events:
        if not is_pose:
            state.gyro_sample(record, _gyro_rate(record))
            continue
        try:
            position, _, visual_yaw = tracking_pose(record)
        except ValueError as error:
            raise ValueError(f"Pose sequence {record.sequence}: {error}") from error
        if previous_pose is not None and record.sequence != previous_pose.sequence + 1:
            stats["pose_sequence_gaps"] += 1
        previous_pose = record
        yaw, heading_source = state.visual(capture, visual_yaw)
        position_valid, heading_valid = position is not None, yaw is not None
        gyro_record = state.gyro_used if heading_source in ("visual_gyro", "gyro_prediction") else None
        data = {
            "contract": FUSED_CONTRACT, "convention": CONVENTION,
            "frame": frame, "body_frame": body_frame, "clock": clock,
            "time_source": record.data.get("time_source"),
            "position_m": list(position[:2]) if position_valid else None,
            "yaw_rad": yaw, "position_valid": position_valid, "heading_valid": heading_valid,
            "heading_source": heading_source, "mode": "visual_gyro" if use_gyro else "visual_only",
            "fused": gyro_record is not None,
            "visual_status": record.data.get("status"),
            "visual_confidence": record.data.get("confidence"),
            "hull_calibrated": record.data.get("hull_calibrated") is True,
            "gps": "not_used",
            "provenance": {
                "pose": _provenance(record),
                "gyro": _provenance(gyro_record) if gyro_record is not None else None,
                "gyro_declaration": {key: value for key, value in asdict(declaration).items()
                                     if value is not None},
                "parameters": asdict(config),
            },
        }
        output = Record(record.run_id, SOURCE, stats["outputs"], capture, revision, FUSED_KIND,
                        position_valid and heading_valid, data)
        stats["outputs"] += 1
        stats["valid_outputs"] += output.valid
        stats["heading_sources"][heading_source] = stats["heading_sources"].get(heading_source, 0) + 1
        yield output
    if summary is not None:
        summary.update(stats)


def _load(path, source):
    with path.open(encoding="utf-8") as stream:
        return [record for record in read_records(stream) if source is None or record.source == source]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("pose", type=Path, help="JSONL with pose_tracking records")
    parser.add_argument("output", type=Path, help="New JSONL file to create")
    parser.add_argument("--revision", required=True, help="Revision of this fusion software")
    parser.add_argument("--gyro", type=Path, help="JSONL with imu records from an independent gyro")
    parser.add_argument("--pose-source", help="Select one pose source")
    parser.add_argument("--gyro-source", help="Select one gyro source")
    parser.add_argument("--gyro-clock", help="Declare the clock of gyro records that omit it")
    parser.add_argument("--gyro-body-frame", help="Declare the body frame of gyro records that omit it")
    parser.add_argument("--gyro-imu-id", help="Declare the IMU identity of gyro records that omit it")
    parser.add_argument("--config", type=Path, help="JSON object with FusionConfig fields")
    args = parser.parse_args(argv)
    if args.gyro is None and any((args.gyro_source, args.gyro_clock, args.gyro_body_frame,
                                  args.gyro_imu_id)):
        parser.error("Gyro options require --gyro.")
    summary = {}
    try:
        config = FusionConfig(**json.loads(args.config.read_text(encoding="utf-8"))) if args.config \
            else FusionConfig()
        declaration = GyroDeclaration(args.gyro_clock, args.gyro_body_frame, args.gyro_imu_id)
        poses = _load(args.pose, args.pose_source)
        gyros = _load(args.gyro, args.gyro_source) if args.gyro else []
        # Validate everything before creating the output file.
        outputs = list(fuse(poses, gyros, revision=args.revision, config=config,
                            declaration=declaration, summary=summary))
        with args.output.open("x", encoding="utf-8") as stream:
            for record in outputs:
                write_record(stream, record)
    except (OSError, ValueError, TypeError) as error:
        parser.exit(2, f"{parser.prog}: error: {error}\n")
    print(json.dumps(summary, sort_keys=True), file=sys.stderr)


if __name__ == "__main__":
    main()
