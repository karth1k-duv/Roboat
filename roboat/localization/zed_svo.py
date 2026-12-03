"""Record ZED SDK positional tracking from an offline SVO file.

The SDK is imported only when this command runs. The producer opens a
recorded SVO, never a live camera, and asks for meters with the SDK's
RIGHT_HANDED_Z_UP_X_FWD coordinate system, which matches ROS REP 103 axes.

The pose describes the ZED's reference point (the left camera) relative to
the tracking origin where the SVO starts. It is not yet a hull pose. Spatial
memory (area memory) is disabled, so this output is visual or
visual-inertial odometry without loop closure or relocalization.

Official API: https://www.stereolabs.com/docs/api/python/classpyzed_1_1sl_1_1Camera.html
"""

import argparse
from math import isfinite
from pathlib import Path
import sys

from roboat.core.records import Record, write_record
from roboat.localization.pose import (
    CONVENTION, TRACKING_CONTRACT, TRACKING_KIND, yaw_from_quaternion,
)

FRAME = "zed_odom"
BODY_FRAME = "zed_left_camera_flu"
MAX_CONSECUTIVE_GRAB_FAILURES = 30


class ZedSvoError(RuntimeError):
    pass


def _read(obj, name):
    """Read a pyzed attribute that some releases expose as a method."""
    value = getattr(obj, name)
    return value() if callable(value) else value


def _name(value):
    return str(getattr(value, "name", value)).rsplit(".", 1)[-1]


def iter_svo_poses(svo_path, *, imu_fusion=True, max_frames=None, sl=None):
    """Yield (capture_seconds, valid, data) for each grabbed SVO frame.

    Raises ZedSvoError if the SDK is missing, the file cannot be opened, or
    tracking cannot start. The camera is always closed.
    """
    if sl is None:
        try:
            import pyzed.sl as sl
        except (ImportError, OSError) as error:
            raise ZedSvoError("ZED SDK Python package pyzed is unavailable.") from error
    path = Path(svo_path)
    if not path.is_file():
        raise ZedSvoError(f"SVO file not found: {path}")

    camera = sl.Camera()
    tracking_enabled = False
    try:
        init = sl.InitParameters()
        init.set_from_svo_file(str(path))
        init.svo_real_time_mode = False
        init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
        init.coordinate_units = sl.UNIT.METER
        result = camera.open(init)
        if result != sl.ERROR_CODE.SUCCESS:
            raise ZedSvoError(f"Could not open SVO: {_name(result)}")

        info = camera.get_camera_information()
        serial = int(info.serial_number)
        tracking = sl.PositionalTrackingParameters()
        tracking.enable_imu_fusion = bool(imu_fusion)
        tracking.enable_area_memory = False
        result = camera.enable_positional_tracking(tracking)
        if result != sl.ERROR_CODE.SUCCESS:
            raise ZedSvoError(f"Could not enable positional tracking: {_name(result)}")
        tracking_enabled = True

        common = {
            "contract": TRACKING_CONTRACT, "convention": CONVENTION,
            "frame": FRAME, "body_frame": BODY_FRAME,
            "clock": f"zed:{serial}:sdk", "time_source": "zed_svo_pose_timestamp",
            "camera_serial": serial, "imu_id": f"zed:{serial}",
            "sdk_imu_fusion": bool(imu_fusion), "area_memory": False,
            "hull_calibrated": False, "input": {"type": "svo", "name": path.name},
        }
        runtime = sl.RuntimeParameters()
        pose = sl.Pose()
        failures = frames = 0
        last_ns = None
        while max_frames is None or frames < max_frames:
            result = camera.grab(runtime)
            if result == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                return
            if result != sl.ERROR_CODE.SUCCESS:
                failures += 1
                if failures >= MAX_CONSECUTIVE_GRAB_FAILURES:
                    raise ZedSvoError(f"Stopped after {failures} failed grabs: {_name(result)}")
                continue
            failures = 0
            frames += 1
            state = camera.get_position(pose, sl.REFERENCE_FRAME.WORLD)
            stamp_ns = int(_read(pose, "timestamp").get_nanoseconds())
            if stamp_ns <= 0 or (last_ns is not None and stamp_ns <= last_ns):
                # A repeated or missing timestamp cannot be ordered; drop it.
                continue
            last_ns = stamp_ns
            yield stamp_ns / 1e9, *_pose_payload(sl, pose, state, common)
    finally:
        if tracking_enabled:
            camera.disable_positional_tracking()
        camera.close()


def _pose_payload(sl, pose, state, common):
    status = _name(state)
    data = dict(common, status=status, position_m=None, orientation_xyzw=None, yaw_rad=None,
                position_valid=False, heading_valid=False, confidence=None)
    if state != sl.POSITIONAL_TRACKING_STATE.OK or not _read(pose, "valid"):
        return False, data
    position = [float(value) for value in pose.get_translation(sl.Translation()).get()]
    orientation = [float(value) for value in pose.get_orientation(sl.Orientation()).get()]
    norm = sum(value * value for value in orientation) ** 0.5 if len(orientation) == 4 else 0
    if (len(position) != 3 or not all(isfinite(value) for value in position + orientation)
            or not isfinite(norm) or abs(norm - 1) > 1e-3):
        data["status"] = "invalid_pose_values"
        return False, data
    orientation = [value / norm for value in orientation]
    confidence = _read(pose, "pose_confidence")
    data.update(
        position_m=position, orientation_xyzw=orientation,
        yaw_rad=yaw_from_quaternion(*orientation), position_valid=True, heading_valid=True,
        # The SDK reports 0-100. Keep it as a 0-1 fraction when it is usable.
        confidence=(float(confidence) / 100
                    if type(confidence) in (int, float) and 0 <= confidence <= 100 else None),
    )
    return True, data


def svo_records(svo_path, run_id, revision, **options):
    for sequence, (capture, valid, data) in enumerate(iter_svo_poses(svo_path, **options)):
        yield Record(run_id, f"zed_pose:{data['camera_serial']}", sequence, capture, revision,
                     TRACKING_KIND, valid, data)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("svo", type=Path, help="Recorded .svo or .svo2 file")
    parser.add_argument("output", type=Path, help="New JSONL file to create")
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--no-imu-fusion", action="store_true",
                        help="Track visually only, so the ZED IMU stays independent")
    parser.add_argument("--max-frames", type=int)
    args = parser.parse_args(argv)
    if args.max_frames is not None and args.max_frames <= 0:
        parser.error("--max-frames must be positive.")
    counts = [0, 0]
    created = False
    try:
        with args.output.open("x", encoding="utf-8") as stream:
            created = True
            for record in svo_records(args.svo, args.run_id, args.revision,
                                      imu_fusion=not args.no_imu_fusion, max_frames=args.max_frames):
                write_record(stream, record)
                counts[record.valid] += 1
    except (ZedSvoError, OSError) as error:
        if created and not sum(counts):
            args.output.unlink(missing_ok=True)
        parser.exit(2, f"{parser.prog}: error: {error}\n")
    print(f"Wrote {sum(counts)} pose records ({counts[1]} valid) to {args.output}.", file=sys.stderr)


if __name__ == "__main__":
    main()
