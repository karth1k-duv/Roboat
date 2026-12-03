"""Write a deterministic synthetic ZED pose stream and an independent gyro stream.

The boat turns counterclockwise across the +/-pi heading wrap at 1.5 m/s.
The visual stream runs at 15 Hz and the gyro at 100 Hz on one declared
clock. Visual tracking is lost for 0.4 s and three frames are dropped
outright. Every record is labeled simulated.
"""

import argparse
from math import cos, pi, sin
from pathlib import Path

from roboat.core.records import Record, write_record
from roboat.localization.pose import CONVENTION, TRACKING_CONTRACT, TRACKING_KIND, wrap_angle

CLOCK = "sim:localization"
BODY_FRAME = "sim_zed_left_camera_flu"
START_SECONDS = 1000.0
YAW_RATE = 0.25
START_YAW = 2.6
SPEED = 1.5


def truth(elapsed):
    yaw = START_YAW + YAW_RATE * elapsed
    radius = SPEED / YAW_RATE
    x = radius * (sin(yaw) - sin(START_YAW))
    y = -radius * (cos(yaw) - cos(START_YAW))
    return x, y, wrap_angle(yaw)


def pose_records(run_id, revision, seconds=6.0):
    common = {
        "contract": TRACKING_CONTRACT, "convention": CONVENTION, "frame": "sim_odom",
        "body_frame": BODY_FRAME, "clock": CLOCK, "time_source": "simulated",
        "imu_id": "sim:zed", "sdk_imu_fusion": True, "area_memory": False,
        "hull_calibrated": False, "simulated": True,
    }
    for sequence in range(int(seconds * 15) + 1):
        if sequence in (40, 41, 42):
            continue  # Frames never recorded.
        elapsed = sequence / 15
        x, y, yaw = truth(elapsed)
        tracking = not 2.0 <= elapsed < 2.4
        data = dict(common, status="OK" if tracking else "SEARCHING", position_valid=tracking,
                    heading_valid=tracking, position_m=None, orientation_xyzw=None, yaw_rad=None,
                    confidence=None)
        if tracking:
            data.update(position_m=[x, y, 0.0], orientation_xyzw=[0.0, 0.0, sin(yaw / 2), cos(yaw / 2)],
                        yaw_rad=yaw, confidence=0.9)
        yield Record(run_id, "sim_zed_pose", sequence, START_SECONDS + elapsed, revision,
                     TRACKING_KIND, tracking, data)


def gyro_records(run_id, revision, seconds=6.0):
    for sequence in range(int(seconds * 100) + 1):
        yield Record(run_id, "sim_independent_imu", sequence, START_SECONDS + sequence / 100, revision,
                     "imu", True, {"yaw_rate_rad_s": YAW_RATE, "clock": CLOCK, "body_frame": BODY_FRAME,
                                   "imu_id": "sim:independent_imu", "calibrated": True,
                                   "simulated": True})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("directory", type=Path)
    parser.add_argument("--run-id", default="localization-sample")
    parser.add_argument("--revision", required=True)
    args = parser.parse_args(argv)
    try:
        args.directory.mkdir(parents=True, exist_ok=True)
        for name, records in (("zed_pose.jsonl", pose_records), ("gyro.jsonl", gyro_records)):
            with (args.directory / name).open("x", encoding="utf-8") as stream:
                for record in records(args.run_id, args.revision):
                    write_record(stream, record)
    except OSError as error:
        parser.error(str(error))
    print(f"Wrote zed_pose.jsonl and gyro.jsonl to {args.directory}.")


if __name__ == "__main__":
    main()
