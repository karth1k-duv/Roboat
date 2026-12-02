"""Optionally publish offline Roboat recordings to a local ROS 2 graph."""

import argparse
from math import cos, isfinite, sin
from pathlib import Path
import time

from roboat.core.records import read_records


PREFIX = "/roboat/sim"


def pose_components(record):
    if record.kind != "course_tick" or not record.valid or not record.data.get("pose_valid"):
        return None
    # Roboat course coordinates are starboard, ahead, clockwise.
    # ROS coordinates are forward, left, counterclockwise.
    yaw = -record.data["heading"]
    return float(record.data["y"]), -float(record.data["x"]), sin(yaw / 2), cos(yaw / 2)


def make_publisher(node):
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Illuminance
    from std_msgs.msg import String

    poses = node.create_publisher(PoseStamped, PREFIX + "/pose", 10)
    light = node.create_publisher(Illuminance, PREFIX + "/illuminance", 10)
    records = node.create_publisher(String, PREFIX + "/record", 10)

    def publish(record):
        records.publish(String(data=record.to_json()))
        stamp = node.get_clock().now().to_msg()
        pose = pose_components(record)
        if pose is not None:
            message = PoseStamped()
            message.header.frame_id = "sim_course"
            message.header.stamp = stamp
            message.pose.position.x, message.pose.position.y = pose[:2]
            message.pose.orientation.z, message.pose.orientation.w = pose[2:]
            poses.publish(message)
        elif record.kind == "illuminance" and record.valid:
            message = Illuminance()
            message.header.frame_id = "sim_light_sensor"
            message.header.stamp = stamp
            message.illuminance = float(record.data["lux"])
            light.publish(message)

    return publish


def replay_timeline(records):
    """Use capture deltas; split a dock recording by device and ESP32 boot."""
    origin = None
    previous = None
    clock = None
    for record in records:
        key = (record.run_id, record.source, record.data.get("boot_id"))
        if origin is None:
            origin = record.capture_seconds
            clock = key
        if key != clock or (previous is not None and record.capture_seconds < previous):
            raise ValueError("Replay one chronological source and boot at a time.")
        previous = record.capture_seconds
        yield record.capture_seconds - origin, record
    if origin is None:
        raise ValueError("Recording is empty.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--speed", type=float, default=1)
    parser.add_argument("--source", help="Source filter for dock recordings")
    parser.add_argument("--boot", help="Boot ID filter for dock recordings")
    parser.add_argument("--dry-run", action="store_true", help="Validate the timeline without ROS installed")
    args = parser.parse_args()
    if not isfinite(args.speed) or args.speed <= 0:
        parser.error("Speed must be finite and positive.")

    try:
        with args.input.open(encoding="utf-8") as stream:
            records = [record for record in read_records(stream)
                       if (args.source is None or record.source == args.source)
                       and (args.boot is None or record.data.get("boot_id") == args.boot)]
        timeline = list(replay_timeline(records))
        if args.dry_run:
            print(f"Validated {len(timeline)} messages over {timeline[-1][0]:.2f} simulated seconds.")
            return
        import rclpy

        rclpy.init(args=[])
        node = rclpy.create_node("roboat_offline_replay")
        try:
            publish = make_publisher(node)
            # Allow discovery before the first sample.
            time.sleep(1)
            start = time.monotonic()
            for elapsed, record in timeline:
                remaining = start + elapsed / args.speed - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                publish(record)
                rclpy.spin_once(node, timeout_sec=0)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    except ImportError:
        parser.error("ROS 2 Jazzy Python packages are unavailable. Source the Jazzy setup or use --dry-run.")
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
