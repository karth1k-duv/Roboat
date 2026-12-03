"""Optionally publish offline Roboat recordings to a local ROS 2 graph."""

import argparse
from math import cos, isfinite, sin
from pathlib import Path
import time

from roboat.core.records import read_records
from roboat.localization.pose import (
    FUSED_KIND, TRACKING_KIND, fused_pose, tracking_pose, yaw_quaternion,
)


PREFIX = "/roboat/sim"
RECORD, POSE, LIGHT = "record", "pose", "illuminance"
ZED_POSE, FUSED_POSE = "zed_pose", "fused_pose"
TOPICS = (RECORD, POSE, LIGHT, ZED_POSE, FUSED_POSE)


def finite_value(value, label):
    if type(value) in (int, float):
        try:
            number = float(value)
        except OverflowError:
            pass
        else:
            if isfinite(number):
                return number
    raise ValueError(f"{label} must be a finite number.")


def pose_components(record):
    if record.kind not in ("course_tick", "gate_tick") or not record.valid:
        return None
    if record.kind == "course_tick":
        pose_valid = record.data.get("pose_valid")
        if type(pose_valid) is not bool:
            raise ValueError("pose_valid must be a boolean.")
        if not pose_valid:
            return None
    # Roboat course coordinates are starboard, ahead, clockwise.
    # ROS coordinates are forward, left, counterclockwise.
    yaw = -finite_value(record.data.get("heading"), "heading")
    return (finite_value(record.data.get("y"), "y"), -finite_value(record.data.get("x"), "x"),
            sin(yaw / 2), cos(yaw / 2))


def localization_components(record):
    """Return (frame_id, position, orientation) for a fully valid pose, else None."""
    if record.kind == TRACKING_KIND:
        position, orientation, _ = tracking_pose(record)
        if position is None or orientation is None:
            return None
        return record.data["frame"], position, orientation
    if record.kind == FUSED_KIND:
        pose = fused_pose(record)
        if pose is None:
            return None
        # Planar estimate: zero height and a yaw-only rotation.
        return record.data["frame"], (pose[0], pose[1], 0.0), yaw_quaternion(pose[2])
    return None


def make_publisher(node):
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Illuminance
    from std_msgs.msg import String

    publishers = {
        RECORD: node.create_publisher(String, f"{PREFIX}/{RECORD}", 10),
        POSE: node.create_publisher(PoseStamped, f"{PREFIX}/{POSE}", 10),
        LIGHT: node.create_publisher(Illuminance, f"{PREFIX}/{LIGHT}", 10),
        ZED_POSE: node.create_publisher(PoseStamped, f"{PREFIX}/{ZED_POSE}", 10),
        FUSED_POSE: node.create_publisher(PoseStamped, f"{PREFIX}/{FUSED_POSE}", 10),
    }

    def publish(record, topic, value):
        publishers[RECORD].publish(String(data=record.to_json()))
        if topic == POSE:
            message = PoseStamped()
            message.header.frame_id = "sim_course"
            message.header.stamp = node.get_clock().now().to_msg()
            message.pose.position.x, message.pose.position.y = value[:2]
            message.pose.orientation.z, message.pose.orientation.w = value[2:]
            publishers[POSE].publish(message)
        elif topic == LIGHT:
            message = Illuminance()
            message.header.frame_id = "sim_light_sensor"
            message.header.stamp = node.get_clock().now().to_msg()
            message.illuminance = value
            publishers[LIGHT].publish(message)
        elif topic in (ZED_POSE, FUSED_POSE):
            frame, position, orientation = value
            message = PoseStamped()
            message.header.frame_id = frame
            # Playback time, like the other typed topics. Capture time is in the JSON record.
            message.header.stamp = node.get_clock().now().to_msg()
            point, rotation = message.pose.position, message.pose.orientation
            point.x, point.y, point.z = position
            rotation.x, rotation.y, rotation.z, rotation.w = orientation
            publishers[topic].publish(message)

    return publishers, publish


def replay_timeline(records):
    """Replay one clock at a time, with delayed dock samples in capture order."""
    records = list(records)
    if not records:
        raise ValueError("Recording is empty.")

    def clock(record):
        return record.run_id, record.source, record.data.get("boot_id")

    first_clock = clock(records[0])
    if any(clock(record) != first_clock for record in records):
        raise ValueError("Replay one chronological source and boot at a time.")
    dock_log = all(record.kind == LIGHT for record in records)
    if dock_log:
        records.sort(key=lambda record: record.sequence)
    origin = previous_time = records[0].capture_seconds
    previous_sequence = None
    for record in records:
        if dock_log and record.sequence == previous_sequence:
            raise ValueError(f"Duplicate illuminance sequence {record.sequence}.")
        if record.capture_seconds < previous_time:
            raise ValueError("Replay one chronological source and boot at a time.")
        previous_time, previous_sequence = record.capture_seconds, record.sequence
        yield record.capture_seconds - origin, record


def prepare_frames(records, speed):
    """Validate every typed payload before sending any ROS messages."""
    for elapsed, record in replay_timeline(records):
        try:
            delay = finite_value(elapsed / speed, "Scaled replay time")
            pose = pose_components(record)
            localization = localization_components(record)
            if pose is not None:
                yield delay, record, POSE, pose
            elif localization is not None:
                yield delay, record, ZED_POSE if record.kind == TRACKING_KIND else FUSED_POSE, localization
            elif record.kind == LIGHT and record.valid:
                lux = finite_value(record.data.get("lux"), "lux")
                if lux < 0:
                    raise ValueError("lux must be nonnegative.")
                yield delay, record, LIGHT, lux
            else:
                yield delay, record, None, None
        except (ValueError, OverflowError) as error:
            raise ValueError(f"{record.kind} sequence {record.sequence}: {error}") from error


def publish_frames(frames, wait_seconds, wait_topics):
    import rclpy
    from rclpy.duration import Duration
    from rclpy.signals import SignalHandlerOptions

    # Let Python handle Ctrl+C and release ROS resources in the finally block.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = rclpy.create_node("roboat_offline_replay", enable_rosout=False,
                                 start_parameter_services=False)
        publishers, publish = make_publisher(node)
        if wait_seconds is None:
            # Preserve the default discovery grace for interactive use.
            time.sleep(1)
        else:
            deadline = time.monotonic() + wait_seconds
            pending = [name for name in wait_topics if not publishers[name].get_subscription_count()]
            while pending and time.monotonic() < deadline:
                time.sleep(0.02)
                pending = [name for name in wait_topics if not publishers[name].get_subscription_count()]
            if pending:
                raise ValueError("No matched subscribers on " + ", ".join(
                    publishers[name].topic_name for name in pending
                ) + ".")

        start = time.monotonic()
        for delay, record, topic, value in frames:
            remaining = start + delay - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            publish(record, topic, value)

        # Keep the node alive until matched reliable subscribers acknowledge the tail.
        for publisher in publishers.values():
            if publisher.get_subscription_count() and not publisher.wait_for_all_acked(Duration(seconds=2)):
                raise ValueError(f"Timed out waiting for acknowledgments on {publisher.topic_name}.")
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--speed", type=float, default=1)
    parser.add_argument("--source", help="Source filter for dock recordings")
    parser.add_argument("--boot", help="Boot ID filter for dock recordings")
    parser.add_argument("--wait-for-subscriber", type=float, metavar="SECONDS",
                        help="Wait for discovery instead of starting after one second")
    parser.add_argument("--wait-for-topic", choices=TOPICS, action="append",
                        help="Topic to require before replaying (repeatable, default: record)")
    parser.add_argument("--dry-run", action="store_true", help="Validate records without ROS installed")
    args = parser.parse_args()
    if not isfinite(args.speed) or args.speed <= 0:
        parser.error("Speed must be finite and positive.")
    wait_seconds = args.wait_for_subscriber
    if wait_seconds is not None and (not isfinite(wait_seconds) or wait_seconds <= 0):
        parser.error("Subscriber wait must be finite and positive.")
    if args.wait_for_topic and wait_seconds is None:
        parser.error("--wait-for-topic requires --wait-for-subscriber.")
    wait_topics = dict.fromkeys(args.wait_for_topic or [RECORD])

    try:
        with args.input.open(encoding="utf-8") as stream:
            records = (
                record for record in read_records(stream)
                if (args.source is None or record.source == args.source)
                and (args.boot is None or record.data.get("boot_id") == args.boot)
            )
            frames = list(prepare_frames(records, args.speed))
        available_topics = {RECORD} | {topic for _, _, topic, _ in frames if topic is not None}
        if unavailable := set(wait_topics) - available_topics:
            raise ValueError("Recording has no valid messages for " + ", ".join(sorted(unavailable)) + ".")
        if args.dry_run:
            duration = frames[-1][1].capture_seconds - frames[0][1].capture_seconds
            print(f"Validated {len(frames)} records over {duration:.2f} capture seconds.")
            return
        publish_frames(frames, wait_seconds, wait_topics)
    except ImportError:
        parser.error("ROS 2 Jazzy Python packages are unavailable. Source the Jazzy setup or use --dry-run.")
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
