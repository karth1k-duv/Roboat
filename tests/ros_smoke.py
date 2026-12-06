"""Exercise the offline replay command with separate publishers and subscribers."""

import json
from math import cos, isclose, sin
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Illuminance
from std_msgs.msg import String

from roboat.core.records import Record, read_records, write_record
from roboat.localization import fixture
from roboat.localization.planar_fusion import fuse
from roboat.simulation.esp32 import sample
from roboat.telemetry.dock import SampleLog


PREFIX = "/roboat/sim"
TOPIC_TYPES = {"record": String, "pose": PoseStamped, "illuminance": Illuminance,
               "zed_pose": PoseStamped, "fused_pose": PoseStamped}


def receive_replay(node, path, typed_topic, *selectors):
    received = {topic: [] for topic in TOPIC_TYPES}
    subscriptions = [
        node.create_subscription(message_type, f"{PREFIX}/{topic}", received[topic].append, 1024)
        for topic, message_type in TOPIC_TYPES.items()
    ]
    command = [
        sys.executable, "-m", "roboat.simulation.ros_replay", str(path), "--speed", "8",
        "--wait-for-subscriber", "12", "--wait-for-topic", "record",
        "--wait-for-topic", typed_topic, *selectors,
    ]
    try:
        with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True) as process:
            deadline = time.monotonic() + 25
            settled = None
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if process.poll() is None:
                    continue
                if process.returncode:
                    break
                # Drain callbacks after the publisher has sent and acknowledged its final sample.
                if settled is None:
                    settled = time.monotonic() + 0.4
                elif time.monotonic() >= settled:
                    break
            if process.poll() is None:
                process.kill()
                output, _ = process.communicate()
                raise AssertionError(f"Replay timed out: {output}")
            output, _ = process.communicate()
            assert process.returncode == 0, f"Replay of {path.name} failed: {output}"
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
    return received


def assert_records(messages, expected):
    published = [json.loads(message.data) for message in messages]
    originals = [json.loads(record.to_json()) for record in expected]
    assert len(published) == len(originals), (len(published), len(originals))
    for actual, original in zip(published, originals):
        assert actual == original, f"Unexpected record at sequence {original['sequence']}"


def assert_header(header, frame):
    assert header.frame_id == frame
    assert header.stamp.sec > 0


def course_records(run_id, revision, ticks=40):
    """A recorded straight approach whose pose is lost on the last tick, in the course_tick format."""
    for tick in range(ticks + 1):
        lost = tick == ticks
        yield Record(run_id, "course-fixture", tick + 1, 100 + tick * 0.05, revision, "course_tick", True, {
            "x": 0.02 * tick, "y": -9 + 0.04 * tick, "heading": -0.15 + 0.002 * tick,
            "pose_valid": not lost, "phase": "aborted" if lost else "approach",
        })


def check_course(node, directory):
    records = list(course_records("ros-smoke", "integration"))
    path = directory / "gate.jsonl"
    with path.open("w", encoding="utf-8") as stream:
        for record in records:
            write_record(stream, record)
    assert records[-1].data["phase"] == "aborted"
    assert not records[-1].data["pose_valid"]
    received = receive_replay(node, path, "pose")
    assert_records(received["record"], records)
    assert not received["illuminance"]

    expected = [record.data for record in records if record.kind == "course_tick"
                and record.valid and record.data["pose_valid"]]
    assert len(received["pose"]) == len(expected), (len(received["pose"]), len(expected))
    for message, original in zip(received["pose"], expected):
        assert_header(message.header, "sim_course")
        assert (message.pose.position.x, message.pose.position.y) == (original["y"], -original["x"])
        yaw = -original["heading"]
        assert isclose(message.pose.orientation.z, sin(yaw / 2), abs_tol=1e-10)
        assert isclose(message.pose.orientation.w, cos(yaw / 2), abs_tol=1e-10)
    print(f"Gate replay delivered {len(records)} records and {len(expected)} valid poses.")


def check_dock(node, directory):
    path = directory / "dock.jsonl"
    log = SampleLog(path, "ros-smoke", "integration")
    packets = (
        sample(0),
        dict(sample(0), device_id="second-sensor"),
        dict(sample(2), valid=False, lux=None),
        dict(sample(1), transmit_uptime_ms=3000),
        sample(0, boot="new-boot"),
        sample(4),
    )
    for index, packet in enumerate(packets):
        assert log.accept(packet, received_seconds=100 + index)
    source = "esp32:simulated-light"
    boot = "bench-fixture"
    with path.open(encoding="utf-8") as stream:
        original = [record for record in read_records(stream)
                    if record.source == source and record.data["boot_id"] == boot]
    assert [record.sequence for record in original] == [0, 2, 1, 4]
    expected = sorted(original, key=lambda record: record.sequence)
    received = receive_replay(node, path, "illuminance", "--source", source, "--boot", boot)
    assert_records(received["record"], expected)
    assert not received["pose"]
    assert [message.illuminance for message in received["illuminance"]] == [
        record.data["lux"] for record in expected if record.valid
    ]
    for message in received["illuminance"]:
        assert_header(message.header, "sim_light_sensor")
    print(f"Dock replay delivered {len(expected)} records and {len(received['illuminance'])} valid lux samples.")


def write(path, records):
    with path.open("w", encoding="utf-8") as stream:
        for record in records:
            write_record(stream, record)


def assert_orientation(actual, expected):
    for name, value in zip("xyzw", expected):
        assert isclose(getattr(actual, name), value, abs_tol=1e-9), (name, getattr(actual, name), value)


def check_localization(node, directory):
    poses = list(fixture.pose_records("ros-smoke", "integration"))
    fused = list(fuse(poses, fixture.gyro_records("ros-smoke", "integration"), revision="integration"))
    for name, records, topic in (("zed_pose.jsonl", poses, "zed_pose"), ("fused.jsonl", fused, "fused_pose")):
        path = directory / name
        write(path, records)
        received = receive_replay(node, path, topic)
        assert_records(received["record"], records)
        others = [key for key in TOPIC_TYPES if key not in ("record", topic) and received[key]]
        assert not others, others
        expected = [record for record in records if record.valid]
        assert 0 < len(expected) < len(records)
        assert len(received[topic]) == len(expected), (len(received[topic]), len(expected))
        for message, record in zip(received[topic], expected):
            assert_header(message.header, "sim_odom")
            position = message.pose.position
            if topic == "zed_pose":
                assert (position.x, position.y, position.z) == tuple(record.data["position_m"])
                assert_orientation(message.pose.orientation, record.data["orientation_xyzw"])
            else:
                assert (position.x, position.y, position.z) == (*record.data["position_m"], 0.0)
                yaw = record.data["yaw_rad"]
                assert_orientation(message.pose.orientation, (0.0, 0.0, sin(yaw / 2), cos(yaw / 2)))
        print(f"{topic} replay delivered {len(records)} records and {len(expected)} valid poses.")


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("roboat_replay_smoke")
    try:
        with TemporaryDirectory() as path:
            check_course(node, Path(path))
            check_dock(node, Path(path))
            check_localization(node, Path(path))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
