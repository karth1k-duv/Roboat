"""Convert ROS run evidence to JSONL and archive JSONL in a rosbag2 bag."""

import argparse
import json
from pathlib import Path

from roboat.core.records import Record, read_records, write_record


ARCHIVE_TOPIC = "/roboat/archive/run_records"
ARCHIVE_TYPE = "std_msgs/msg/String"
NANOSECONDS = 1_000_000_000
BAG_MAX_NS = (1 << 63) - 1

# The live command channel is read for evidence. JSONL export uses only ARCHIVE_TOPIC.
EVIDENCE_TOPICS = {
    "/roboat/boat_map": "roboat_msgs/msg/BoatMap",
    "/roboat/local_state": "roboat_msgs/msg/LocalState",
    "/roboat/mission_status": "roboat_msgs/msg/MissionStatus",
    "/roboat/cmd_vel": "roboat_msgs/msg/VelocityCommand",
    "/roboat/provenance": "roboat_msgs/msg/ProvenanceEvent",
    "/roboat/pilot_state": "roboat_msgs/msg/PilotState",
}

FIELDS = {
    "LocalState": ("x_m", "y_m", "yaw_rad", "surge_mps", "gyro_bias_rps"),
    "MissionStatus": ("mission_id", "task", "state", "reason", "gps_free"),
    "VelocityCommand": ("surge_mps", "yaw_rate_rps"),
    "ProvenanceEvent": ("event_id", "event", "task"),
    "PilotState": ("mode", "armed", "lease_active", "heartbeat_ok",
                   "stop_latched", "drive_source", "reason"),
}
BUOY_FIELDS = ("label", "color", "starboard_m", "ahead_m", "range_m",
               "bearing_deg", "score", "range_source")
KINDS = {
    "BoatMap": "boat_map", "LocalState": "local_state",
    "MissionStatus": "mission_status", "VelocityCommand": "velocity_command",
    "ProvenanceEvent": "provenance_event", "PilotState": "pilot_state",
}


def _fields(message, names):
    return {name: getattr(message, name) for name in names}


def record_from_message(type_name: str, message) -> Record:
    """Project a decoded custom ROS message into the existing Record envelope."""
    if type_name not in EVIDENCE_TOPICS.values():
        raise ValueError(f"Unsupported run evidence type {type_name}.")
    name = type_name.rsplit("/", 1)[-1]
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NANOSECONDS:
        raise ValueError("Invalid ROS capture stamp.")
    data = {"frame_id": message.header.frame_id, **_fields(message, FIELDS.get(name, ()))}
    if name == "BoatMap":
        data["objects"] = [
            {"kind": "buoy", **_fields(buoy, BUOY_FIELDS), "cameras": list(buoy.cameras)}
            for buoy in message.buoys
        ]
    elif name == "LocalState":
        data["covariance"] = list(message.covariance)
    elif name == "ProvenanceEvent":
        detail = json.loads(message.detail_json or "{}")
        if not isinstance(detail, dict):
            raise ValueError("Provenance detail_json must contain a JSON object.")
        data.update(inputs=list(message.inputs), detail=detail)
    return Record(
        message.run_id, message.source, message.sequence,
        stamp.sec + stamp.nanosec / NANOSECONDS, message.revision,
        KINDS[name], message.valid, data,
    )


def archive_entry(record: Record) -> tuple[int, str]:
    """Return a rosbag scheduling timestamp and the verbatim record payload."""
    if record.capture_seconds >= (BAG_MAX_NS + 1) / NANOSECONDS:
        raise ValueError("Capture time exceeds rosbag2's signed nanosecond timestamp range.")
    numerator, denominator = record.capture_seconds.as_integer_ratio()
    # Convert without multiplying an epoch-scale float by 1e9.
    timestamp = (numerator * NANOSECONDS * 2 + denominator) // (2 * denominator)
    if timestamp > BAG_MAX_NS:
        raise ValueError("Capture time exceeds rosbag2's signed nanosecond timestamp range.")
    return timestamp, record.to_json()


def unarchive_record(payload: str) -> Record:
    records = list(read_records(payload.split("\n")))
    if len(records) != 1:
        raise ValueError("A bag archive message must contain exactly one JSONL record.")
    return records[0]


def bag_to_jsonl(bag: Path, output: Path, *, storage_id="") -> int:
    import rosbag2_py
    from roboat_bringup.bag_codec import message_class, deserialize

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
                rosbag2_py.ConverterOptions(output_serialization_format="cdr"))
    topics = {}
    for item in reader.get_all_topics_and_types():
        archived = item.name == ARCHIVE_TOPIC and item.type == ARCHIVE_TYPE
        if archived or item.type in EVIDENCE_TOPICS.values():
            topics[item.name] = (item.type, message_class(item.type), archived)

    count = 0
    with output.open("x", encoding="utf-8") as stream:
        try:
            while reader.has_next():
                topic, payload, _ = reader.read_next()
                if topic not in topics:
                    continue
                type_name, cls, archived = topics[topic]
                message = deserialize(payload, cls)
                record = unarchive_record(message.data) if archived else record_from_message(type_name, message)
                write_record(stream, record)
                count += 1
        except BaseException:
            stream.close()
            output.unlink()
            raise
    return count


def jsonl_to_bag(source: Path, bag: Path, *, storage_id="mcap") -> int:
    import rosbag2_py
    from roboat_bringup.bag_codec import message_class, serialize

    cls = message_class(ARCHIVE_TYPE)
    count = 0
    writer = rosbag2_py.SequentialWriter()
    last_timestamp = -1
    with source.open(encoding="utf-8") as stream:
        writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
                    rosbag2_py.ConverterOptions())
        try:
            writer.create_topic(rosbag2_py.TopicMetadata(
                id=0, name=ARCHIVE_TOPIC, type=ARCHIVE_TYPE, serialization_format="cdr",
            ))
            for record in read_records(stream):
                timestamp, payload = archive_entry(record)
                # Preserve stream order even across equal stamps or clock resets.
                timestamp = max(timestamp, last_timestamp + 1)
                if timestamp > BAG_MAX_NS:
                    raise ValueError("Archive stream exceeds rosbag2's timestamp range.")
                writer.write(ARCHIVE_TOPIC, serialize(cls(data=payload)), timestamp)
                last_timestamp = timestamp
                count += 1
        finally:
            writer.close()
    return count


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("direction", choices=("bag-to-jsonl", "jsonl-to-bag"))
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--storage-id", choices=("mcap", "sqlite3"))
    args = parser.parse_args(argv)
    try:
        if args.direction == "bag-to-jsonl":
            count = bag_to_jsonl(args.source, args.output, storage_id=args.storage_id or "")
        else:
            count = jsonl_to_bag(args.source, args.output, storage_id=args.storage_id or "mcap")
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")
    print(f"Converted {count} records.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
