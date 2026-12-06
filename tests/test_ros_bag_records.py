import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from roboat.core.records import Record, read_records, write_record
from roboat.ros.bag_records import (
    ARCHIVE_TOPIC, archive_entry, bag_to_jsonl, jsonl_to_bag, record_from_message, unarchive_record,
)


def example_message(**fields):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="base_link", stamp=SimpleNamespace(sec=7, nanosec=125_000_000)),
        run_id="field-1", source="test", sequence=4, valid=True, revision="sha1", **fields,
    )


class BagRecordsTest(unittest.TestCase):
    def test_boat_map_projects_dashboard_payload_with_capture_metadata(self):
        buoy = SimpleNamespace(label="Red buoy", color="red", starboard_m=2.0, ahead_m=6.0,
                               bearing_deg=18.4, range_m=6.32, score=0.9, range_source="size", cameras=["oak"])
        record = record_from_message("roboat_msgs/msg/BoatMap", example_message(buoys=[buoy]))
        self.assertEqual((record.run_id, record.source, record.sequence, record.capture_seconds, record.revision),
                         ("field-1", "test", 4, 7.125, "sha1"))
        self.assertEqual(record.kind, "boat_map")
        self.assertEqual(record.data["frame_id"], "base_link")
        self.assertEqual(record.data["objects"], [{"kind": "buoy", **vars(buoy)}])
        self.assertTrue(record.valid)

    def test_state_covariance_and_provenance_payload_are_json_objects(self):
        state = example_message(x_m=1.0, y_m=2.0, yaw_rad=0.5, surge_mps=0.3,
                                gyro_bias_rps=0.01, covariance=tuple(range(25)))
        state.valid = False
        decoded = record_from_message("roboat_msgs/msg/LocalState", state)
        self.assertFalse(decoded.valid)
        self.assertEqual(decoded.data["covariance"], list(range(25)))
        event = example_message(event_id="gate-start", event="task_start", task="gate",
                                inputs=("imu", "boat_map"), detail_json='{"gps_free": true}')
        decoded = record_from_message("roboat_msgs/msg/ProvenanceEvent", event)
        self.assertEqual(decoded.data["inputs"], ["imu", "boat_map"])
        self.assertEqual(decoded.data["detail"], {"gps_free": True})
        event.detail_json = "[]"
        with self.assertRaisesRegex(ValueError, "JSON object"):
            record_from_message("roboat_msgs/msg/ProvenanceEvent", event)

    def test_archive_preserves_existing_record_kind_and_data(self):
        record = Record("run", "judge", 12, 12.125, "sha", "judge_event", True,
                        {"event_id": "gate", "task": 1, "event": "task_autonomous", "confirmed": True})
        timestamp, payload = archive_entry(record)
        self.assertEqual(timestamp, 12_125_000_000)
        self.assertEqual(json.loads(payload)["schema_version"], 1)
        self.assertEqual(unarchive_record(payload), record)
        with self.assertRaisesRegex(ValueError, "exactly one"):
            unarchive_record(payload + "\n" + payload)
        with self.assertRaisesRegex(ValueError, "timestamp range"):
            archive_entry(Record("run", "source", 1, 10**20, "sha", "test", True, {}))


@unittest.skipUnless(
    importlib.util.find_spec("rosbag2_py") and importlib.util.find_spec("roboat_bringup"),
    "requires Jazzy with the Roboat overlay and rosbag2",
)
class RuntimeBagRecordsTest(unittest.TestCase):
    def test_mcap_round_trip_preserves_rows_and_uses_archive_topic(self):
        import rosbag2_py

        with TemporaryDirectory() as folder:
            source, bag, output = (Path(folder) / name for name in ("before.jsonl", "archive", "after.jsonl"))
            records = [Record("run", "pilot", i, stamp, "sha", "velocity_command", True, {"surge_mps": 0.0})
                       for i, stamp in enumerate((2.0, 1.0, 1.0))]
            with source.open("w", encoding="utf-8") as stream:
                for record in records:
                    write_record(stream, record)
            self.assertEqual(jsonl_to_bag(source, bag), len(records))
            self.assertEqual(bag_to_jsonl(bag, output), len(records))
            with output.open(encoding="utf-8") as stream:
                self.assertEqual(list(read_records(stream)), records)
            reader = rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions())
            self.assertEqual([topic.name for topic in reader.get_all_topics_and_types()], [ARCHIVE_TOPIC])
