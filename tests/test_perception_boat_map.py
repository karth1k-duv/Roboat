from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest

from roboat.core.map_snapshot import read_map_snapshot
from roboat.core.records import read_records
from roboat.perception.boat_map import fuse, snapshot_record, write_snapshot
from roboat.perception.types import Observation


def observation(label, starboard, ahead, score=0.8, camera="zed_front", source="stereo"):
    return Observation(camera, label, "buoy", 0.0, 5.0 if ahead is not None else None,
                       source if ahead is not None else None, starboard, ahead, score, (0, 0, 10, 10))


class FuseTest(unittest.TestCase):
    def test_merges_same_label_nearby_with_score_weights(self):
        objects = fuse([observation("red", 1.0, 5.0, 0.9),
                        observation("red", 1.4, 5.4, 0.3, camera="oak", source="size")])
        self.assertEqual(len(objects), 1)
        item = objects[0]
        self.assertEqual(item["starboard_m"], 1.1)
        self.assertEqual(item["ahead_m"], 5.1)
        self.assertEqual(item["cameras"], ["oak", "zed_front"])
        self.assertEqual((item["kind"], item["label"], item["color"]), ("buoy", "Red buoy", "red"))
        self.assertEqual((item["range_source"], item["score"]), ("stereo", 0.9))
        self.assertEqual(item["range_m"], 5.22)
        self.assertEqual(item["bearing_deg"], 12.2)

    def test_keeps_different_labels_and_far_apart_buoys_separate(self):
        objects = fuse([observation("red", 0.0, 5.0), observation("green", 0.2, 5.0),
                        observation("red", 0.0, 6.0)])
        self.assertEqual([(o["color"], o["ahead_m"]) for o in objects],
                         [("red", 5.0), ("green", 5.0), ("red", 6.0)])

    def test_keeps_uncalibrated_stereo_off_the_map(self):
        objects = fuse([observation("red", 1.0, 5.0, source="stereo_uncalibrated"),
                        observation("green", -1.0, 6.0, source="stereo")])
        self.assertEqual([item["color"] for item in objects], ["green"])

    def test_drops_unranged_and_out_of_bounds_and_sorts_by_distance(self):
        objects = fuse([observation("red", None, None), observation("blue", 0.0, 9.0),
                        observation("green", -3.0, 0.0), observation("red", 0.0, 600.0)])
        self.assertEqual([o["color"] for o in objects], ["green", "blue"])
        self.assertEqual(objects[0]["bearing_deg"], -90.0)

    def test_unknown_labels_and_limit(self):
        objects = fuse([observation("zebra striped and very long name", float(i), 3.0) for i in range(60)])
        self.assertEqual(len(objects), 48)
        self.assertLessEqual(len(objects[0]["label"]), 32)
        self.assertTrue(objects[0]["label"].startswith("Zebra Striped"))

    def test_snapshot_is_readable_by_the_dashboard(self):
        objects = fuse([observation("red", 1.0, 5.0), observation("green", -1.0, 5.0)])
        record = snapshot_record(objects, run_id="live", source="perception", sequence=7,
                                 capture_seconds=1000.5, revision="abc123")
        with TemporaryDirectory() as folder:
            path = Path(folder) / "boat-map.jsonl"
            path.write_text("old\n", encoding="utf-8")
            write_snapshot(path, record)
            text = path.read_text(encoding="utf-8")
            self.assertEqual(text.count("\n"), 1)
            self.assertEqual(list(Path(folder).iterdir()), [path])
            snapshot = read_map_snapshot(path, 1001.0)
        self.assertEqual(snapshot["state"], "current")
        self.assertEqual((snapshot["source"], snapshot["sequence"], snapshot["revision"]),
                         ("perception", 7, "abc123"))
        self.assertEqual([(o["label"], o["starboard_m"], o["ahead_m"]) for o in snapshot["objects"]],
                         [(o["label"], o["starboard_m"], o["ahead_m"]) for o in objects])
        parsed = next(read_records([text]))
        self.assertEqual(parsed.kind, "boat_map")
        self.assertEqual(parsed.data["objects"], json.loads(json.dumps(objects)))

    def test_invalid_empty_snapshot(self):
        record = snapshot_record([], run_id="live", source="perception", sequence=0,
                                 capture_seconds=10, revision="abc", valid=False)
        self.assertFalse(record.valid)
        self.assertEqual(record.data, {"objects": []})


if __name__ == "__main__":
    unittest.main()
