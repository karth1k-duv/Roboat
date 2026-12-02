from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from roboat.core.map_snapshot import read_map_snapshot
from roboat.core.records import Record


class MapSnapshotTest(unittest.TestCase):
    def test_filters_invalid_markers_and_preserves_observation_metadata(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "map.jsonl"
            buoy = {"kind": "buoy", "label": "Green", "starboard_m": -2.0, "ahead_m": 6}
            drop = {"kind": "drop_off", "label": "Deployed sensor", "starboard_m": 1.5, "ahead_m": -4}
            invalid = {**buoy, "ahead_m": "unknown"}
            record = Record("test", "bow", 3, 100, "abc", "boat_map", True,
                            {"objects": [buoy, invalid, drop]})
            path.write_text(record.to_json() + "\n", encoding="utf-8")
            snapshot = read_map_snapshot(path, 101)
            self.assertEqual(snapshot["state"], "current")
            self.assertEqual(snapshot["objects"], [buoy, drop])
            self.assertEqual((snapshot["source"], snapshot["sequence"], snapshot["revision"]),
                             ("bow", 3, "abc"))
            self.assertEqual(read_map_snapshot(path, 103), {"state": "stale", "objects": []})

    def test_absent_or_incomplete_feed_does_not_supply_positions(self):
        self.assertEqual(read_map_snapshot(None, 100)["state"], "unconfigured")
        with TemporaryDirectory() as folder:
            path = Path(folder) / "map.jsonl"
            path.write_text('{"schema_version": 1', encoding="utf-8")
            self.assertEqual(read_map_snapshot(path, 100), {"state": "unavailable", "objects": []})
