from math import pi
import unittest

from roboat.core.records import Record
from roboat.simulation.ros_replay import pose_components, replay_timeline


class RosReplayTest(unittest.TestCase):
    def test_converts_boat_axes_and_skips_invalid_pose(self):
        data = {"x": 2, "y": 3, "heading": pi / 2, "pose_valid": True}
        record = Record("run", "source", 1, 1, "test", "course_tick", True, data)
        forward, left, z, w = pose_components(record)
        self.assertEqual((forward, left), (3, -2))
        self.assertTrue(all(isinstance(value, float) for value in (forward, left, z, w)))
        self.assertAlmostEqual(z, -2**-0.5)
        self.assertAlmostEqual(w, 2**-0.5)
        data["pose_valid"] = False
        self.assertIsNone(pose_components(record))

    def test_timeline_rejects_a_clock_change(self):
        first = Record("run", "source", 1, 1, "test", "illuminance", True, {"boot_id": "A"})
        second = Record("run", "source", 2, 2, "test", "illuminance", True, {"boot_id": "B"})
        with self.assertRaisesRegex(ValueError, "one chronological source"):
            list(replay_timeline([first, second]))
