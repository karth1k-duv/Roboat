from math import pi
import unittest

from roboat.core.records import Record
from roboat.simulation.ros_replay import LIGHT, POSE, pose_components, prepare_frames, replay_timeline


class RosReplayTest(unittest.TestCase):
    def sample(self, sequence, seconds, lux, *, valid=True):
        data = {"boot_id": "boot", "lux": lux}
        return Record("run", "sensor", sequence, seconds, "test", "illuminance", valid, data)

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

    def test_delayed_dock_sample_uses_capture_order_and_preserves_gap(self):
        first = self.sample(0, 13, 20)
        delayed = self.sample(1, 14, None, valid=False)
        last = self.sample(4, 17, 80)
        frames = list(prepare_frames([first, last, delayed], 2))
        self.assertEqual(frames, [(0, first, LIGHT, 20.0), (.5, delayed, None, None), (2, last, LIGHT, 80.0)])

    def test_rejects_bad_measurements_and_invalid_clock_progression(self):
        with self.assertRaisesRegex(ValueError, "sequence 0.*lux"):
            list(prepare_frames([self.sample(0, 1, True)], 1))
        with self.assertRaisesRegex(ValueError, "sequence 0.*nonnegative"):
            list(prepare_frames([self.sample(0, 1, -1)], 1))
        with self.assertRaisesRegex(ValueError, "chronological"):
            list(replay_timeline([self.sample(0, 2, 1), self.sample(1, 1, 1)]))
        with self.assertRaisesRegex(ValueError, "Duplicate illuminance sequence 0"):
            list(replay_timeline([self.sample(0, 2, 1), self.sample(0, 2, 1)]))

    def test_legacy_gate_pose_and_malformed_course_payload(self):
        legacy = Record("run", "legacy", 0, 0, "test", "gate_tick", True,
                        {"x": 2, "y": 5, "heading": 0})
        self.assertEqual(list(prepare_frames([legacy], 1)), [(0, legacy, POSE, (5.0, -2.0, 0.0, 1.0))])
        broken = Record("run", "sim", 1, 0, "test", "course_tick", True,
                        {"x": 2, "y": "5", "heading": 0, "pose_valid": True})
        with self.assertRaisesRegex(ValueError, "course_tick sequence 1.*y"):
            list(prepare_frames([broken], 1))
