import importlib.util
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

from roboat.perception.types import Observation
from roboat.ros.perception import (
    CameraSnapshot, MapCache, NANOSECONDS, SharedSettings, color_image, load_perception_config,
)


ROOT = Path(__file__).resolve().parents[1]
ROS_CONFIG = ROOT / "ros2_ws/src/roboat_perception/config/perception-ros.json"


class RosPerceptionTest(unittest.TestCase):
    def setUp(self):
        self.config = load_perception_config(ROS_CONFIG, use_sim=True)

    def test_selects_camera_topics_and_validates_layout(self):
        real = load_perception_config(ROS_CONFIG, use_sim=False)
        self.assertEqual(self.config.cameras[0].topic, "/roboat/sim/zed_front/left/image")
        self.assertEqual(real.cameras[0].topic, "/zed_front/zed_node/rgb/color/rect/image")
        data = json.loads(ROS_CONFIG.read_text(encoding="utf-8"))
        data["cameras"]["oak"]["layout"] = "side_by_side"
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "settings.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "layout"):
                load_perception_config(path, use_sim=True)

    def test_settings_follow_shared_state_atomically(self):
        with tempfile.TemporaryDirectory() as folder:
            state, defaults = Path(folder) / "state", Path(folder) / "config"
            state.mkdir()
            defaults.mkdir()
            for filename in ("buoy-colors.json", "sensor-mounts.json"):
                shutil.copy(ROOT / "config" / filename, defaults)
            settings = SharedSettings(defaults, state, self.config)
            self.assertTrue(settings.reload())
            self.assertFalse(settings.reload())
            original = settings.colors
            colors = state / "buoy-colors.json"
            colors.write_text("{}", encoding="utf-8")
            shutil.copy(defaults / "sensor-mounts.json", state)
            with self.assertRaises(ValueError):
                settings.reload()
            self.assertIs(settings.colors, original)
            data = json.loads((defaults / colors.name).read_text(encoding="utf-8"))
            data.update(version=2, min_area_px=91)
            colors.write_text(json.dumps(data), encoding="utf-8")
            self.assertTrue(settings.reload())
            self.assertEqual(settings.colors.min_area_px, 91)
            self.assertFalse(settings.reload())
            colors.unlink()
            self.assertTrue(settings.reload())
            self.assertEqual(settings.colors, original)

    def test_shared_tuning_snapshot_supplies_detector_and_runtime_values(self):
        defaults = ROOT / "config"
        with tempfile.TemporaryDirectory() as folder:
            with patch("roboat.ros.perception.settings_watcher") as factory:
                settings = SharedSettings(defaults, Path(folder), self.config)
            watcher = factory.return_value
            watcher.poll.return_value = {"version": 2}
            colors = json.loads((defaults / "buoy-colors.json").read_text(encoding="utf-8"))
            colors.update(min_area_px=95, runtime={
                "max_age_s": 0.2, "rate_hz": 5, "merge_m": 0, "zed_lens": "4mm",
                "oak_hfov_deg": 100, "deck_above_water_m": 0.3, "poll_s": 0.001,
            })
            watcher.configuration.return_value = colors
            self.assertTrue(settings.reload())
            self.assertEqual(settings.colors.min_area_px, 95)
            self.assertEqual(settings.config.max_age_s, 0.2)
            self.assertEqual(settings.config.heartbeat_hz, 5)
            self.assertEqual(settings.config.merge_m, 0)
            self.assertFalse(settings.reload())

    def test_fuses_fresh_sources_and_preserves_capture_time(self):
        a = NANOSECONDS
        b = a + 100
        cache = MapCache(self.config)
        red = Observation("zed_front", "red", "buoy", 0, 2, "size", 0, 2, 0.9, (0, 0, 10, 10))
        oak = Observation("oak", "red", "buoy", 0, 2, "size", 0, 2.1, 0.9, (0, 0, 10, 10))
        cache.put("zed_front", CameraSnapshot(a, 0, (red,)))
        cache.put("oak", CameraSnapshot(b, 100, (oak,)))
        cache.advance(b, 100)
        stamp, valid, objects = cache.snapshot(b)
        self.assertEqual((stamp, valid, len(objects)), (a, True, 1))
        self.assertEqual(objects[0]["cameras"], ["oak", "zed_front"])
        self.assertEqual(objects[0]["ahead_m"], 2.05)
        self.assertFalse(cache.accepts("oak", b, b))
        self.assertFalse(cache.accepts("oak", b + 1, b))
        # The first contributor expires while simulator time is paused.
        self.assertTrue(cache.advance(b, NANOSECONDS // 2 + 1))
        self.assertEqual(cache.snapshot(b)[0:2], (b, True))
        self.assertTrue(cache.advance(b, NANOSECONDS // 2 + 101))
        self.assertEqual(cache.snapshot(b), (b, False, []))

    def test_rewind_clears_frames_and_accepts_new_epoch(self):
        cache = MapCache(self.config)
        cache.advance(NANOSECONDS, 0)
        cache.put("oak", CameraSnapshot(NANOSECONDS, 0, ()))
        self.assertTrue(cache.advance(10, 10))
        self.assertEqual(cache.snapshot(10), (10, False, []))
        self.assertTrue(cache.accepts("oak", 10, 10))
        self.assertFalse(cache.accepts("zed_front", 10, NANOSECONDS))

    def test_rejects_invalid_images_before_numpy_import(self):
        with self.assertRaisesRegex(ValueError, "encoding"):
            color_image(1, 1, "16UC1", 2, bytes(2))
        with self.assertRaisesRegex(ValueError, "stride"):
            color_image(2, 2, "bgr8", 5, bytes(10))
        with self.assertRaisesRegex(ValueError, "byte count"):
            color_image(2, 2, "bgr8", 6, bytes(11))

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "NumPy is optional")
    def test_decodes_padded_rgba_and_bgr_rows(self):
        rgba = bytes([100, 20, 5, 255, 200, 99, 10, 255, 1, 2])
        self.assertEqual(color_image(2, 1, "rgba8", 10, rgba).tolist(), [[[5, 20, 100], [10, 99, 200]]])
        bgr = bytes([1, 2, 3, 255, 4, 5, 6, 255])
        self.assertEqual(color_image(1, 2, "bgr8", 4, bgr).tolist(), [[[1, 2, 3]], [[4, 5, 6]]])
