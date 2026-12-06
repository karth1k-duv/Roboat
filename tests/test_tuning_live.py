from dataclasses import replace
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest

from roboat.core.tuning import TuningStore, TuningWatcher
from roboat.perception import live, pipeline
from roboat.perception.types import Observation


class PerceptionReloadTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.store = TuningStore(self.root / "tuning.json")
        self.clock = 0
        watcher = TuningWatcher(self.store, "perception", monotonic=lambda: self.clock)
        self.tuning = live.PerceptionTuning(watcher)
        self.calls = []
        self.now = 1_800_000_000
        self.preview = self.root / "oak.jpg"
        self.log = self.root / "log.jsonl"
        self.processor = live.FrameProcessor(
            self.tuning.poll().config, {"oak": "mount"}, pipeline.ModelSource(),
            decode=lambda jpeg: SimpleNamespace(shape=(360, 640, 3)), mono=self.mono,
        )
        self.addCleanup(self.processor.close)
        self.loop = live.LiveLoop(live.build_sources(oak_preview=self.preview), self.processor,
                                  output=self.root / "map.jsonl", run_id="test", revision="abc",
                                  clock=lambda: self.now, log=self.log)
        self.addCleanup(self.loop.close)

    def mono(self, image, camera, model, mount, config, *, water_z_m):
        red = config.classes[0]
        self.calls.append((red.hsv_ranges[0][0][0], red.height_m, model.fx, water_z_m))
        return [Observation(camera, red.name, red.kind, 0, 5, "size", 0, 5, 0.9, (1, 2, 3, 4))]

    def write_frame(self):
        self.preview.write_bytes(b"\xff\xd8\xff\xd9")
        os.utime(self.preview, (self.now, self.now))

    def once(self):
        live.run(self.loop, Event(), rate_hz=10, once=True, tuning=self.tuning)
        return json.loads(self.loop.output.read_text(encoding="utf-8"))

    def test_running_loop_reloads_hsv_height_models_and_runtime_after_an_atomic_save(self):
        self.write_frame()
        self.assertTrue(self.once()["valid"])
        self.assertEqual(self.calls[-1][:2], (0, None))
        initial_focal_length = self.calls[-1][2]
        current = self.store.load("perception")
        current["values"].update({"/classes/0/hsv/0/0/0": 4, "/classes/0/height_m": 0.4,
                                  "/runtime/oak_hfov_deg": 65, "/runtime/deck_above_water_m": 0.5,
                                  "/runtime/max_age_s": 0.25, "/runtime/poll_s": 0.02,
                                  "/runtime/rate_hz": 12, "/runtime/merge_m": 0.4})
        self.store.save("perception", current)

        self.clock = 1
        self.now += 0.1
        self.assertFalse(self.once()["valid"])  # Old detections are discarded at the revision boundary.
        self.write_frame()
        self.assertTrue(self.once()["valid"])
        hue, height, focal_length, water_z = self.calls[-1]
        self.assertEqual((hue, height, water_z), (4, 0.4, -0.5))
        self.assertGreater(focal_length, initial_focal_length)
        self.assertEqual((self.loop.tuning.poll_s, self.loop.tuning.rate_hz), (0.02, 12))
        self.assertEqual((self.loop.max_age_s, self.loop.merge_m), (0.25, 0.4))
        self.assertEqual([json.loads(line)["data"]["tuning_version"] for line in
                          self.log.read_text(encoding="utf-8").splitlines()], [0, 1])

        self.store.path.write_text("{bad file", encoding="utf-8")
        self.clock = 2
        self.now += 0.1
        self.write_frame()
        with self.assertLogs("roboat.core.tuning", "WARNING"):
            self.assertTrue(self.once()["valid"])
        self.assertEqual(self.calls[-1], (hue, height, focal_length, water_z))

    def test_frame_from_old_tuning_cannot_repopulate_map_after_reload(self):
        self.write_frame()
        self.processor.mono = self.reload_during_frame
        self.assertFalse(self.once()["valid"])
        self.assertEqual(self.loop.stats["frames"], 0)

    def reload_during_frame(self, *args, **kwargs):
        self.loop.apply_tuning(replace(self.loop.tuning, version=1))
        return self.mono(*args, **kwargs)

    def test_explicit_runtime_arguments_override_the_store(self):
        args = live.parse_args(["--oak-preview", str(self.preview), "--output", "map.jsonl",
                                "--max-age-s", "0.8", "--zed-lens", "4mm"])
        current = self.store.load("perception")
        current["values"]["/runtime/max_age_s"] = 0.25
        self.store.save("perception", current)
        tuning = live.PerceptionTuning(TuningWatcher(self.store, "perception"), overrides=args.runtime_overrides)
        self.assertEqual((tuning.poll().max_age_s, tuning.poll().zed_lens), (0.8, "4mm"))


if __name__ == "__main__":
    unittest.main()
