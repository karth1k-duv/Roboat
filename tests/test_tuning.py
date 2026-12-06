import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier, Thread
import unittest
from unittest.mock import patch

from roboat.core.tuning import CONFIG, TuningConflict, TuningStore, TuningWatcher, default_path, load_sections
from roboat.perception.detector import parse_config


def write_json(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document), encoding="utf-8")


def number(key, *, live=False):
    return {"key": key, "type": "number", "label": key, "unit": "m", "help": "Distance.",
            "min": 0, "max": 10, "step": 0.1, "live": live}


class StoreTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.store = TuningStore(self.root / "tuning.json")

    def test_path_overrides(self):
        with patch.dict("os.environ", {}, clear=True), patch("roboat.core.tuning.Path.home", return_value=self.root):
            self.assertEqual(default_path(), self.root / "roboat-gcs" / "config" / "tuning.json")
        with patch.dict("os.environ", {"STATE_DIRECTORY": str(self.root)}, clear=True):
            self.assertEqual(default_path(), self.store.path)
            with patch.dict("os.environ", {"ROBOAT_TUNING": "custom.json"}):
                self.assertEqual(default_path(), Path("custom.json"))

    def test_perception_service_reads_pilot_state_directory(self):
        units = CONFIG.parent / "deploy" / "systemd"
        pilot = (units / "roboat-live.service").read_text(encoding="utf-8")
        perception = (units / "roboat-perception.service").read_text(encoding="utf-8")
        self.assertIn("StateDirectory=roboat-gcs", pilot.splitlines())
        self.assertIn("Environment=ROBOAT_TUNING=/var/lib/roboat-gcs/tuning.json", perception.splitlines())

    def test_perception_defaults_cover_every_detector_leaf(self):
        schema = self.store.section("perception")
        document = schema.configuration(schema.defaults)
        self.assertEqual(document.pop("runtime")["max_age_s"], 0.5)
        self.assertEqual(document, json.loads((CONFIG / "buoy-colors.json").read_text(encoding="utf-8")))
        parse_config(document)

        def leaves(obj, prefix=""):
            if isinstance(obj, (dict, list)):
                for key, value in obj.items() if isinstance(obj, dict) else enumerate(obj):
                    yield from leaves(value, f"{prefix}/{key}")
            else:
                yield prefix

        self.assertEqual(set(leaves(document)) - {"/version", "/note"},
                         {key for key in schema.fields if not key.startswith("/runtime/")})

    def test_save_conflicts_and_reset(self):
        original = self.store.load("perception")
        self.assertEqual(original["version"], 0)
        changed = dict(original["values"], **{"/classes/0/height_m": 0.25})
        saved = self.store.save("perception", {**original, "values": changed})
        self.assertEqual(saved, self.store.load("perception"))
        self.assertEqual(saved["version"], 1)
        with self.assertRaises(TuningConflict):
            self.store.save("perception", original)
        with self.assertRaises(TuningConflict):
            self.store.save("perception", {**saved, "schema_version": 0})
        result = self.store.save("perception", {"schema_version": 1, "version": 1}, reset=True)
        self.assertEqual(result, {**original, "version": 2})
        on_disk = json.loads(self.store.path.read_text(encoding="utf-8"))
        self.assertEqual(on_disk["sections"]["perception"]["overrides"], {})

    def test_strict_values_and_cross_field_validation(self):
        current = self.store.load("perception")
        for key, bad, message in (
            ("/max_per_class", True, "finite integer"),
            ("/min_area_px", 2 ** 1000, "finite integer"),
            ("/min_fill", float("nan"), "finite number"),
            ("/classes/0/hsv/0/0/0", 180, "between"),
            ("/classes/0/hsv/0/0/0", 10, "must not exceed"),
            ("/classes/0/kind", "unknown", "must be one of"),
            ("/classes/0/height_m", 0, "between"),
            ("/classes/0/name", "blue", "Duplicate class names"),
            ("/aspect_range/0", 4, "must not exceed"),
            ("/unknown", 1, "unknown"),
        ):
            with self.subTest(key=key, value=bad), self.assertRaisesRegex(ValueError, message):
                self.store.save("perception", {**current, "values": {**current["values"], key: bad}})
        self.assertFalse(self.store.path.exists())

    def test_failed_atomic_replace_leaves_previous_file(self):
        prior = self.store.save("perception", self.store.load("perception"))
        with patch("roboat.core.tuning.os.replace", side_effect=OSError("replace failed")):
            with self.assertRaisesRegex(OSError, "replace failed"):
                self.store.save("perception", prior)
        self.assertEqual(self.store.load("perception"), prior)
        self.assertEqual(list(self.root.iterdir()), [self.store.path])

    def test_concurrent_requests_get_one_conflict(self):
        start = Barrier(3)
        current = self.store.load("perception")
        results = []

        def update():
            start.wait()
            try:
                results.append(self.store.save("perception", current)["version"])
            except TuningConflict:
                results.append("conflict")

        threads = [Thread(target=update) for _ in range(2)]
        for thread in threads:
            thread.start()
        start.wait()
        for thread in threads:
            thread.join(2)
        self.assertCountEqual(results, [1, "conflict"])


class SchemaTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.store = TuningStore(self.root / "state.json", config_dir=self.root)
        self.ekf_file = self.root / "ekf.json"
        self.schema = {"id": "ekf", "label": "EKF", "version": 3,
                       "fields": [number("/minimum"), number("/maximum", live=True)],
                       "ordered": [["/minimum", "/maximum"]]}
        self.ekf_defaults = {"version": 1, "minimum": 1, "maximum": 4}

    def test_optional_sidecar_appears_when_defaults_exist(self):
        schema = {**self.schema, "defaults_file": "ekf.json", "optional": True}
        write_json(self.root / "tuning/ekf.schema.json", schema)
        self.assertEqual(self.store.sections(), [])
        write_json(self.ekf_file, self.ekf_defaults)
        [description] = self.store.sections()
        self.assertEqual((description["id"], description["schema_version"]), ("ekf", 3))
        self.assertEqual(self.store.load("ekf")["values"], {"/minimum": 1, "/maximum": 4})

    def test_embedded_ekf_schema_and_mission_boundary(self):
        write_json(self.ekf_file, {**self.ekf_defaults, "tuning_schema": self.schema})
        now = 0
        watcher = TuningWatcher(self.store, "ekf", monotonic=lambda: now)
        initial = watcher.poll()
        self.assertEqual(watcher.configuration(initial), self.ekf_defaults)
        values = {"version": 0, "schema_version": 3, "values": {"/minimum": 2, "/maximum": 4.1}}
        saved = self.store.save("ekf", values)
        self.assertEqual(watcher.poll(), initial)
        now = 1
        self.assertEqual(watcher.poll(mission_start=initial)["values"], {"/minimum": 1, "/maximum": 4.1})
        self.assertEqual(watcher.poll(), saved)
        saved["values"] = {"/minimum": 0, "/maximum": 0.5}
        committed = self.store.save("ekf", saved)
        now = 2
        self.assertEqual(watcher.poll(mission_start=initial), initial)
        self.assertEqual(watcher.poll(), committed)

    def test_new_section_keeps_independent_revision_and_rejects_bad_step(self):
        write_json(self.ekf_file, {**self.ekf_defaults, "tuning_schema": self.schema})
        file = self.root / "tuning/course.schema.json"
        write_json(file, {"id": "course", "label": "Course", "version": 1,
                          "fields": [{**number("/clearance"), "default": 1.2}]})
        course = self.store.load("course")
        ekf = self.store.load("ekf")
        self.store.save("ekf", ekf)
        self.assertEqual(self.store.load("course"), course)
        with self.assertRaisesRegex(ValueError, "increments"):
            self.store.save("course", {**course, "values": {"/clearance": 1.21}})
        self.store.save("course", course)
        self.assertEqual(self.store.load("ekf")["version"], 1)

    def test_bad_schema_fails_with_a_clear_error(self):
        write_json(self.root / "tuning/bad.schema.json",
                   {"id": "bad", "label": "Bad", "version": 1, "fields": [number("/missing")]})
        with self.assertRaisesRegex(ValueError, "Missing repository default for /missing"):
            load_sections(self.root)


if __name__ == "__main__":
    unittest.main()
