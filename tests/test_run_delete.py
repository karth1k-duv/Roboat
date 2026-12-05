from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from roboat.core.gcs_gateway import lab_route
from roboat.propulsion.recording import TrialConflict, TrialRecorder

START = {"configuration": "minn_kota_pair", "test_type": "straight", "notes": "Delete me"}


class RunDeleteTests(unittest.TestCase):
    def setUp(self):
        self.archive = TemporaryDirectory()
        self.addCleanup(self.archive.cleanup)
        self.root = Path(self.archive.name)
        self.recorder = TrialRecorder(self.root, "test-revision")

    def test_delete_moves_a_finished_run_to_trash_and_hides_it(self):
        run_id = self.recorder.start(START)["active"]["run_id"]
        with self.assertRaises(TrialConflict):
            self.recorder.delete(run_id)
        self.recorder.stop()
        self.assertIn(run_id, [run["run_id"] for run in self.recorder.history()])
        result = self.recorder.delete(run_id)
        self.assertEqual(result["deleted"], run_id)
        self.assertFalse((self.root / run_id).exists())
        self.assertTrue((self.root / result["trash"]).is_dir())
        self.assertNotIn(run_id, [run["run_id"] for run in self.recorder.history()])
        with self.assertRaises(FileNotFoundError):
            self.recorder.delete(run_id)

    def test_rejects_bad_ids(self):
        for bad in ("../x", ".trash", "", None, "a/b"):
            with self.subTest(bad=bad), self.assertRaises((ValueError, FileNotFoundError)):
                self.recorder.delete(bad)

    def test_pilot_forwards_delete_as_a_lab_write(self):
        self.assertEqual(lab_route("POST", "/api/gcs/lab/runs/delete"), "/api/runs/delete")
        self.assertIsNone(lab_route("GET", "/api/gcs/lab/runs/delete"))


if __name__ == "__main__":
    unittest.main()
