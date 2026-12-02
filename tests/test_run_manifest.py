from pathlib import Path
import shutil
import tempfile
import unittest

from roboat.core.run_manifest import initialize, seal, verify


class RunManifestTest(unittest.TestCase):
    def test_seal_verify_copy_and_detect_changes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            run = initialize(root / "runs", "trial-1", "boat", "test", "bench", "practice", {})
            (run / "observations.jsonl").write_text("data\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Seal"):
                verify(run)
            seal(run)
            copy = root / "archive" / "trial-1" / "boat"
            shutil.copytree(run, copy)
            self.assertEqual(verify(copy), 1)
            (copy / "observations.jsonl").write_text("different\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "observations.jsonl"):
                verify(copy)

    def test_reject_traversal_and_existing_run(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            with self.assertRaises(ValueError):
                initialize(root, "../escape", "dock", "test", "bench", "practice", {})
            initialize(root, "run", "dock", "test", "bench", "practice", {})
            with self.assertRaises(FileExistsError):
                initialize(root, "run", "dock", "test", "bench", "practice", {})
