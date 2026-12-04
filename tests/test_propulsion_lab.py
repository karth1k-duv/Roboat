from http.client import HTTPConnection
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import time
import unittest
from unittest.mock import patch

from roboat.core.run_manifest import load_manifest, verify
from roboat.propulsion.acquisition import motor_sample, simulation_samples
from roboat.propulsion.lab import make_server
from roboat.propulsion.recording import TrialConflict, TrialRecorder, records_csv


START = {"configuration": "minn_kota_pair", "test_type": "straight", "notes": "Paired trial"}


class TrialRecordingTests(unittest.TestCase):
    def setUp(self):
        self.archive = TemporaryDirectory()
        self.addCleanup(self.archive.cleanup)
        self.root = Path(self.archive.name)
        self.recorder = TrialRecorder(self.root, "test-revision")

    def test_trial_records_a_validated_archive_and_keeps_measurements_distinct(self):
        started = self.recorder.start(START)["active"]
        run_id = started["run_id"]
        now = time.time()
        self.recorder.ingest(
            "motor", "pilot-status", now, True,
            {"requested_left_pwm": 90, "applied_left_pwm": 85, "provenance": "controller_feedback"},
        )
        self.recorder.ingest(
            "gps", "usb-gnss", now, False,
            {"provenance": "unavailable", "reason": "No fix"},
        )
        self.recorder.ingest_measurement(
            "bench-voltmeter", "propulsion-1", now, {"voltage_v": 12.5}, provenance="measured",
        )
        self.recorder.stop()
        self.assertEqual(verify(self.root / run_id / "boat"), 1)
        run, records = self.recorder.load(run_id)
        self.assertEqual(self.recorder.history(), [run])
        self.assertIsNone(started["motor_id"])
        self.assertEqual(run, {**started, "duration_s": run["duration_s"]})
        self.assertEqual(
            [row.kind for row in records], ["lab_event", "motor", "gps", "measurements", "lab_event"],
        )
        self.assertFalse(records[2].valid)
        self.assertEqual(records[1].data["channel_motor_ids"], {"left": "MK1", "right": "MK2"})
        self.assertEqual(records[3].data["provenance"], "measured")
        self.assertIn("requested_left_pwm", records_csv(records))
        self.assertIn("12.5", records_csv(records))
        self.assertEqual(records[0].revision, "test-revision")

    def test_catalog_supports_all_three_configurations_and_six_motor_ids(self):
        status = self.recorder.snapshot()
        self.assertEqual({item["id"] for item in status["configurations"]},
                         {"minn_kota_pair", "mixed_four", "u92_pair"})
        self.assertEqual({item["id"] for item in status["motors"]},
                         {"MK1", "MK2", "MK3", "MK4", "U92-1", "U92-2"})
        with self.assertRaisesRegex(ValueError, "individual motor"):
            self.recorder.start({**START, "test_type": "individual", "motor_id": "unknown"})
        with self.assertRaisesRegex(ValueError, "individual motor"):
            self.recorder.start({**START, "configuration": "u92_pair", "test_type": "individual", "motor_id": "MK4"})
        with self.assertRaisesRegex(ValueError, "applies to individual diagnostics only"):
            self.recorder.start({**START, "motor_id": "MK4"})

    def test_individual_diagnostics_leave_channel_attribution_unverified(self):
        for motor in ({}, {"motor_id": "MK4"}):
            with self.subTest(motor=motor):
                active = self.recorder.start({**START, "test_type": "individual", **motor})["active"]
                self.assertEqual(active["motor_id"], motor.get("motor_id"))
                self.recorder.ingest("motor", "pilot-status", time.time(), True, {"applied_left_pwm": 10})
                self.recorder.stop()
                _, records = self.recorder.load(active["run_id"])
                self.assertEqual(records[1].data["channel_motor_ids"], {})
                manifest = load_manifest(self.root / active["run_id"] / "boat")
                self.assertEqual(manifest["metadata"]["pwm_attribution"], "Unverified individual motor installation")

    def test_rejects_concurrent_start_and_bounds_recording(self):
        run_id = self.recorder.start(START)["active"]["run_id"]
        with self.assertRaises(TrialConflict):
            self.recorder.start(START)
        with patch("roboat.propulsion.recording.MAX_SAMPLES", 2):
            for index in range(3):
                self.recorder.ingest("gps", "usb-gnss", time.time(), True, {"ground_speed_mps": index})
        self.assertIsNone(self.recorder.snapshot()["active"])
        _, records = self.recorder.load(run_id)
        self.assertEqual(records[-1].data["reason"], "sample_limit")
        self.assertEqual(len(records), 4)

    def test_history_ignores_incomplete_archives_and_checks_sealed_content(self):
        run_id = self.recorder.start(START)["active"]["run_id"]
        self.assertEqual(self.recorder.history(), [])
        with self.assertRaises(FileNotFoundError):
            self.recorder.load(run_id)
        self.recorder.stop()
        with (self.root / run_id / "boat" / "records.jsonl").open("a", encoding="utf-8") as stream:
            stream.write("tampered\n")
        with self.assertRaisesRegex(ValueError, "Changed"):
            self.recorder.load(run_id)

    def test_dashboard_marks_old_observations_stale_and_keeps_raw_evidence(self):
        self.recorder.ingest("gps", "usb-gnss", time.time() - 5, True,
                             {"ground_speed_mps": 1.5, "provenance": "measured"})
        latest = self.recorder.snapshot()["latest"]["gps"]
        self.assertFalse(latest["valid"])
        self.assertEqual(latest["data"]["provenance"], "unavailable")
        self.assertEqual(latest["data"]["reason"], "Stale observation")
        self.assertTrue(self.recorder.latest["gps"].valid)

    def test_invalid_measurement_has_no_record(self):
        with self.assertRaises(ValueError):
            self.recorder.ingest_measurement(
                "meter", "propulsion-1", time.time(), {"current_a": float("nan")}, provenance="measured",
            )
        self.assertIsNone(self.recorder.snapshot()["latest"]["measurements"])


class TrialHTTPTests(unittest.TestCase):
    def setUp(self):
        self.archive = TemporaryDirectory()
        self.addCleanup(self.archive.cleanup)
        self.recorder = TrialRecorder(self.archive.name, "test-revision", simulated=True)
        self.service = make_server(self.recorder, 0)
        thread = Thread(target=self.service.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(self.service.server_close)
        self.addCleanup(self.service.shutdown)
        self.addCleanup(self.recorder.stop)

    def request(self, method, path, body=None, **headers):
        connection = HTTPConnection("127.0.0.1", self.service.server_port, timeout=2)
        try:
            if body is not None:
                headers["Content-Type"] = "application/json"
                body = json.dumps(body)
            connection.request(method, path, body, headers)
            response = connection.getresponse()
            payload = response.read().decode("utf-8")
            return response.status, payload
        finally:
            connection.close()

    def test_recording_and_exports_have_no_motor_control_endpoint(self):
        origin = f"http://127.0.0.1:{self.service.server_port}"
        status, payload = self.request("POST", "/api/start", START, Origin=origin)
        self.assertEqual(status, 200)
        run_id = json.loads(payload)["active"]["run_id"]
        self.recorder.ingest("gps", "simulated-gps", time.time(), True,
                             {"ground_speed_mps": 0.8, "provenance": "simulated"})
        self.assertEqual(self.request("POST", "/api/drive", {"left": 255})[0], 404)
        self.assertEqual(self.request("POST", "/api/stop", {}, Origin=origin)[0], 200)
        list_status, runs = self.request("GET", "/api/runs")
        self.assertEqual(list_status, 200)
        self.assertEqual(json.loads(runs)["runs"][0]["run_id"], run_id)
        csv_status, csv = self.request("GET", f"/api/runs/{run_id}/records.csv")
        self.assertEqual(csv_status, 200)
        self.assertIn("simulated-gps", csv)
        jsonl_status, jsonl = self.request("GET", f"/api/runs/{run_id}/records.jsonl")
        self.assertEqual(jsonl_status, 200)
        self.assertEqual(json.loads(jsonl.splitlines()[1])["data"]["ground_speed_mps"], 0.8)

    def test_host_and_cross_origin_posts_are_rejected(self):
        self.assertEqual(self.request("POST", "/api/start", START, Origin="http://example.com")[0], 403)
        self.assertEqual(self.request("GET", "/api/status", Host="example.com")[0], 403)
        self.assertIsNone(self.recorder.snapshot()["active"])


class AcquisitionTests(unittest.TestCase):
    def test_motor_feedback_keeps_commanded_values_estimates_and_ack_timestamp(self):
        sample = {
            "online": True, "mode_transition": False, "simulated": False, "firmware_armed": True,
            "left": 70, "right": 75, "requested_left_pwm": 85, "requested_right_pwm": 85,
            "motor_sample_seconds": 17.95, "estimated_amps_total": 4.2,
        }
        capture, valid, data = motor_sample(sample, 18.0)
        self.assertEqual(capture, 17.95)
        self.assertTrue(valid)
        self.assertEqual(data["requested_left_pwm"], 85)
        self.assertEqual(data["applied_left_pwm"], 70)
        self.assertEqual(data["estimated_amps_total"], 4.2)
        self.assertNotIn("current_a", data)
        for other in ({"simulated": True}, {"online": False}, {"motor_sample_seconds": 15.0}):
            with self.subTest(other=other):
                _, valid, data = motor_sample({**sample, **other}, 18.0)
                self.assertFalse(valid)
                self.assertIsNone(data["applied_left_pwm"])

    def test_simulation_profiles_are_deterministic_and_include_stop_transition(self):
        before = simulation_samples("stop", "minn_kota_pair", 11)
        after = simulation_samples("stop", "minn_kota_pair", 13)
        self.assertEqual(before, simulation_samples("stop", "minn_kota_pair", 11))
        self.assertGreater(before["motor"]["applied_left_pwm"], 0)
        self.assertEqual(after["motor"]["applied_left_pwm"], 0)
        self.assertGreater(after["gps"]["ground_speed_mps"], 0)
        self.assertEqual(after["gps"]["provenance"], "simulated")


if __name__ == "__main__":
    unittest.main()
