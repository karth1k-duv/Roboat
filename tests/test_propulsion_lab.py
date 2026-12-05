from http.client import HTTPConnection
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from roboat.autonomy.goto import fix_problem
from roboat.autonomy.navigation import read_gps
from roboat.core.run_manifest import load_manifest, verify
from roboat.propulsion import lab
from roboat.propulsion.acquisition import acquire_adapter, motor_sample, poll_motor, simulation_samples
from roboat.propulsion.lab import make_server
from roboat.propulsion.recording import TrialConflict, TrialRecorder, records_csv
from roboat.sensors.gps import iter_gps
from roboat.sensors.oak_imu import iter_oak_imu


START = {"configuration": "minn_kota_pair", "test_type": "straight", "notes": "Paired trial"}


class TrialRecordingTests(unittest.TestCase):
    def setUp(self):
        self.archive = TemporaryDirectory()
        self.addCleanup(self.archive.cleanup)
        self.root = Path(self.archive.name)
        self.recorder = TrialRecorder(self.root, "test-revision")

    def test_gst_receipt_gates_navigation_between_position_fixes(self):
        now = time.time()
        self.recorder.ingest("gps", "usb-gnss", now, True, {
            "fix": True, "latitude_deg": 40.0, "longitude_deg": -86.0,
            "ground_speed_mps": 0.0, "hdop": 1.0,
        })
        before = self.recorder.navigation()
        self.assertIsNone(fix_problem(read_gps(before), now, require_recent_gst=True))
        self.recorder.observe_gst(now + 0.05)
        after = self.recorder.navigation()
        self.assertEqual(after["gps"]["sequence"], before["gps"]["sequence"])
        self.assertEqual(after["gps"]["capture_seconds"], before["gps"]["capture_seconds"])
        self.assertIn("receiver-reported GST", fix_problem(read_gps(after), now + 0.05, require_recent_gst=True))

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

    def test_standalone_page_points_to_ground_control_testing(self):
        status, page = self.request("GET", "/")
        self.assertEqual(status, 200)
        self.assertIn("https://roboat.local/#testing", page)
        self.assertIn("https://10.42.43.1:8443/#testing", page)
        self.assertEqual(self.request("GET", "/propulsion-test.js")[0], 404)

    def test_delete_malformed_manifest_returns_json_and_preserves_the_run(self):
        origin = f"http://127.0.0.1:{self.service.server_port}"
        status, payload = self.request("POST", "/api/start", START, Origin=origin)
        self.assertEqual(status, 200)
        run_id = json.loads(payload)["active"]["run_id"]
        self.recorder.stop()
        path = Path(self.archive.name) / run_id / "boat" / "manifest.json"
        manifest = json.loads(path.read_bytes())
        malformed = [
            *[json.dumps({key: value for key, value in manifest.items() if key != missing})
              for missing in ("schema_version", "files", "metadata")],
            json.dumps({**manifest, "files": []}),
            json.dumps({**manifest, "metadata": {"category": []}}),
            "[" * 1300, "{malformed",
        ]
        for content in malformed:
            with self.subTest(content=content[:80]):
                path.write_text(content)
                status, payload = self.request("POST", "/api/runs/delete", {"run_id": run_id}, Origin=origin)
                self.assertEqual(status, 400)
                self.assertEqual(json.loads(payload), {"error": "Malformed propulsion run manifest."})
                self.assertTrue(path.exists())
                self.assertFalse((Path(self.archive.name) / ".trash").exists())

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

    def test_motor_reports_specific_invalid_reasons(self):
        real = {"online": True, "mode_transition": False, "simulated": False, "left": 0, "right": 0}
        cases = (
            ({"simulated": True}, "Uno not connected: Pilot did not report monitor status."),
            ({"mode_transition": True}, "Pilot is changing mode."),
            ({"online": False}, "Pilot reports no recent Uno serial acknowledgement."),
            ({"motor_sample_seconds": 10}, "Uno controller feedback is older than 1 s."),
            ({"right": 256}, "Pilot status has no applied PWM."),
            ({"simulated": None}, "Pilot must be online in Real time with recent controller feedback."),
        )
        for change, reason in cases:
            with self.subTest(change=change):
                _, valid, data = motor_sample({**real, **change}, 12.0)
                self.assertFalse(valid)
                self.assertEqual(data["reason"], reason)

    def test_motor_heartbeats_unchanged_status_and_publishes_fast_changes(self):
        tick = 0
        shutdown = Event()

        def wait(_seconds):
            nonlocal tick
            tick += 1
            if tick == 39:
                shutdown.set()

        shutdown.wait = wait
        with TemporaryDirectory() as directory:
            recorder = TrialRecorder(directory, "test-revision")
            simulated_snapshots = []

            def status_reader(_port):
                if tick == 22:
                    with patch("roboat.propulsion.recording.time.time", return_value=101.1):
                        simulated_snapshots.append(recorder.snapshot())
                return {"simulated": tick < 22}

            with patch.object(recorder, "ingest", wraps=recorder.ingest) as ingest:
                poll_motor(recorder, shutdown, 8080, status_reader=status_reader,
                           clock=lambda: 100 + tick / 20, monotonic=lambda: tick / 20)
            motor = [call.args for call in ingest.call_args_list if call.args[0] == "motor"]
            self.assertEqual([args[2] for args in motor], [100, 100.5, 101, 101.1, 101.6])
            self.assertTrue(all(not args[3] for args in motor))
            self.assertEqual(simulated_snapshots[0]["source_status"]["motor"], {
                "state": "invalid", "reason": "Uno not connected: Pilot did not report monitor status.",
            })
            self.assertEqual(simulated_snapshots[0]["source_status"]["safety"], {
                "state": "invalid", "reason": "Uno not connected: Pilot did not report monitor status.",
            })
            with patch("roboat.propulsion.recording.time.time", return_value=101.95):
                status = recorder.snapshot()
            self.assertEqual(status["source_status"]["motor"], {
                "state": "invalid", "reason": "Pilot reports no recent Uno serial acknowledgement.",
            })
            self.assertEqual(status["source_status"]["safety"], {"state": "live", "reason": None})
            self.assertEqual(status["latest"]["motor"]["sequence"], 4)

    def test_motor_and_safety_poll_at_20_hz_and_publish_changes_or_heartbeats(self):
        tick = 0
        shutdown = Event()

        def wait(delay):
            nonlocal tick
            self.assertAlmostEqual(delay, 0.05)
            tick += 1
            if tick == 13:
                shutdown.set()

        def status_reader(_port):
            return {
                "simulated": False, "online": True, "mode_transition": False,
                "motor_sample_seconds": 100 + tick / 20,
                "requested_left_pwm": 0, "requested_right_pwm": 0,
                "left": 0, "right": 0, "actuator": {"armed": tick >= 2},
                "firmware_armed": tick >= 1,
            }

        shutdown.wait = wait
        recorder = SimpleNamespace(ingest=Mock(), ingest_sample=Mock())
        poll_motor(recorder, shutdown, 8080, status_reader=status_reader,
                   clock=lambda: 100 + tick / 20, monotonic=lambda: tick * 0.05)
        motor = [call.args for call in recorder.ingest.call_args_list]
        safety = [call.args for call in recorder.ingest_sample.call_args_list]
        self.assertEqual([row[2] for row in motor], [100, 100.05, 100.55])
        self.assertEqual([row[2] for row in safety], [100, 100.05, 100.1, 100.6])
        self.assertTrue(safety[2][4]["actuator_armed"])

    def test_simulation_profiles_are_deterministic_and_include_stop_transition(self):
        before = simulation_samples("stop", "minn_kota_pair", 11)
        after = simulation_samples("stop", "minn_kota_pair", 13)
        self.assertEqual(before, simulation_samples("stop", "minn_kota_pair", 11))
        self.assertGreater(before["motor"]["applied_left_pwm"], 0)
        self.assertEqual(after["motor"]["applied_left_pwm"], 0)
        self.assertGreater(after["gps"]["ground_speed_mps"], 0)
        self.assertEqual(after["gps"]["provenance"], "simulated")


class LabSourceTests(unittest.TestCase):
    def test_recorder_passes_shared_settings_to_the_gps_worker(self):
        done = Event()
        path = Path("sensor-settings.json")
        args = SimpleNamespace(simulate=False, no_pilot=True, pilot_port=8080, gps_port="test-gps",
                               gps_baud=38400, gps_rate_hz=10, sensor_settings=path,
                               zed=False, zed_serial=None, oak_imu=None)
        recorder = SimpleNamespace(idle_reasons={}, observe_gst=Mock())
        with patch.object(lab, "Thread") as thread:
            lab.start_sources(recorder, args, done)
        thread.assert_called_with(target=acquire_adapter,
                                  args=(recorder, done, "gps", "usb-gnss", iter_gps, "test-gps"),
                                  kwargs={"baud": 38400, "rate_hz": 10, "sensor_settings": path,
                                          "on_gst": recorder.observe_gst}, daemon=True)

    def test_oak_imu_starts_the_adapter_and_sets_idle_reasons(self):
        done = Event()
        path = Path("oak-imu.json")
        args = SimpleNamespace(simulate=False, no_pilot=True, pilot_port=8080, gps_port=None,
                               zed=False, zed_serial=None, oak_imu=path)
        recorder = SimpleNamespace(idle_reasons={})
        with patch.object(lab, "Thread") as thread:
            lab.start_sources(recorder, args, done)
        thread.assert_called_with(target=acquire_adapter,
                                  args=(recorder, done, "imu", "OAK-D Pro W IMU", iter_oak_imu, path),
                                  kwargs={}, daemon=True)
        self.assertEqual(thread.return_value.start.call_count, 2)
        self.assertNotIn("imu", recorder.idle_reasons)
        self.assertEqual(recorder.idle_reasons["gps"], "No GPS port configured (--gps-port).")
        for kind in ("motor", "network", "safety"):
            self.assertEqual(recorder.idle_reasons[kind], "Pilot polling is disabled (--no-pilot).")
        args.oak_imu = None
        with patch.object(lab, "Thread"):
            lab.start_sources(recorder, args, done)
        self.assertIn("No IMU adapter running.", recorder.idle_reasons["imu"])

    def test_oak_imu_cannot_be_combined_with_simulation_or_zed(self):
        for other in (["--simulate"], ["--zed"], ["--zed-serial", "42"]):
            with self.subTest(other=other), patch.object(
                sys, "argv", ["lab", "--oak-imu", "oak-imu.json", *other],
            ), patch("sys.stderr") as stderr, self.assertRaises(SystemExit) as raised:
                lab.main()
            self.assertEqual(raised.exception.code, 2)
            self.assertIn("Simulation cannot" if other == ["--simulate"] else "Choose one IMU source",
                          stderr.write.call_args.args[0])


if __name__ == "__main__":
    unittest.main()
