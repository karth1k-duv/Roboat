"""Regression tests for the general GCS experiment recorder."""

from http.client import HTTPConnection
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
import unittest
from unittest.mock import patch

from roboat.core import run_manifest
from roboat.core.records import Record, write_record
from roboat.propulsion import acquisition, recording
from roboat.propulsion.acquisition import experiment_samples, run_simulation
from roboat.propulsion.analysis import analyze
from roboat.propulsion.lab import make_server
from roboat.propulsion.recording import CATEGORIES, TEST_TYPES, TrialConflict, TrialRecorder, records_csv
from roboat.telemetry.gcs_sources import poll_auxiliary


CAMERA = {"category": "camera", "test_type": "exposure", "notes": "Dock glare", "sources": ["camera"]}
LEGACY = {"configuration": "minn_kota_pair", "test_type": "straight", "notes": "Paired trial"}


def write_legacy_run(root, run_id):
    """Write a sealed archive exactly as the pre-category Propulsion Lab did."""
    metadata = {"configuration": "minn_kota_pair", "test_type": "individual", "motor_id": "MK4", "notes": "old"}
    directory = run_manifest.initialize(root, run_id, "boat", "old-rev", "bench", recording.RULESET, metadata)
    with (directory / "records.jsonl").open("x", encoding="utf-8") as stream:
        for sequence in range(3):
            write_record(stream, Record(run_id, "usb-gnss", sequence, 10.0 + sequence, "old-rev", "gps",
                                        True, {"ground_speed_mps": 1.0, "provenance": "measured"}))
    run_manifest.seal(directory)


class CatalogTests(unittest.TestCase):
    def setUp(self):
        archive = TemporaryDirectory()
        self.addCleanup(archive.cleanup)
        self.root = Path(archive.name)
        self.recorder = TrialRecorder(self.root, "test-revision")

    def test_status_lists_nine_categories_and_keeps_old_fields(self):
        status = self.recorder.snapshot()
        self.assertEqual(
            [row["id"] for row in status["categories"]],
            ["propulsion", "camera", "gps", "imu", "network", "electrical", "computing", "safety", "custom"],
        )
        for row in status["categories"]:
            self.assertEqual(set(row), {"id", "label", "experiments", "sources"})
            self.assertTrue(all(set(item) == {"id", "label"} for item in row["experiments"]))
        propulsion = status["categories"][0]
        self.assertEqual(propulsion["experiments"], list(TEST_TYPES))
        self.assertEqual(propulsion["sources"], ["gps", "imu", "motor", "measurements"])
        for field in ("configurations", "motors", "test_types", "active", "latest", "simulated", "error"):
            self.assertIn(field, status)
        # Real mode publishes no readings until an adapter reports one.
        self.assertEqual(set(status["latest"]),
                         {"gps", "imu", "motor", "measurements", "camera", "network", "system", "safety"})
        self.assertTrue(all(value is None for value in status["latest"].values()))
        status["categories"][0]["experiments"].clear()
        self.assertTrue(CATEGORIES["propulsion"]["experiments"])

    def test_source_status_covers_every_catalog_source(self):
        recorder = self.recorder
        recorder.idle_reasons["imu"] = "No IMU adapter running."
        recorder.ingest_sample("gps", "usb", 100.0, True, {"provenance": "measured"})
        recorder.ingest_sample("motor", "pilot", 98.0, True, {"provenance": "controller_feedback"})
        recorder.ingest_sample("safety", "pilot", 100.0, False,
                               {"provenance": "unavailable", "reason": "Pilot is in Simulation mode."})
        recorder.ingest_sample("network", "pilot", 100.0, False,
                               {"provenance": "unavailable", "status": "offline"})
        recorder.ingest_sample("system", "host", 100.0, False, {"provenance": "unavailable"})
        with patch("roboat.propulsion.recording.time.time", return_value=100.0):
            status = recorder.snapshot()
        reason = "No sensor fitted (voltage, current, RPM, temperature)"
        self.assertEqual(status["source_status"], {
            "gps": {"state": "live", "reason": None},
            "motor": {"state": "stale", "reason": "No update for 2 s"},
            "safety": {"state": "invalid", "reason": "Pilot is in Simulation mode."},
            "network": {"state": "invalid", "reason": "Offline"},
            "system": {"state": "invalid", "reason": "Invalid observation"},
            "measurements": {"state": "not_fitted", "reason": reason},
            "imu": {"state": "not_configured", "reason": "No IMU adapter running."},
            "camera": {"state": "waiting", "reason": "No observation received yet"},
        })
        self.assertIn({"id": "measurements", "label": "Electrical and RPM measurements",
                       "unavailable_reason": reason}, status["source_catalog"])
        self.assertEqual(status["latest"]["motor"]["data"]["reason"], "Stale observation")

    def test_invalid_status_codes_read_as_text_and_heartbeats_stay_current(self):
        recorder = self.recorder
        recorder.ingest_sample("gps", "usb-gnss", 100.0, False, {"provenance": "unavailable", "status": "no_fix"})
        with patch("roboat.propulsion.recording.time.time", return_value=100.5):
            gps = recorder.snapshot()["source_status"]["gps"]
        self.assertEqual(gps, {"state": "invalid", "reason": "Receiver connected; no satellite fix"})
        # An unchanged invalid source that keeps reporting never turns stale.
        for at in (101.0, 101.5, 102.0, 102.5, 103.0, 103.5):
            recorder.ingest_sample("gps", "usb-gnss", at, False, {"provenance": "unavailable", "status": "no_fix"})
        with patch("roboat.propulsion.recording.time.time", return_value=103.9):
            self.assertEqual(recorder.snapshot()["source_status"]["gps"]["state"], "invalid")

    def test_start_validation_is_explicit(self):
        cases = (
            ({**CAMERA, "category": "sonar"}, "category"),
            ({**CAMERA, "test_type": "straight"}, "experiment"),
            ({**CAMERA, "sources": ["gps"]}, "sources available"),
            ({**CAMERA, "sources": []}, "distinct sources"),
            ({**CAMERA, "sources": ["camera", "camera"]}, "distinct sources"),
            ({**CAMERA, "sources": "camera"}, "distinct sources"),
            ({**CAMERA, "configuration": "minn_kota_pair"}, "propulsion trials only"),
            ({**CAMERA, "notes": "x" * 1001}, "1000"),
            ({**CAMERA, "drive": {"left": 255}}, "unknown"),
            ({**CAMERA, "metadata": {"bad key": 1}}, "Metadata names"),
            ({**CAMERA, "metadata": {"nested": {"a": 1}}}, "Metadata values"),
            ({**CAMERA, "metadata": {"value": float("nan")}}, "Metadata values"),
            ({**LEGACY, "category": "propulsion", "sources": ["camera"]}, "sources available"),
        )
        for request, message in cases:
            with self.subTest(request=request), self.assertRaisesRegex(ValueError, message):
                self.recorder.start(request)
        self.assertIsNone(self.recorder.snapshot()["active"])
        self.assertEqual(list(self.root.iterdir()), [])


class AuxiliarySourceTests(unittest.TestCase):
    def test_network_is_polled_twice_per_system_and_camera_sample(self):
        seconds = 0
        done = Event()
        paths = []
        rows = []

        def wait(delay):
            nonlocal seconds
            seconds += delay
            if seconds == 2:
                done.set()

        def get(_port, path):
            paths.append((seconds, path))
            if path == "/api/gcs/cameras":
                return {"cameras": [{"name": "OAK", "valid": True}]}
            if seconds == 1.5:
                raise OSError("offline")
            return {"simulated": True}

        done.wait = wait
        recorder = TrialRecorder(".", "test-revision")
        with patch.object(recorder, "ingest_sample", side_effect=lambda *row: rows.append(row)), patch(
            "roboat.telemetry.gcs_sources.SystemHealth.sample", return_value={"cpu_percent": 12},
        ):
            poll_auxiliary(recorder, done, 8080, get=get, clock=lambda: 100 + seconds,
                           monotonic=lambda: seconds)
        self.assertEqual([at for at, path in paths if path == "/api/status"], [0, 0.5, 1, 1.5])
        for kind in ("system", "camera"):
            self.assertEqual([row[2] for row in rows if row[0] == kind], [100, 101])
        network = [row[2:] for row in rows if row[0] == "network"]
        self.assertEqual([row[0] for row in network], [100, 100.5, 101, 101.5])
        self.assertEqual([row[1] for row in network], [True, True, True, False])
        self.assertEqual(network[-1][2]["reason"], "Pilot status is unreachable")
        self.assertFalse(any(row[0] == "safety" for row in rows))

    def test_motor_poll_publishes_monitor_changes_and_missing_feedback(self):
        tick = 0
        done = Event()
        warning = "Unexpected Uno feedback."
        disconnect_reasons = ("Uno link timed out.", "Uno port unavailable.")

        def wait(delay):
            nonlocal tick
            self.assertAlmostEqual(delay, 0.05)
            tick += 1
            if tick == 17:
                done.set()

        def status_reader(_port):
            if tick == 16:
                raise OSError("offline")
            if tick == 15:
                return {"simulated": True}
            uno = {
                "mode": "monitor", "connected": tick < 13, "last_reply_seconds": 99.99 + tick / 20,
                "applied": [0, 0], "u92_applied": [0, 0], "firmware_armed": False,
                "warning": warning if tick >= 2 else None,
            }
            if tick >= 13:
                uno["reason"] = disconnect_reasons[tick - 13]
            return {"simulated": True, "uno": uno}

        done.wait = wait
        recorder = TrialRecorder(".", "test-revision")
        with patch.object(recorder, "ingest") as ingest, patch.object(recorder, "ingest_sample") as ingest_sample:
            acquisition.poll_motor(recorder, done, 8080, status_reader=status_reader,
                                   clock=lambda: 100 + tick / 20, monotonic=lambda: tick / 20)

        motor = [call.args for call in ingest.call_args_list]
        safety = [call.args for call in ingest_sample.call_args_list]
        for rows in (motor, safety):
            # ACK-only changes wait for the heartbeat. Warnings and reasons publish immediately.
            self.assertEqual([round(row[2], 2) for row in rows],
                             [99.99, 100.09, 100.59, 100.65, 100.7, 100.75, 100.8])
            self.assertEqual([row[1] for row in rows[:5]], ["uno-monitor"] * 5)
            self.assertEqual([row[3] for row in rows], [True, True, True, False, False, False, False])
            self.assertEqual(rows[1][4]["warning"], warning)
            self.assertEqual([row[4]["reason"] for row in rows[3:5]], list(disconnect_reasons))
            self.assertEqual(rows[5][4]["reason"], "Uno not connected: Pilot did not report monitor status.")
        self.assertEqual(safety[5][4]["provenance"], "unavailable")
        self.assertEqual(safety[-1][1], "pilot-state")
        self.assertEqual(safety[-1][4], {"provenance": "unavailable", "reason": "Pilot status is unreachable."})


class ExperimentRecordingTests(unittest.TestCase):
    def setUp(self):
        archive = TemporaryDirectory()
        self.addCleanup(archive.cleanup)
        self.root = Path(archive.name)
        self.recorder = TrialRecorder(self.root, "test-revision")
        self.addCleanup(self.recorder.stop)

    def test_non_propulsion_trial_filters_sources_and_records_annotations(self):
        active = self.recorder.start({**CAMERA, "metadata": {"operator": "KD", "lux": 1200}})["active"]
        run_id = active["run_id"]
        self.assertTrue(run_id.startswith("camera-"))
        self.assertEqual((active["category"], active["test_type"], active["sources"]),
                         ("camera", "exposure", ["camera"]))
        self.assertIsNone(active["configuration"])
        now = time.time()
        self.recorder.ingest_sample("camera", "zed-health", now, True,
                                    {"frame_rate_hz": 29.8, "provenance": "measured"})
        # Not selected for this recording: visible live but not archived.
        self.recorder.ingest_sample("imu", "zed-imu", now, True, {"yaw_rate_dps": 1.0, "provenance": "measured"})
        self.recorder.ingest("motor", "pilot-status", now, True, {"applied_left_pwm": 10})
        self.assertEqual(self.recorder.snapshot()["latest"]["imu"]["data"]["yaw_rate_dps"], 1.0)
        state = self.recorder.marker("  Sun behind cloud ")
        self.assertEqual(state["events"][-1]["label"], "Sun behind cloud")
        self.recorder.note("Lens wiped")
        self.recorder.stop()

        self.assertEqual(run_manifest.verify(self.root / run_id / "boat"), 1)
        manifest = run_manifest.load_manifest(self.root / run_id / "boat")
        self.assertEqual(manifest["ruleset"], recording.GENERIC_RULESET)
        self.assertEqual(manifest["metadata"]["operator_metadata"], {"operator": "KD", "lux": 1200})
        run, records = self.recorder.load(run_id)
        self.assertIsNone(active["duration_s"])
        self.assertGreaterEqual(run["duration_s"], 0)
        self.assertEqual(run, {**active, "duration_s": run["duration_s"]})
        self.assertEqual([row.kind for row in records],
                         ["lab_event", "camera", "lab_event", "lab_event", "lab_event"])
        self.assertEqual([row.data["event"] for row in records if row.kind == "lab_event"],
                         ["recording_started", "marker", "note", "recording_stopped"])
        self.assertEqual(records[2].data["label"], "Sun behind cloud")
        self.assertEqual(records[3].data["text"], "Lens wiped")
        self.assertEqual(records[-1].data["observation_count"], 1)
        self.assertTrue(all(row.source == "gcs-recorder" for row in records if row.kind == "lab_event"))
        self.assertIn("zed-health", records_csv(records))
        report = analyze(records)
        self.assertIsNone(report["metrics"]["peak_speed_mps"])
        self.assertEqual(report["quality"]["camera"], {"valid": 1, "total": 1})

    def test_category_defaults_to_all_its_sources(self):
        active = self.recorder.start({"category": "safety", "test_type": "stop_response"})["active"]
        self.assertEqual(active["sources"], ["safety", "motor", "network"])
        self.assertEqual(active["notes"], "")

    def test_annotations_require_an_active_bounded_recording(self):
        with self.assertRaises(TrialConflict):
            self.recorder.marker("orphan")
        self.recorder.start(CAMERA)
        for label in ("", "   ", "x" * 201, 5, None):
            with self.subTest(label=label), self.assertRaises(ValueError):
                self.recorder.marker(label)
        with patch("roboat.propulsion.recording.MAX_EVENTS", 2):
            self.recorder.marker("one")
            self.recorder.note("two")
            with self.assertRaises(TrialConflict):
                self.recorder.marker("three")

    def test_sample_ingest_rejects_unbounded_or_mock_readings_in_real_mode(self):
        now = time.time()
        cases = (
            ("sonar", "adapter", now, True, {"provenance": "measured"}),
            ("camera", "", now, True, {"provenance": "measured"}),
            ("camera", "adapter", float("inf"), True, {"provenance": "measured"}),
            ("camera", "adapter", now, True, {"value": 1}),
            ("camera", "adapter", now, True, {"provenance": "unavailable"}),
            ("camera", "adapter", now, True, {"provenance": "simulated"}),
            ("camera", "adapter", now, True, {"value": float("nan"), "provenance": "measured"}),
            ("camera", "adapter", now, True, {"blob": "x" * 5000, "provenance": "measured"}),
            ("measurements", "meter", now, True, {"voltage_v": 12.0, "asset_id": "nope", "provenance": "measured"}),
        )
        for case in cases:
            with self.subTest(case=case[:2]), self.assertRaises(ValueError):
                self.recorder.ingest_sample(*case)
        self.assertTrue(all(value is None for value in self.recorder.snapshot()["latest"].values()))
        self.recorder.ingest_sample("network", "ping", now, False, {"provenance": "unavailable", "reason": "No route"})
        self.assertFalse(self.recorder.snapshot()["latest"]["network"]["valid"])

    def test_simulator_rejects_hardware_provenance(self):
        simulated = TrialRecorder(self.root, "test-revision", simulated=True)
        with self.assertRaisesRegex(ValueError, "simulator"):
            simulated.ingest_sample("system", "tegrastats", time.time(), True, {"provenance": "measured"})
        simulated.ingest_sample("system", "sim", time.time(), True, {"cpu_percent": 4, "provenance": "simulated"})
        self.assertEqual(simulated.snapshot()["latest"]["system"]["data"]["provenance"], "simulated")

    def test_sample_limit_applies_to_generic_recordings(self):
        run_id = self.recorder.start({"category": "network", "test_type": "latency"})["active"]["run_id"]
        with patch("roboat.propulsion.recording.MAX_SAMPLES", 2):
            for index in range(3):
                self.recorder.ingest_sample("network", "ping", time.time(), True,
                                            {"round_trip_ms": index, "provenance": "measured"})
        self.assertIsNone(self.recorder.snapshot()["active"])
        self.assertEqual(self.recorder.load(run_id)[1][-1].data["reason"], "sample_limit")

    def test_replay_pages_are_bounded_and_require_sealed_runs(self):
        run_id = self.recorder.start({"category": "gps", "test_type": "static_drift"})["active"]["run_id"]
        with self.assertRaises(FileNotFoundError):
            self.recorder.replay(run_id)
        for index in range(5):
            self.recorder.ingest_sample("gps", "usb-gnss", 100.0 + index, True,
                                        {"fix": True, "provenance": "measured"})
        self.recorder.stop()
        first = self.recorder.replay(run_id, 0, 3)
        self.assertEqual((first["total"], first["next_offset"], len(first["records"])), (7, 3, 3))
        self.assertEqual(first["records"][0]["data"]["event"], "recording_started")
        last = self.recorder.replay(run_id, first["next_offset"], 500)
        self.assertEqual((len(last["records"]), last["next_offset"]), (4, None))
        self.assertEqual(self.recorder.replay(run_id, 50, 10)["records"], [])
        for offset, limit in ((-1, 10), (0, 0), (0, 501), ("0", 10)):
            with self.subTest(offset=offset, limit=limit), self.assertRaises(ValueError):
                self.recorder.replay(run_id, offset, limit)

    def test_legacy_archive_and_start_remain_propulsion(self):
        old_id = "propulsion-20240101-000000-0123abcd"
        write_legacy_run(self.root, old_id)
        old = self.recorder.history()[0]
        self.assertEqual((old["category"], old["configuration"], old["motor_id"], old["sources"]),
                         ("propulsion", "minn_kota_pair", "MK4", ["gps", "imu", "motor", "measurements"]))
        old_summary, old_records = self.recorder.load(old_id)
        self.assertEqual(old_summary, old)
        replay = self.recorder.replay(old_id)
        self.assertEqual((replay["run"], replay["total"]), (old, 3))
        self.assertIn(f"{old_id},usb-gnss,0,", records_csv(old_records))
        active = self.recorder.start(LEGACY)["active"]
        self.assertRegex(active["run_id"], r"\A[a-z]+-\d{4}-\d{2}-\d{2}-\d{6}-[0-9a-f]{4}\Z")
        self.assertRegex(active["run_id"], r"\A[A-Za-z0-9][A-Za-z0-9_-]{0,79}\Z")
        self.assertEqual(active["category"], "propulsion")
        self.recorder.ingest("motor", "pilot-status", time.time(), True, {"applied_left_pwm": 10})
        self.recorder.stop()
        explicit = self.recorder.start({**LEGACY, "category": "propulsion", "sources": ["gps"]})["active"]
        self.recorder.ingest("motor", "pilot-status", time.time(), True, {"applied_left_pwm": 10})
        self.recorder.stop()
        camera = self.recorder.start(CAMERA)["active"]
        self.recorder.stop()
        history = self.recorder.history()
        self.assertEqual([row["run_id"] for row in history],
                         [camera["run_id"], explicit["run_id"], active["run_id"], old["run_id"]])
        records = self.recorder.load(active["run_id"])[1]
        self.assertEqual(records[1].data["channel_motor_ids"], {"left": "MK1", "right": "MK2"})
        self.assertEqual([row.kind for row in self.recorder.load(explicit["run_id"])[1]],
                         ["lab_event", "lab_event"])
        manifest = run_manifest.load_manifest(self.root / active["run_id"] / "boat")
        self.assertEqual(manifest["ruleset"], recording.RULESET)
        self.assertEqual(manifest["metadata"]["catalog_version"], 1)

    def test_summary_labels_and_duration(self):
        manifest = {
            "run_id": "propulsion-2026-12-03-223553-e7be", "revision": "test-revision", "run_type": "bench",
            "started_utc": "2026-12-03T22:35:53+00:00", "sealed_utc": "2026-12-03T22:36:35.260000+00:00",
            "metadata": {"test_type": "straight", "notes": ""},
        }
        summary = recording.summarize(manifest)
        self.assertEqual((summary["category_label"], summary["test_type_label"], summary["duration_s"]),
                         ("Propulsion", "Straight-line speed", 42.3))
        manifest["metadata"]["test_type"] = "retired_test"
        self.assertEqual(recording.summarize(manifest)["test_type_label"], "retired_test")
        manifest["metadata"]["category"] = "retired_category"
        manifest["sealed_utc"] = "invalid"
        summary = recording.summarize(manifest)
        self.assertEqual((summary["category_label"], summary["test_type_label"], summary["duration_s"]),
                         ("retired_category", "retired_test", None))
        del manifest["sealed_utc"]
        self.assertIsNone(recording.summarize(manifest)["duration_s"])

    def test_history_finishes_cutoff_second_across_both_run_name_formats(self):
        old_id = "propulsion-20261203-223553-e7be05b2"
        new_id = "propulsion-2026-12-03-223553-e7be"
        later_ids = [f"propulsion-2026-12-03-223554-{index:04x}" for index in range(99)]
        metadata = {"test_type": "straight", "notes": ""}
        starts = {old_id: "53.1", new_id: "53.9", **dict.fromkeys(later_ids, "54.0")}
        for run_id, started in starts.items():
            with patch.object(run_manifest, "utc_now", return_value=f"2026-12-03T22:35:{started}+00:00"):
                directory = run_manifest.initialize(self.root, run_id, "boat", "rev", "bench", recording.RULESET, metadata)
                run_manifest.seal(directory)
        history_ids = [run["run_id"] for run in self.recorder.history()]
        self.assertEqual(len(history_ids), 100)
        self.assertEqual(history_ids[-1], new_id)
        self.assertCountEqual(history_ids[:-1], later_ids)


class SimulationTests(unittest.TestCase):
    def test_experiment_samples_are_deterministic_and_labeled_simulated(self):
        for category in CATEGORIES:
            if category == "propulsion":
                continue
            for experiment in CATEGORIES[category]["experiments"]:
                samples = experiment_samples(category, experiment["id"], 9)
                self.assertEqual(samples, experiment_samples(category, experiment["id"], 9))
                self.assertTrue(set(CATEGORIES[category]["sources"]) <= set(samples))
                self.assertTrue(all(data["provenance"] == "simulated" for data in samples.values()))
        self.assertTrue(experiment_samples("safety", "stop_response", 20)["safety"]["stop_requested"])

    def test_simulation_thread_records_only_selected_sources(self):
        with TemporaryDirectory() as archive:
            recorder = TrialRecorder(archive, "test-revision", simulated=True)
            run_id = recorder.start({"category": "computing", "test_type": "cpu_load"})["active"]["run_id"]
            shutdown = Event()
            with patch.object(acquisition, "SIM_PERIOD_SECONDS", 0.01):
                worker = Thread(target=run_simulation, args=(recorder, shutdown), daemon=True)
                worker.start()
                deadline = time.time() + 2
                while recorder.active and recorder.active.count < 3 and time.time() < deadline:
                    time.sleep(0.01)
                shutdown.set()
                worker.join(2)
            recorder.stop()
            records = recorder.load(run_id)[1]
            kinds = {row.kind for row in records}
            self.assertEqual(kinds, {"lab_event", "system"})
            self.assertTrue(all(row.data["provenance"] == "simulated" for row in records if row.kind == "system"))
            self.assertTrue(recorder.history()[0]["simulated"])


class ExperimentHTTPTests(unittest.TestCase):
    def setUp(self):
        archive = TemporaryDirectory()
        self.addCleanup(archive.cleanup)
        self.recorder = TrialRecorder(archive.name, "test-revision", simulated=True)
        self.service = make_server(self.recorder, 0)
        thread = Thread(target=self.service.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(self.service.server_close)
        self.addCleanup(self.service.shutdown)
        self.addCleanup(self.recorder.stop)
        self.origin = f"http://127.0.0.1:{self.service.server_port}"

    def request(self, method, path, body=None):
        connection = HTTPConnection("127.0.0.1", self.service.server_port, timeout=2)
        headers = {"Origin": self.origin} if method == "POST" else {}
        try:
            if body is not None:
                headers["Content-Type"] = "application/json"
                body = json.dumps(body)
            connection.request(method, path, body, headers)
            response = connection.getresponse()
            payload = response.read().decode("utf-8")
            if response.getheader("Content-Type", "").startswith("application/json"):
                payload = json.loads(payload)
            return response.status, payload
        finally:
            connection.close()

    def test_generic_trial_markers_and_replay_over_http(self):
        status, state = self.request("GET", "/api/status")
        self.assertEqual(status, 200)
        self.assertEqual(len(state["categories"]), 9)
        self.assertEqual(self.request("POST", "/api/marker", {"label": "early"})[0], 409)
        status, state = self.request("POST", "/api/start", {**CAMERA, "sources": ["camera", "system"]})
        self.assertEqual(status, 200)
        run_id = state["active"]["run_id"]
        self.assertEqual(state["active"]["category"], "camera")
        self.assertEqual(self.request("POST", "/api/marker", {"label": "glare", "extra": 1})[0], 400)
        self.assertEqual(self.request("POST", "/api/marker", {"label": "glare"})[1]["events"][0]["label"], "glare")
        self.assertEqual(self.request("POST", "/api/note", {"text": "cloud"})[0], 200)
        self.recorder.ingest_sample("camera", "simulated-camera", time.time(), True,
                                    {"frame_rate_hz": 30, "provenance": "simulated"})
        self.assertEqual(self.request("POST", "/api/stop", {})[0], 200)

        status, runs = self.request("GET", "/api/runs")
        self.assertEqual(runs["runs"][0]["category"], "camera")
        status, page = self.request("GET", f"/api/runs/{run_id}/replay.json?offset=0&limit=2")
        self.assertEqual(status, 200)
        self.assertEqual((page["total"], page["next_offset"], len(page["records"])), (5, 2, 2))
        status, page = self.request("GET", f"/api/runs/{run_id}/replay.json?offset=2")
        self.assertEqual((page["next_offset"], [row["kind"] for row in page["records"]]),
                         (None, ["lab_event", "camera", "lab_event"]))
        for query in ("limit=0", "limit=501", "offset=-1", "offset=1&offset=2", "page=1", "limit=1e3"):
            with self.subTest(query=query):
                self.assertEqual(self.request("GET", f"/api/runs/{run_id}/replay.json?{query}")[0], 400)
        self.assertEqual(self.request("GET", "/api/runs/missing-run/replay.json")[0], 404)
        for name in ("records.csv", "records.jsonl", "report.json"):
            with self.subTest(name=name):
                self.assertEqual(self.request("GET", f"/api/runs/{run_id}/{name}")[0], 200)
        status, report = self.request("GET", f"/api/runs/{run_id}/report.json")
        self.assertEqual(report["run"]["category"], "camera")

    def test_legacy_start_without_category_is_propulsion(self):
        status, state = self.request("POST", "/api/start", LEGACY)
        self.assertEqual(status, 200)
        self.assertEqual(state["active"]["category"], "propulsion")
        self.assertEqual(self.request("POST", "/api/drive", {"left": 255})[0], 404)
        self.assertEqual(self.request("POST", "/api/stop", {})[0], 200)


class DurationTest(unittest.TestCase):
    def test_clock_step_never_yields_a_negative_duration(self):
        from roboat.propulsion.recording import _duration_s
        self.assertEqual(_duration_s({"started_utc": "2026-12-03T22:00:00+00:00", "sealed_utc": "2026-12-03T22:00:42+00:00"}), 42.0)
        self.assertIsNone(_duration_s({"started_utc": "2026-12-03T22:01:00+00:00", "sealed_utc": "2026-12-03T22:00:00+00:00"}))


if __name__ == "__main__":
    unittest.main()
