"""Offline checks for shared settings storage and the Ground Control route."""

from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import time
import unittest
from unittest.mock import Mock, patch

from roboat.core.sensor_settings import (
    SensorSettingsStore, SensorSettingsWatcher, SettingsConflict, decode, defaults, validate,
)
from server import Control, PilotServer, SENSOR_SETTINGS_ROUTE


class SensorSettingsTest(unittest.TestCase):
    def setUp(self):
        self.path = Path(self.enterContext(TemporaryDirectory())) / "sensor-settings.json"
        self.store = SensorSettingsStore(self.path)

    def test_missing_file_defaults_and_strict_values(self):
        config = self.store.load()
        self.assertEqual(config["version"], 0)
        self.assertEqual(set(config["settings"]), {"zed1", "zed2", "oak_color", "oak_depth", "oak_imu", "zed_imu", "gps"})
        self.assertTrue(all(value == "max" for fields in config["settings"].values() for value in fields.values()))
        for sensor, field, accepted, rejected in (
            ("zed1", "profile", "HD720@30", "hd720"),
            ("zed2", "profile", "VGA@100", "HD720@15"),
            ("zed1", "preview_fps", 5, 4),
            ("zed2", "preview_fps", 30, 31),
            ("oak_color", "profile", "640x400@60", "1280x720@60"),
            ("oak_color", "preview_fps", 5, 5.0),
            ("oak_depth", "fps", 15, 20),
            ("oak_imu", "rate", 400, 500),
            ("zed_imu", "publish_hz", 50, 51),
            ("gps", "rate_hz", 1, True),
        ):
            with self.subTest(sensor=sensor, field=field):
                settings = defaults()
                settings[sensor][field] = accepted
                validate({"version": 0, "settings": settings})
                settings[sensor][field] = rejected
                with self.assertRaises(ValueError):
                    validate({"version": 0, "settings": settings})
        self.assertEqual(self.store.load(), config)
        self.assertFalse(self.path.exists())

    def test_rejects_unknown_missing_and_duplicate_fields(self):
        def check(mutator):
            config = {"version": 0, "settings": defaults()}
            mutator(config)
            with self.assertRaises(ValueError):
                validate(config)

        check(lambda config: config.update(version=True))
        check(lambda config: config.update(applied={}))
        check(lambda config: config["settings"].pop("gps"))
        check(lambda config: config["settings"]["gps"].update(extra="max"))
        with self.assertRaisesRegex(ValueError, "duplicate"):
            decode(b'{"version":0,"version":1,"settings":{}}')

    def test_one_concurrent_save_wins_and_only_it_is_applied(self):
        apply = Mock()
        first, second = self.store.load(), self.store.load()
        first["settings"]["gps"]["rate_hz"] = 2
        second["settings"]["gps"]["rate_hz"] = 5
        with ThreadPoolExecutor(max_workers=2) as pool:
            pending = [pool.submit(self.store.save, config, apply=apply) for config in (first, second)]
            saved = []
            for result in pending:
                try:
                    saved.append(result.result())
                except SettingsConflict:
                    pass
        self.assertEqual(len(saved), 1)
        self.assertEqual(saved[0]["version"], 1)
        self.assertEqual(decode(self.path.read_bytes()), saved[0])
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])
        apply.assert_called_once_with(saved[0]["settings"])

    def test_watcher_keeps_last_valid_settings_over_bad_replacements(self):
        now = 0
        watcher = SensorSettingsWatcher(self.path, monotonic=lambda: now)
        with self.assertLogs("roboat.core.sensor_settings", level="WARNING") as logs:
            self.assertEqual(watcher.poll(), defaults())
            now = 1
            self.assertEqual(watcher.poll(), defaults())
        self.assertEqual(len(logs.output), 1)
        config = self.store.load()
        config["settings"]["gps"]["rate_hz"] = 2
        self.store.save(config)
        self.assertEqual(watcher.poll()["gps"]["rate_hz"], "max")
        now = 2
        self.assertEqual(watcher.poll()["gps"]["rate_hz"], 2)
        with self.assertLogs("roboat.core.sensor_settings", level="WARNING") as logs:
            self.path.write_text("{invalid", encoding="utf-8")
            for now in (3, 4):
                self.assertEqual(watcher.poll()["gps"]["rate_hz"], 2)
            self.path.unlink()
            for now in (5, 6):
                self.assertEqual(watcher.poll()["gps"]["rate_hz"], 2)
        self.assertEqual(len(logs.output), 2)
        now = 7
        self.store.save(self.store.load())
        self.assertEqual(watcher.poll(), defaults())

    def test_first_save_apply_failure_leaves_no_file_and_can_retry(self):
        config = self.store.load()
        config["settings"]["zed1"]["profile"] = "VGA@30"
        with self.assertRaises(OSError):
            self.store.save(config, apply=Mock(side_effect=[OSError("apply failed"), None]))
        self.assertFalse(self.path.exists())
        self.assertEqual(list(self.path.parent.iterdir()), [])
        self.assertEqual(self.store.load()["version"], 0)
        self.assertEqual(self.store.save(config)["version"], 1)

    def test_replace_failure_reapplies_the_saved_settings(self):
        old = self.store.load()
        old["settings"]["zed1"]["profile"] = "VGA@30"
        previous = self.store.save(old)
        proposed = self.store.load()
        proposed["settings"]["zed1"]["profile"] = "VGA@60"
        apply = Mock()
        with patch("roboat.core.sensor_settings.os.replace", side_effect=OSError("commit failed")):
            with self.assertRaisesRegex(OSError, "commit failed"):
                self.store.save(proposed, apply=apply)
        self.assertEqual([args.args[0] for args in apply.call_args_list], [proposed["settings"], previous["settings"]])
        self.assertEqual(self.store.load(), previous)
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])


class SensorSettingsAPITest(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(TemporaryDirectory()))
        self.store = SensorSettingsStore(root / "sensor-settings.json")
        self.imu = root / "oak-imu.json"
        self.zed = root / "zed1-imu.json"
        self.gateway = Mock()
        self.gateway.overview.return_value = {}
        control = Control(100, simulated=True, pilot_password="test-key", simulation_only=True)
        self.server = self.enterContext(PilotServer(("127.0.0.1", 0), control, {},
                                                    sensor_settings=self.store, oak_imu_path=self.imu,
                                                    zed_imu_dir=root, gcs=self.gateway))
        thread = Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(self.server.shutdown)

    def request(self, method, headers=None, body=None):
        origin = f"http://127.0.0.1:{self.server.server_port}"
        default_headers = {
            "Origin": origin, "Sec-Fetch-Site": "same-origin", "X-Pilot-Password": "test-key",
            "Content-Type": "application/json",
        }
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)
        try:
            connection.request(method, SENSOR_SETTINGS_ROUTE, body=json.dumps(body) if body is not None else None,
                               headers={**default_headers, **(headers or {})})
            with connection.getresponse() as response:
                return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_open_read_authenticated_same_origin_save_and_conflict(self):
        code, current = self.request("GET", {"X-Pilot-Password": ""})
        self.assertEqual(code, 200)
        self.assertEqual(current, {**self.store.load(), "applied": dict.fromkeys(defaults())})
        self.assertEqual(self.request("GET", {"Host": "invalid.test"})[0], 403)
        config = {"version": current["version"], "settings": current["settings"]}
        config["settings"]["zed2"]["profile"] = "VGA@30"
        for headers, expected in (
            ({"X-Pilot-Password": ""}, 401), ({"X-Pilot-Password": "wrong"}, 401),
            ({"Host": "foreign.test"}, 403), ({"Origin": "http://foreign.test"}, 403),
            ({"Sec-Fetch-Site": "cross-site"}, 403),
        ):
            self.assertEqual(self.request("PUT", headers, config)[0], expected)
        self.assertEqual(self.request("PUT", body={"version": 0, "settings": {}})[0], 400)
        self.assertFalse(self.store.path.exists())

        code, saved = self.request("PUT", body=config)
        self.assertEqual(code, 200)
        self.assertEqual(saved["version"], 1)
        self.assertEqual(saved["settings"], config["settings"])
        self.assertEqual(self.request("PUT", body=config)[0], 409)
        self.assertEqual(self.request("GET")[1], saved)

    def test_failed_apply_keeps_existing_file_and_version(self):
        status, saved = self.request("PUT", body=self.store.load())
        self.assertEqual(status, 200)
        original = self.store.path.read_bytes()
        update = self.store.load()
        update["settings"]["zed2"]["profile"] = "VGA@30"
        first, second = Mock(), Mock()
        second.configure.side_effect = [OSError("apply failed"), None, None]
        self.server.camera_previews.update({"/api/camera/1.jpg": first, "/api/camera/2.jpg": second})
        update["settings"]["zed1"]["profile"] = "VGA@60"
        with patch.object(self.server, "applied_sensor_settings", return_value=saved["applied"]):
            self.assertEqual(self.request("PUT", body=update)[0], 500)
            for sensor, camera in (("zed1", first), ("zed2", second)):
                self.assertEqual([call.args[0] for call in camera.configure.call_args_list],
                                 [update["settings"][sensor], saved["settings"][sensor]])
            self.assertEqual(self.store.path.read_bytes(), original)
            self.assertEqual(self.request("GET")[1], saved)
            status, retried = self.request("PUT", body=update)
        self.assertEqual((status, retried["version"]), (200, 2))

    def test_applied_rates_are_live_and_independent_of_a_gps_fix(self):
        now = time.time()
        self.gateway.overview.return_value = {"lab": {"latest": {"gps": {
            "valid": False, "capture_seconds": now, "data": {"status": "no_fix", "configured_rate_hz": 5,
                                                            "observed_rate_hz": 4.9},
        }}}}
        self.imu.write_text(json.dumps({
            "schema_version": 1, "capture_seconds": now,
            "measured_rate_hz": {"accelerometer": 475, "gyroscope": 390},
            "requested_rate_hz": {"accelerometer": 500, "gyroscope": 400},
        }), encoding="utf-8")
        self.zed.write_text(json.dumps({
            "schema_version": 1, "capture_seconds": now - 1.05, "valid": True, "publish_hz": 1,
            "measured_rate_hz": 399, "acceleration_magnitude_mps2": 9.8, "angular_velocity_dps": [0, 0, 0],
        }), encoding="utf-8")
        _, state = self.request("GET")
        self.assertEqual(state["settings"], defaults())
        self.assertEqual(state["applied"]["gps"], {"rate_hz": 5, "observed_rate_hz": 4.9})
        self.assertEqual(state["applied"]["oak_imu"]["measured_rate_hz"]["gyroscope"], 390)
        self.assertEqual(state["applied"]["zed_imu"]["devices"], [
            {"name": "ZED front IMU", "publish_hz": 1, "measured_rate_hz": 399},
        ])
