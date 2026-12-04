from copy import deepcopy
from http.client import HTTPConnection
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import unittest

from roboat.core.mounts import (
    KNOWN_SENSORS,
    REPO_DEFAULT,
    Mount,
    MountConflict,
    MountStore,
    degrees_to_radians,
    inches_to_meters,
    inverse_transform_matrix,
    load_config,
    transform_matrix,
    transform_point,
    validate_config,
)
from server import Control, PilotServer


def repo_config():
    return json.loads(REPO_DEFAULT.read_text(encoding="utf-8"))


class TransformTest(unittest.TestCase):
    def assertPointAlmostEqual(self, actual, expected):
        for coordinate, target in zip(actual, expected, strict=True):
            self.assertAlmostEqual(coordinate, target)

    def test_identity_transform(self):
        mount = Mount("gps", (0, 0, 0), (0, 0, 0))
        self.assertEqual(transform_matrix(mount), (
            (1, 0, 0, 0),
            (0, 1, 0, 0),
            (0, 0, 1, 0),
            (0, 0, 0, 1),
        ))
        self.assertEqual(transform_point(mount, (1, -2, 3)), (1, -2, 3))

    def test_oak_points_to_starboard(self):
        oak = load_config(REPO_DEFAULT).mounts["oak"]
        matrix = transform_matrix(oak)
        self.assertPointAlmostEqual(tuple(row[0] for row in matrix[:3]), (0, -1, 0))
        self.assertPointAlmostEqual(transform_point(matrix, (1, 0, 0)), (0, -1.508, 0.0127))

    def test_inverse_transform_round_trip(self):
        angles = tuple(map(degrees_to_radians, (30, -25, 120)))
        mount = Mount("zed_front", (0.8, -0.3, 0.1), angles)
        point = (1.2, -3.4, 5.6)
        boat_point = transform_point(mount, point)
        self.assertPointAlmostEqual(transform_point(inverse_transform_matrix(mount), boat_point), point)

    def test_unit_conversions(self):
        self.assertEqual(inches_to_meters(1), 0.0254)
        self.assertAlmostEqual(inches_to_meters(-20), -0.508)
        self.assertAlmostEqual(degrees_to_radians(-90), -math.pi / 2)
        self.assertAlmostEqual(degrees_to_radians(360), 2 * math.pi)


class ValidationTest(unittest.TestCase):
    def test_repo_default_loads(self):
        config = load_config(REPO_DEFAULT)
        self.assertEqual(config.version, 1)
        self.assertEqual(config.frame["origin"], "top_deck_center")
        self.assertTrue(KNOWN_SENSORS <= config.mounts.keys())

    def test_invalid_numeric_values(self):
        for field, value, message in (
            ("position_m", float("nan"), "finite numbers"),
            ("rpy_deg", float("inf"), "finite numbers"),
            ("position_m", True, "finite numbers"),
            ("position_m", -10.01, "between -10 and 10"),
            ("rpy_deg", 400, "between -360 and 360"),
        ):
            with self.subTest(field=field, value=value):
                config = repo_config()
                config["sensors"]["oak"][field][0] = value
                with self.assertRaisesRegex(ValueError, message):
                    validate_config(config)

    def test_required_sensor_and_sensor_shape(self):
        config = repo_config()
        sensor = config["sensors"].pop("gps")
        with self.assertRaisesRegex(ValueError, "Missing required sensors: gps"):
            validate_config(config)

        config["sensors"]["gps"] = sensor
        config["sensors"]["Bad-ID"] = sensor.copy()
        with self.assertRaisesRegex(ValueError, "Sensor IDs"):
            validate_config(config)

        del config["sensors"]["Bad-ID"]
        sensor["label"] = "GPS"
        with self.assertRaisesRegex(ValueError, "exactly position_m and rpy_deg"):
            validate_config(config)

    def test_accepts_additional_sensor_at_limits(self):
        config = repo_config()
        config["sensors"]["lidar_1"] = {"position_m": [10, -10, 0], "rpy_deg": [-360, 0, 360]}
        lidar = validate_config(config).mounts["lidar_1"]
        self.assertEqual(lidar.position_m, (10, -10, 0))
        self.assertEqual(lidar.rpy_rad, (-2 * math.pi, 0, 2 * math.pi))


class MountStoreTest(unittest.TestCase):
    def test_save_archives_fallback_and_active_versions(self):
        with TemporaryDirectory() as directory:
            active = Path(directory) / "config" / "sensor-mounts.json"
            store = MountStore(active, REPO_DEFAULT)
            default = store.load()
            self.assertEqual(default["source"], "default")
            self.assertEqual(default["versions"], [])
            self.assertFalse(active.exists())

            second = store.save({**default, "name": "bench", "client_metadata": "discard"})
            self.assertEqual(second["source"], "active")
            self.assertEqual(second["version"], 2)
            self.assertEqual(second["versions"], [1])
            self.assertEqual(active.with_name("sensor-mounts.v1.json").read_bytes(), REPO_DEFAULT.read_bytes())
            second_bytes = active.read_bytes()
            persisted = json.loads(second_bytes)
            self.assertEqual(set(persisted), {"version", "name", "frame", "sensors"})
            self.assertEqual(persisted["name"], "bench")

            third = store.save({**second, "name": "dock"})
            self.assertEqual(third["version"], 3)
            self.assertEqual(store.versions(), [1, 2])
            self.assertEqual(active.with_name("sensor-mounts.v2.json").read_bytes(), second_bytes)
            self.assertEqual(store.load(), third)
            with self.assertRaises(MountConflict):
                store.save(second)
            self.assertEqual(store.load(), third)


class MountAPITest(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(TemporaryDirectory())
        store = MountStore(Path(directory) / "sensor-mounts.json", REPO_DEFAULT)
        control = Control(100, simulated=True, pilot_password="test-key", simulation_only=True)
        self.server = self.enterContext(PilotServer(("127.0.0.1", 0), control, {}, mounts=store))
        worker = Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(self.server.shutdown)
        self.origin = f"http://127.0.0.1:{self.server.server_port}"

    def request(self, method, body=None, headers=None):
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)
        try:
            sent = {"Content-Type": "application/json"} if body is not None else {}
            sent.update(headers or {})
            connection.request(method, "/api/gcs/mounts", json.dumps(body) if body is not None else None, sent)
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_get_and_authenticated_same_origin_put(self):
        status, loaded = self.request("GET")
        self.assertEqual(status, 200)
        self.assertEqual(loaded["version"], 1)
        self.assertEqual(loaded["source"], "default")
        config = {key: loaded[key] for key in ("version", "name", "frame", "sensors")}

        for headers, expected in (
            ({"Origin": self.origin}, 401),
            ({"Origin": self.origin, "X-Pilot-Password": "wrong"}, 401),
            ({"X-Pilot-Password": "test-key"}, 403),
            ({"Origin": "http://localhost", "X-Pilot-Password": "test-key"}, 403),
        ):
            with self.subTest(headers=headers):
                self.assertEqual(self.request("PUT", config, headers)[0], expected)

        authorized = {"Origin": self.origin, "X-Pilot-Password": "test-key"}
        status, saved = self.request("PUT", config, authorized)
        self.assertEqual(status, 200)
        self.assertEqual(saved["version"], loaded["version"] + 1)
        self.assertEqual(saved["versions"], [1])
        self.assertEqual(self.request("PUT", config, authorized)[0], 409)

        invalid = deepcopy({**config, "version": saved["version"]})
        invalid["sensors"]["gps"]["position_m"][1] = 11
        status, error = self.request("PUT", invalid, authorized)
        self.assertEqual(status, 400)
        self.assertIn("gps position_m", error["error"])
        self.assertEqual(self.request("GET"), (200, saved))


if __name__ == "__main__":
    unittest.main()
