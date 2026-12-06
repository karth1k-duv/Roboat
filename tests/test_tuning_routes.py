from http.client import HTTPConnection
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import unittest

from roboat.core.tuning import TuningStore
from server import Control, PilotServer, TUNING_ROUTE


class RoutesTest(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(TemporaryDirectory()))
        self.store = TuningStore(root / "tuning.json")
        control = Control(100, simulated=True, pilot_password="test-key", simulation_only=True)
        self.server = self.enterContext(PilotServer(("127.0.0.1", 0), control, {}, tuning=self.store))
        thread = Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(self.server.shutdown)

    def request(self, method, path="", body=None, **headers):
        request_headers = {
            "Origin": f"http://127.0.0.1:{self.server.server_port}", "Sec-Fetch-Site": "same-origin",
            "X-Pilot-Password": "test-key", "Content-Type": "application/json", **headers,
        }
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            if isinstance(body, dict):
                body = json.dumps(body)
            connection.request(method, TUNING_ROUTE + path, body=body,
                               headers={key: value for key, value in request_headers.items() if value is not None})
            with connection.getresponse() as response:
                return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_public_reads_and_authenticated_save_reset(self):
        no_password = {"X-Pilot-Password": None, "Origin": None}
        status, listing = self.request("GET", **no_password)
        self.assertEqual(status, 200)
        self.assertIn("perception", {section["id"] for section in listing["sections"]})
        self.assertEqual(self.request("GET", Host="elsewhere.test")[0], 403)
        self.assertEqual(self.request("GET", "/missing")[0], 404)
        self.assertEqual(self.request("GET", "/perception/other")[0], 404)
        status, defaults = self.request("GET", "/perception/defaults", **no_password)
        self.assertEqual(status, 200)
        status, current = self.request("GET", "/perception", **no_password)
        self.assertEqual((status, current), (200, {**defaults, "version": 0}))
        changed = {**current, "values": {**current["values"], "/runtime/merge_m": 0.24}}
        status, saved = self.request("POST", "/perception", changed)
        self.assertEqual((status, saved), (200, {**changed, "version": 1}))
        self.assertEqual(self.request("POST", "/perception", changed)[0], 409)
        self.assertEqual(self.request("POST", "/perception/reset", {"version": 0, "schema_version": 1})[0], 409)
        result = self.request("POST", "/perception/reset", {"version": 1, "schema_version": 1})
        self.assertEqual(result, (200, {**current, "version": 2}))

    def test_both_write_routes_enforce_password_and_strict_browser_origin(self):
        for suffix, body in (
            ("/perception", self.store.load("perception")),
            ("/perception/reset", {"version": 0, "schema_version": 1}),
        ):
            for headers, expected in (
                ({"X-Pilot-Password": None}, 401), ({"X-Pilot-Password": "wrong"}, 401),
                ({"Host": "foreign.test"}, 403), ({"Origin": None}, 403), ({"Origin": "null"}, 403),
                ({"Origin": "http://foreign.test"}, 403), ({"Sec-Fetch-Site": "cross-site"}, 403),
            ):
                with self.subTest(suffix=suffix, headers=headers):
                    self.assertEqual(self.request("POST", suffix, body, **headers)[0], expected)
        self.assertFalse(self.store.path.exists())

    def test_malformed_and_out_of_range_requests_are_400(self):
        for body in ('{"version":0,"version":1}', '{"values":{"key":NaN}}', "[]", "[" * 1000):
            self.assertEqual(self.request("POST", "/perception", body)[0], 400)
        current = self.store.load("perception")
        current["values"]["/runtime/max_age_s"] = 3
        status, result = self.request("POST", "/perception", current)
        self.assertEqual(status, 400)
        self.assertIn("Maximum frame age", result["error"])
        self.assertFalse(self.store.path.exists())


if __name__ == "__main__":
    unittest.main()
