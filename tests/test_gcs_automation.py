from contextlib import ExitStack
from http.client import HTTPConnection
import json
from threading import Thread
import time
import unittest

from roboat.simulation.virtual_vessel import AutomationRunner, to_geo
from server import Control, PilotServer


class AutomationHttpTest(unittest.TestCase):
    path = "/api/gcs/automation/"
    password = "test-key"

    def setUp(self):
        scope = ExitStack()
        self.addCleanup(scope.close)
        self.control = Control(100, simulated=True, pilot_password=self.password, simulation_only=True)
        self.anchor = None
        self.runner = AutomationRunner(anchor_provider=lambda: self.anchor)
        scope.callback(self.runner.close)
        self.server = scope.enter_context(PilotServer(("127.0.0.1", 0), self.control, {}, automation=self.runner))
        worker = Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        worker.start()
        scope.callback(worker.join)
        scope.callback(self.server.shutdown)
        lat, lon = to_geo(0, 25)
        self.plan = {"waypoints": [{"lat": lat, "lon": lon}], "arrival_radius_m": 2, "speed_limit": 0.5}
        self.browser_headers = {"Origin": f"http://127.0.0.1:{self.server.server_port}",
                                "Sec-Fetch-Site": "same-origin"}

    def call(self, method, action, *, password=None, body=None, headers=None, raw=None):
        sent = dict(headers or {})
        if password is not None:
            sent["X-Pilot-Password"] = password
        if method == "POST":
            sent["Content-Type"] = "application/json"
            if raw is None and body is not None:
                raw = json.dumps(body)
        conn = HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)
        try:
            conn.request(method, self.path + action, raw, sent)
            response = conn.getresponse()
            return response.status, json.loads(response.read())
        finally:
            conn.close()

    def post(self, action, body=None):
        return self.call("POST", action, password=self.password, body=body, headers=self.browser_headers)

    def state(self):
        status, state = self.call("GET", "state")
        self.assertEqual(status, 200)
        return state

    def pilot_outputs(self):
        return self.control.target, self.control.u92_target, self.control.serial_target()

    def test_commands_require_the_pilot_password(self):
        for action in ("plan", "start", "pause", "stop"):
            for password in (None, "wrong-key"):
                with self.subTest(action=action, password=password):
                    body = self.plan if action == "plan" else {}
                    status, reply = self.call("POST", action, body=body, password=password)
                    self.assertEqual(status, 401)
                    self.assertEqual(reply["error"], "Check the pilot password.")
        self.assertEqual(self.state()["status"], "idle")

    def test_state_is_open_on_listener_host(self):
        state = self.state()
        self.assertEqual(state["mode"], "virtual")
        self.assertIs(state["motor_output"], False)
        self.assertEqual(self.call("GET", "state", headers={"Host": "invalid.test"})[0], 403)

    def test_plan_requires_an_allowed_host_and_matching_origin(self):
        for headers in ({}, {"Origin": "http://invalid.test"},
                        {"Host": "invalid.test", "Origin": "http://invalid.test"},
                        {**self.browser_headers, "Sec-Fetch-Site": "cross-site"}):
            with self.subTest(headers=headers):
                status, _ = self.call("POST", "plan", password=self.password, body=self.plan, headers=headers)
                self.assertEqual(status, 403)
        self.assertEqual(self.state()["status"], "idle")
        self.assertEqual(self.post("plan", self.plan)[0], 200)

    def test_waypoint_planning_uses_the_displayed_anchor_after_gps_moves(self):
        self.anchor = (41.0, -87.0)
        idle = self.state()
        self.assertEqual(idle["anchor"], {"lat": 41.0, "lon": -87.0})
        self.assertEqual((idle["pose"]["lat"], idle["pose"]["lon"]), self.anchor)
        lat, lon = to_geo(0, 25, self.anchor)
        self.anchor = (42.0, -87.0)

        status, plan = self.post("plan", {"anchor": idle["anchor"], "waypoints": [{"lat": lat, "lon": lon}]})
        self.assertEqual(status, 200, plan)
        self.assertEqual(plan["anchor"], idle["anchor"])
        self.assertEqual(self.state()["anchor"], idle["anchor"])

    def test_plan_moves_only_the_virtual_vessel_and_stop_joins_the_worker(self):
        targets = self.pilot_outputs()
        status, ready = self.post("plan", self.plan)
        self.assertEqual(status, 200)
        self.assertEqual(ready["status"], "ready")
        self.assertIs(ready["motor_output"], False)
        self.assertEqual(self.pilot_outputs(), targets)
        status, started = self.post("start")
        self.assertEqual(status, 200)
        self.assertTrue(started["worker_running"])
        self.assertIs(started["motor_output"], False)

        deadline = time.monotonic() + 2
        while True:
            moving = self.state()
            if moving["elapsed_s"] >= 0.4 or time.monotonic() >= deadline:
                break
            time.sleep(0.05)
        self.assertGreaterEqual(moving["elapsed_s"], 0.4)
        self.assertGreater(moving["pose"]["lat"], ready["pose"]["lat"])
        self.assertIs(moving["motor_output"], False)
        self.assertEqual(self.pilot_outputs(), targets)
        self.assertFalse(self.control.status()["armed"])

        status, paused = self.post("pause")
        self.assertEqual(status, 200)
        self.assertEqual(paused["status"], "paused")
        self.assertFalse(paused["worker_running"])
        self.assertIs(paused["motor_output"], False)
        self.assertEqual(self.post("start")[0], 200)
        status, stopped = self.post("stop")
        self.assertEqual(status, 200)
        self.assertEqual(stopped["status"], "stopped")
        self.assertFalse(stopped["worker_running"])
        self.assertIs(stopped["motor_output"], False)
        time.sleep(0.22)
        self.assertEqual(self.state(), stopped)
        self.assertEqual(self.pilot_outputs(), targets)
        self.assertFalse(self.control.status()["armed"])

    def test_invalid_plan_and_unknown_routes(self):
        status, reply = self.post("plan", {"waypoints": []})
        self.assertEqual(status, 400)
        self.assertIn("1 to 50 waypoints", reply["error"])
        self.assertEqual(self.call("GET", "unknown")[0], 404)
        self.assertEqual(self.post("unknown")[0], 404)

    def test_malformed_body_preserves_authentication_and_leaves_state_unchanged(self):
        for action in ("plan", "start"):
            with self.subTest(action=action):
                self.assertEqual(self.call("POST", action, raw="{")[0], 401)
                response = self.call("POST", action, password=self.password, headers=self.browser_headers, raw="{")
                self.assertEqual(response[0], 400)
        self.assertEqual(self.state()["status"], "idle")
