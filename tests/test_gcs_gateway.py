from contextlib import ExitStack
from http.client import HTTPConnection
import json
from pathlib import Path
import socket
import tempfile
from threading import Event, Thread
import unittest

from roboat.core.gcs_gateway import GcsGateway, lab_route, websocket_accept
from roboat.propulsion.lab import make_server
from roboat.propulsion.recording import TrialRecorder
from roboat.telemetry.gcs_sources import SystemHealth
from server import Control, PilotServer


class GatewayTest(unittest.TestCase):
    def setUp(self):
        self.scope = ExitStack()
        self.addCleanup(self.scope.close)
        self.temp = Path(self.scope.enter_context(tempfile.TemporaryDirectory()))
        recorder = TrialRecorder(self.temp / "runs", "test-sha", simulated=True)
        self.lab = self.scope.enter_context(make_server(recorder, 0))
        self.serve(self.lab)
        self.done = Event()
        self.gateway = GcsGateway(self.lab.server_port, self.done)
        self.scope.callback(self.done.set)
        self.control = Control(100, simulated=True, pilot_password="test-key", simulation_only=True)
        self.control.serial_feedback(None, False, (0, 0))
        self.pilot = self.scope.enter_context(PilotServer(("127.0.0.1", 0), self.control, {}, gcs=self.gateway))
        self.serve(self.pilot)

    def serve(self, server):
        worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        worker.start()
        self.scope.callback(server.shutdown)

    def call(self, method, path, body=None, *, authorized=True):
        conn = HTTPConnection("127.0.0.1", self.pilot.server_port, timeout=2)
        try:
            headers = {"X-Pilot-Password": "test-key"} if authorized else {}
            if body is not None:
                headers["Content-Type"] = "application/json"
            conn.request(method, path, None if body is None else json.dumps(body), headers)
            response = conn.getresponse()
            payload = response.read()
            return response.status, json.loads(payload) if response.headers.get_content_type() == "application/json" else payload
        finally:
            conn.close()

    def test_experiment_routes_are_authenticated_and_separate_from_pilot_stop(self):
        base = "/api/gcs/lab"
        self.assertEqual(self.call("GET", base + "/runs", authorized=False)[0], 401)
        self.assertEqual(self.call("GET", "/api/gcs/overview", authorized=False)[0], 401)
        self.assertEqual(self.call("POST", base + "/drive", {})[0], 404)
        self.assertEqual(self.call("POST", base + "/start", {}, authorized=False)[0], 401)
        ready, lab = self.call("GET", base + "/status")
        self.assertEqual(ready, 200)
        self.assertEqual(len(lab["categories"]), 9)
        _, active = self.call("POST", base + "/start", {"category": "gps", "test_type": "static_drift"})
        run_id = active["active"]["run_id"]
        self.assertEqual(self.call("POST", base + "/marker", {"label": "Begin"})[0], 200)
        self.assertEqual(self.call("POST", "/api/arm")[0], 200)
        self.assertEqual(self.call("POST", "/api/stop")[0], 200)
        self.assertTrue(self.call("GET", base + "/status")[1]["active"])
        self.assertFalse(self.call("GET", "/api/status")[1]["armed"])
        self.call("POST", base + "/stop", {})
        _, replay = self.call("GET", f"{base}/runs/{run_id}/replay.json?offset=1&limit=1")
        self.assertEqual(replay["records"][0]["data"]["label"], "Begin")
        self.assertEqual(self.call("GET", f"{base}/runs/{run_id}/records.csv")[0], 200)
        self.assertEqual(self.call("POST", "/api/mode", {"mode": "realtime"})[0], 409)

    def test_proxy_path_does_not_allow_other_commands_or_query_parameters(self):
        self.assertIsNone(lab_route("POST", "/api/gcs/lab/../../stop"))
        self.assertIsNone(lab_route("POST", "/api/gcs/lab/start?override=1"))
        self.assertIsNone(lab_route("GET", "/api/gcs/lab/runs/path%2Fexport/report.json"))
        self.assertIsNone(lab_route("GET", "/api/gcs/lab/runs/known/replay.json?url=https://example.com"))
        self.assertEqual(lab_route("GET", "/api/gcs/lab/runs/known/replay.json?limit=50"),
                         "/api/runs/known/replay.json?limit=50")

    def test_track_uses_valid_locations_only_and_switches_provenance(self):
        for valid in (False, True):
            gps = {"capture_seconds": 100, "valid": valid, "data": {"latitude_deg": 39.7, "longitude_deg": -86.1}}
            self.gateway.capture({"simulated": False, "latest": {"gps": gps}})
        self.gateway.capture({"simulated": False, "latest": {"gps": gps}})
        self.assertEqual(len(self.gateway.overview()["track"]), 1)
        self.gateway.capture({"simulated": True, "latest": {"gps": gps}})
        self.assertTrue(self.gateway.overview()["track"][0]["simulated"])
        self.assertEqual(self.gateway.health(), {"recorder_online": True, "recording": False})

    def test_browser_websocket_receives_a_small_public_read_only_frame(self):
        self.assertEqual(websocket_accept("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")
        host = f"127.0.0.1:{self.pilot.server_port}"
        with socket.create_connection(("127.0.0.1", self.pilot.server_port), timeout=2) as client:
            request = (
                f"GET /api/gcs/stream HTTP/1.1\r\nHost: {host}\r\nOrigin: http://{host}\r\n"
                "Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
                "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n"
            )
            client.sendall(request.encode("ascii"))
            with client.makefile("rb") as source:
                self.assertIn(b"101", source.readline())
                while source.readline() != b"\r\n":
                    pass
                first, size = source.read(2)
                self.assertEqual(first, 0x81)
                if size == 126:
                    size = int.from_bytes(source.read(2), "big")
                message = json.loads(source.read(size))
            self.assertFalse(message["pilot"]["armed"])
            self.assertNotIn("gps", message)

    def test_system_sampler_uses_measured_linux_counters(self):
        proc = self.temp / "proc"
        proc.mkdir()
        (proc / "stat").write_text("cpu  10 0 10 80 0 0 0 0\n")
        (proc / "meminfo").write_text("MemTotal: 100 kB\nMemAvailable: 25 kB\n")
        sampler = SystemHealth(proc)
        self.assertNotIn("cpu_percent", sampler.sample(self.temp))
        (proc / "stat").write_text("cpu  20 0 20 100 0 0 0 0\n")
        output = sampler.sample(self.temp)
        self.assertEqual(output["cpu_percent"], 50)
        self.assertEqual(output["memory_available_bytes"], 25 * 1024)
