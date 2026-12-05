from contextlib import ExitStack, closing
from email.message import Message
from http.client import HTTPConnection
import json
from pathlib import Path
import socket
import tempfile
from threading import Event, Thread
import time
import unittest
from unittest.mock import patch

from roboat.core.gcs_gateway import (
    GcsGateway, host_alias, lab_route, listener_host, listener_hosts, same_origin_browser, websocket_accept,
)
from roboat.propulsion.lab import make_server
from roboat.propulsion.recording import TrialRecorder
from roboat.telemetry.gcs_sources import SystemHealth
from server import Control, PilotServer


def websocket_request(host, origin):
    return (
        f"GET /api/gcs/stream HTTP/1.1\r\nHost: {host}\r\nOrigin: {origin}\r\n"
        "Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n"
    ).encode("ascii")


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
        self.start_pilot()

    def start_pilot(self, **options):
        self.pilot = self.scope.enter_context(
            PilotServer(("127.0.0.1", 0), self.control, {}, gcs=self.gateway, **options),
        )
        self.serve(self.pilot)

    def serve(self, server):
        worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        worker.start()
        self.scope.callback(server.shutdown)

    def call(self, method, path, body=None, *, authorized=True, headers=None, raw=None):
        conn = HTTPConnection("127.0.0.1", self.pilot.server_port, timeout=2)
        try:
            sent = {"X-Pilot-Password": "test-key"} if authorized else {}
            if body is not None or raw is not None:
                sent["Content-Type"] = "application/json"
            sent.update(headers or {})
            conn.request(method, path, raw if raw is not None else None if body is None else json.dumps(body), sent)
            response = conn.getresponse()
            payload = response.read()
            self.assertNotIn(b"test-key", payload)
            return response.status, json.loads(payload) if response.headers.get_content_type() == "application/json" else payload
        finally:
            conn.close()

    @property
    def origin(self):
        return f"http://127.0.0.1:{self.pilot.server_port}"

    def browser(self, method, path, body=None, *, origin=None, headers=None):
        """Send what a same-origin Ground Control page sends: no Pilot password."""
        sent = {"Origin": origin or self.origin} if method == "POST" else {}
        sent.update(headers or {})
        return self.call(method, path, body, authorized=False, headers=sent)

    def test_overview_reads_zed_imus_independently_of_the_recorder(self):
        self.start_pilot(zed_imu_dir=self.temp)
        result, overview = self.browser("GET", "/api/gcs/overview")
        self.assertEqual(result, 200)
        self.assertEqual([item["state"] for item in overview["zed_imus"]], ["unavailable"] * 2)

        now = time.time()
        window = {"schema_version": 1, "capture_seconds": now, "valid": True, "measured_rate_hz": 400,
                  "acceleration_magnitude_mps2": 9.8189, "angular_velocity_dps": [0, 1, -2],
                  "imu_temperature_c": 31.25}
        first, second = (self.temp / f"zed{n}-imu.json" for n in (1, 2))
        first.write_text(json.dumps(window), encoding="utf-8")
        second.write_text(json.dumps({**window, "capture_seconds": now - 2}), encoding="utf-8")
        result, overview = self.browser("GET", "/api/gcs/overview")
        self.assertEqual(result, 200)
        live, stale = overview["zed_imus"]
        self.assertEqual((live["name"], live["state"], live["valid"]), ("ZED front IMU", "available", True))
        self.assertLess(live["age_seconds"], 1)
        for key in ("measured_rate_hz", "acceleration_magnitude_mps2", "angular_velocity_dps", "imu_temperature_c"):
            self.assertEqual(live[key], window[key])
        self.assertEqual((stale["name"], stale["state"], stale["valid"]), ("ZED rear IMU", "stale", False))
        self.assertGreaterEqual(stale["age_seconds"], 2)
        self.assertNotIn("angular_velocity_dps", stale)

        first.write_text(json.dumps({**window, "measured_rate_hz": float("nan")}), encoding="utf-8")
        second.write_text("{" + " " * 4096, encoding="utf-8")
        _, overview = self.browser("GET", "/api/gcs/overview")
        self.assertEqual([item["state"] for item in overview["zed_imus"]], ["unavailable"] * 2)

    def test_experiment_routes_are_open_to_the_page_and_separate_from_pilot_stop(self):
        base = "/api/gcs/lab"
        self.assertEqual(self.browser("GET", base + "/runs")[0], 200)
        self.assertEqual(self.browser("GET", "/api/gcs/overview")[0], 200)
        self.assertEqual(self.browser("POST", base + "/drive", {})[0], 404)
        ready, lab = self.browser("GET", base + "/status")
        self.assertEqual(ready, 200)
        self.assertEqual(len(lab["categories"]), 9)
        _, active = self.browser("POST", base + "/start", {"category": "gps", "test_type": "static_drift"})
        run_id = active["active"]["run_id"]
        self.assertEqual(self.browser("POST", base + "/marker", {"label": "Begin"})[0], 200)
        self.assertEqual(self.browser("POST", base + "/note", {"text": "Indoor bench"})[0], 200)
        same_origin = {"Origin": self.origin}
        self.assertEqual(self.call("POST", "/api/arm", headers=same_origin)[0], 200)
        self.assertEqual(self.call("POST", "/api/stop", headers=same_origin)[0], 200)
        self.assertTrue(self.browser("GET", base + "/status")[1]["active"])
        self.assertFalse(self.call("GET", "/api/status")[1]["armed"])
        self.assertEqual(self.browser("POST", base + "/stop", {})[0], 200)
        _, replay = self.browser("GET", f"{base}/runs/{run_id}/replay.json?offset=1&limit=1")
        self.assertEqual(replay["records"][0]["data"]["label"], "Begin")
        for export in ("records.csv", "records.jsonl", "report.json"):
            self.assertEqual(self.browser("GET", f"{base}/runs/{run_id}/{export}")[0], 200, export)
        self.assertEqual(self.call("POST", "/api/mode", {"mode": "realtime"}, headers=same_origin)[0], 409)

    def test_loopback_listener_accepts_localhost_host_and_origin(self):
        local = f"localhost:{self.pilot.server_port}"
        self.assertEqual(self.browser("GET", "/api/gcs/overview", headers={"Host": local})[0], 200)
        status, _ = self.browser("POST", "/api/gcs/lab/stop", {}, origin=f"http://{local}", headers={"Host": local})
        self.assertEqual(status, 200)

    def test_open_routes_reject_hosts_that_do_not_name_this_listener(self):
        port = self.pilot.server_port
        routes = ("/api/gcs/overview", "/api/gcs/lab/status", "/api/gcs/lab/runs",
                  "/api/gcs/lab/runs/known/records.csv")
        for host in (f"roboat.example:{port}", "attacker.test", f"127.0.0.1:{port + 1}",
                     f"10.42.43.1:{port}", f"localhost.attacker.test:{port}", "", "127.0.0.1"):
            for route in routes:
                with self.subTest(host=host, route=route):
                    self.assertEqual(self.browser("GET", route, headers={"Host": host})[0], 403)
        # A forwarded Host is never trusted in place of the connection's listener.
        forwarded = {"Host": f"attacker.test:{port}", "X-Forwarded-Host": f"127.0.0.1:{port}"}
        self.assertEqual(self.browser("GET", "/api/gcs/overview", headers=forwarded)[0], 403)
        with socket.create_connection(("127.0.0.1", port), timeout=2) as client:
            client.sendall((f"GET /api/gcs/overview HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n"
                            f"Host: attacker.test\r\nConnection: close\r\n\r\n").encode("ascii"))
            self.assertIn(b" 403 ", client.makefile("rb").readline())

    def test_recorder_writes_require_a_same_origin_browser_request(self):
        port = self.pilot.server_port
        start = {"category": "gps", "test_type": "static_drift"}
        rejected = [
            {"origin": "http://attacker.test"},
            {"origin": "null"},
            {"origin": f"https://127.0.0.1:{port}"},
            {"origin": f"http://localhost:{port}"},
            {"origin": f"http://127.0.0.1:{port + 1}"},
            {"headers": {"Sec-Fetch-Site": "cross-site"}},
            {"headers": {"Sec-Fetch-Site": "same-site"}},
            {"headers": {"Host": f"attacker.test:{port}", "Origin": f"http://attacker.test:{port}"}},
        ]
        for route in ("/start", "/stop", "/marker", "/note"):
            # Without Origin, the request did not come from a browser page.
            self.assertEqual(self.call("POST", "/api/gcs/lab" + route, start, authorized=False)[0], 403)
            # The Pilot password does not replace the browser origin check.
            self.assertEqual(self.call("POST", "/api/gcs/lab" + route, start)[0], 403)
            for case in rejected:
                with self.subTest(route=route, **case):
                    self.assertEqual(self.browser("POST", "/api/gcs/lab" + route, start, **case)[0], 403)
        self.assertIsNone(self.browser("GET", "/api/gcs/lab/status")[1]["active"])
        same_origin = {"Sec-Fetch-Site": "same-origin"}
        self.assertEqual(self.browser("POST", "/api/gcs/lab/start", start, headers=same_origin)[0], 200)
        self.assertEqual(self.browser("POST", "/api/gcs/lab/stop", {})[0], 200)

    def test_recorder_writes_keep_the_json_size_limit(self):
        origin = {"Origin": self.origin}
        large = json.dumps({"label": "x" * 4100})
        self.assertEqual(self.call("POST", "/api/gcs/lab/marker", authorized=False, headers=origin, raw=large)[0], 400)
        plain = {**origin, "Content-Type": "text/plain"}
        self.assertEqual(self.call("POST", "/api/gcs/lab/marker", authorized=False, headers=plain, raw="{}")[0], 400)

    def test_every_live_pilot_command_requires_the_pilot_password(self):
        routes = ("/api/arm", "/api/drive", "/api/stop", "/api/gate", "/api/mode",
                  "/api/actuator/arm", "/api/actuator/heartbeat", "/api/actuator/position")
        methods = ("arm", "drive", "stop", "change_mode", "actuator_request")
        before = self.call("GET", "/api/status")[1]
        with ExitStack() as patches:
            mocks = [patches.enter_context(patch.object(self.control, name)) for name in methods]
            for route in routes:
                for headers in ({}, {"Origin": self.origin}, {"X-Pilot-Password": "TEST-KEY"},
                                {"X-Pilot-Password": ""}, {"X-Boat-Code": "test-key"}):
                    with self.subTest(route=route, headers=headers):
                        # The password check runs before any body is read, so no body is sent.
                        status, reply = self.call("POST", route, authorized=False, headers=headers)
                        self.assertEqual(status, 401)
                        self.assertEqual(reply, {"error": "Check the pilot password."})
            for mock in mocks:
                mock.assert_not_called()
        after = self.call("GET", "/api/status")[1]
        for key in ("armed", "firmware_armed", "left", "right", "simulated", "actuator"):
            self.assertEqual(after[key], before[key], key)

    def test_legacy_reads_require_the_listener_host(self):
        for route in ("/api/status", "/api/map"):
            with self.subTest(route=route):
                self.assertEqual(self.call("GET", route)[0], 200)
                self.assertEqual(self.call("GET", route, headers={"Host": "foreign.test"})[0], 403)

    def test_legacy_pilot_writes_reject_foreign_host_or_origin(self):
        routes = ("/api/arm", "/api/drive", "/api/gate", "/api/mode",
                  "/api/actuator/arm", "/api/actuator/heartbeat", "/api/actuator/position")
        with ExitStack() as patches:
            mocks = [patches.enter_context(patch.object(self.control, name))
                     for name in ("arm", "drive", "stop", "change_mode", "actuator_request")]
            for route in routes:
                for headers in ({"Host": "foreign.test", "Origin": "http://foreign.test"},
                                {"Origin": "http://foreign.test", "Sec-Fetch-Site": "same-origin"},
                                {"Origin": self.origin, "Sec-Fetch-Site": "cross-site"}, {}):
                    with self.subTest(route=route, headers=headers):
                        self.assertEqual(self.call("POST", route, headers=headers)[0], 403)
            for mock in mocks:
                mock.assert_not_called()

    def test_pilot_estop_and_go_to_point_stop_accept_incomplete_browser_metadata(self):
        for route in ("/api/stop", "/api/gcs/autopilot/stop"):
            for origin in (None, "null", self.origin, "http://foreign.test", self.origin.replace("http:", "https:")):
                for site in (None, "same-origin", "none", "same-site", "cross-site"):
                    with self.subTest(route=route, origin=origin, site=site):
                        headers = {}
                        if origin is not None:
                            headers["Origin"] = origin
                        if site is not None:
                            headers["Sec-Fetch-Site"] = site
                        allowed = origin in (None, "null", self.origin) and site in (None, "same-origin", "none")
                        with self.control.lock:
                            self.control.stop_pending = False  # No serial worker in this HTTP fixture.
                            self.control.serial_feedback(None, False, (0, 0))
                            if self.control.lease is None:
                                self.control.arm()
                        result, _ = self.call("POST", route, headers=headers)
                        self.assertEqual(result, 200 if allowed else 403)
                        self.assertEqual(self.control.lease is None, allowed)
            self.assertEqual(self.call("POST", route, authorized=False)[0], 401)
            self.assertEqual(self.call("POST", route, headers={"Host": "foreign.test"})[0], 403)
            self.assertEqual(self.call("POST", route, raw="unfinished JSON")[0], 200)

    def test_other_writes_require_an_origin_and_consistent_fetch_metadata(self):
        for route in ("/api/drive", "/api/gcs/autopilot/heartbeat"):
            for headers in ({"Sec-Fetch-Site": "same-origin"}, {"Origin": "null"},
                            {"Origin": self.origin, "Sec-Fetch-Site": "none"}):
                with self.subTest(route=route, headers=headers):
                    self.assertEqual(self.call("POST", route, {}, headers=headers)[0], 403)

    def test_listener_hosts_name_only_the_connected_address(self):
        self.assertEqual(listener_hosts(("10.42.43.1", 8443), "https"), {"10.42.43.1:8443"})
        self.assertEqual(listener_hosts(("10.42.43.1", 443), "https"), {"10.42.43.1:443", "10.42.43.1"})
        self.assertEqual(listener_hosts(("127.0.0.1", 8090), "http"), {"127.0.0.1:8090", "localhost:8090"})
        self.assertEqual(listener_hosts(("127.0.0.1", 80), "http"),
                         {"127.0.0.1:80", "localhost:80", "127.0.0.1", "localhost"})

    def test_aliases_allow_listener_and_public_ports(self):
        aliases = ("roboat.local", "gcs-2.local")
        self.assertEqual(listener_hosts(("10.42.43.1", 8443), "https", aliases),
                         {"10.42.43.1", "10.42.43.1:8443", "roboat.local", "roboat.local:443",
                          "roboat.local:8443", "gcs-2.local", "gcs-2.local:443", "gcs-2.local:8443"})
        self.assertEqual(listener_hosts(("127.0.0.1", 8080), "http", aliases[:1]),
                         {"127.0.0.1:8080", "localhost:8080", "roboat.local", "roboat.local:80",
                          "roboat.local:8080"})
        for authority in ("roboat.local", "roboat.local:443", "roboat.local:8443"):
            with self.subTest(authority=authority):
                headers = Message()
                headers["Host"] = authority
                host = listener_host(headers, ("10.42.43.1", 8443), "https", aliases)
                self.assertEqual(host, authority)
                headers["Origin"] = f"https://{authority}"
                self.assertTrue(same_origin_browser(headers, host, "https"))
                if authority == "roboat.local:443":
                    headers.replace_header("Origin", "https://roboat.local")
                    self.assertTrue(same_origin_browser(headers, host, "https", stop=True))
                headers.replace_header("Origin", "https://gcs-2.local")
                self.assertFalse(same_origin_browser(headers, host, "https"))

    def test_host_alias_validation(self):
        self.assertEqual(host_alias("roboat-2.local"), "roboat-2.local")
        for name in ("", "ROBOAT.local", "*.local", "roboat.local:443", "https://roboat.local",
                     "roboat..local", "roboat.local.", "-roboat.local", "roboat-.local", "boat_name.local",
                     "a" * 64 + ".local", ".".join(["a" * 63] * 4)):
            with self.subTest(name=name), self.assertRaises(ValueError):
                host_alias(name)

    def test_alias_host_and_origin_on_recorder_routes(self):
        self.start_pilot(host_aliases=("roboat.local",))
        for host in ("roboat.local", f"roboat.local:{self.pilot.server_port}", "roboat.local:80"):
            with self.subTest(host=host):
                headers = {"Host": host, "Sec-Fetch-Site": "same-origin"}
                self.assertEqual(self.browser("GET", "/api/gcs/overview", headers=headers)[0], 200)
                self.assertEqual(self.browser("POST", "/api/gcs/lab/stop", {}, origin=f"http://{host}",
                                              headers=headers)[0], 200)
                self.assertEqual(self.browser("POST", "/api/gcs/lab/stop", {}, headers=headers)[0], 403)
        for host in ("attacker.test", "roboat.local.attacker.test", "roboat.local:443"):
            with self.subTest(host=host):
                self.assertEqual(self.browser("GET", "/api/gcs/overview", headers={"Host": host})[0], 403)

    def test_mobile_bookmarks_redirect_to_the_unified_pilot_tab(self):
        with closing(HTTPConnection("127.0.0.1", self.pilot.server_port, timeout=2)) as conn:
            for path in ("/mobile", "/mobile/", "/mobile?old=1"):
                with self.subTest(path=path):
                    conn.request("GET", path)
                    response = conn.getresponse()
                    self.assertEqual(response.status, 302)
                    self.assertEqual(response.getheader("Location"), "/#pilot")
                    self.assertEqual(response.read(), b"")
        self.assertIn(b'id="gcs-tab-pilot"', self.call("GET", "/")[1])
        self.assertEqual(self.call("GET", "/mobile.js")[0], 404)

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
            client.sendall(websocket_request(host, self.origin))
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

    def test_websocket_requires_an_allowed_host_and_matching_origin(self):
        self.start_pilot(host_aliases=("roboat.local",))
        for host, origin, status in (
            ("roboat.local", "http://roboat.local", b"101"),
            ("roboat.local", self.origin, b"400"),
            ("attacker.test", "http://attacker.test", b"403"),
        ):
            with self.subTest(host=host, origin=origin):
                with socket.create_connection(("127.0.0.1", self.pilot.server_port), timeout=2) as client:
                    client.sendall(websocket_request(host, origin))
                    with client.makefile("rb") as source:
                        self.assertEqual(source.readline().split()[1], status)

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
