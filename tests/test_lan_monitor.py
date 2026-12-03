from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, HTTPServer
from ipaddress import IPv4Network
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from roboat.telemetry.lan_monitor import MonitorServer


class DummyPilotHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        self.server.paths.append(self.path)
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg" if self.path.endswith(".jpg") else "text/plain")
        self.end_headers()
        self.wfile.write(self.path.encode())

    def log_message(self, *_args):
        pass


@contextmanager
def running(server):
    with server, ThreadPoolExecutor(max_workers=1) as pool:
        worker = pool.submit(server.serve_forever, poll_interval=0.01)
        try:
            yield f"http://127.0.0.1:{server.server_port}"
        finally:
            server.shutdown()
            worker.result()


class LanMonitorTest(unittest.TestCase):
    def test_monitor_exposes_only_viewing_routes_and_ignores_camera_query(self):
        upstream = HTTPServer(("127.0.0.1", 0), DummyPilotHandler)
        upstream.paths = []
        monitor = MonitorServer(("127.0.0.1", 0), IPv4Network("127.0.0.0/8"), upstream.server_port)
        with running(upstream), running(monitor) as base:
            for path, expected in (("/", "/mobile"), ("/api/status", "/api/status"),
                                   ("/api/map", "/api/map"), ("/api/camera/2.jpg?frame=1", "/api/camera/2.jpg")):
                with urlopen(base + path, timeout=2) as response:
                    self.assertEqual(response.read().decode(), expected)
                    self.assertEqual(response.headers["Cache-Control"], "no-store")
            with self.assertRaises(HTTPError) as failure:
                urlopen(base + "/app.js", timeout=2)
            with failure.exception as failure_reply:
                self.assertEqual(failure_reply.code, 404)
            with self.assertRaises(HTTPError) as failure:
                urlopen(Request(base + "/api/actuator/arm", data=b"{}"), timeout=2)
            with failure.exception as failure_reply:
                self.assertEqual(failure_reply.code, 405)
            self.assertEqual(upstream.paths, ["/mobile", "/api/status", "/api/map", "/api/camera/2.jpg"])

    def test_pilot_unavailable_is_a_bad_gateway(self):
        closed = HTTPServer(("127.0.0.1", 0), DummyPilotHandler)
        port = closed.server_port
        closed.server_close()
        monitor = MonitorServer(("127.0.0.1", 0), IPv4Network("127.0.0.0/8"), port)
        with running(monitor) as base, self.assertRaises(HTTPError) as failure:
            urlopen(base + "/api/status", timeout=5)
        with failure.exception as response:
            self.assertEqual(response.code, 502)

    def test_outside_subnet_is_rejected(self):
        monitor = MonitorServer(("127.0.0.1", 0), IPv4Network("10.42.43.0/24"))
        with running(monitor) as base, self.assertRaises(HTTPError) as failure:
            urlopen(base, timeout=2)
        with failure.exception as response:
            self.assertEqual(response.code, 403)
