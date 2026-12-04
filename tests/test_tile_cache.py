from base64 import b64decode
from collections import Counter
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import socket
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
import unittest
from unittest.mock import patch
from urllib.request import urlopen

from roboat.core.gcs_gateway import GcsGateway
from roboat.core.tile_cache import (
    MAX_PREFETCH_TILES, PREFETCH_ROUTE, SATELLITE_ROUTE, TileCache, parse_tile_path, plan_tiles,
)
from server import Control, PilotServer


# A valid one-pixel JPEG so the fake upstream needs no imaging libraries.
JPEG = b64decode(
    "/9j/4AAQSkZJRgABAQEAYABgAAD/2wBDAAMCAgMCAgMDAwMEAwMEBQgFBQQEBQoHBwYIDAoMDAsKCwsNDhIQDQ4R"
    "DgsLEBYQERMUFRUVDA8XGBYUGBIUFRT/2wBDAQMEBAUEBQkFBQkUDQsNFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQU"
    "FBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBT/wAARCAABAAEDASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAA"
    "AAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAk"
    "M2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKT"
    "lJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QA"
    "HwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdh"
    "cRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hp"
    "anN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk"
    "5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD8qqKKKAP/2Q=="
)
SITE = {"lat": 39.774, "lon": -86.176}


class TilePathTest(unittest.TestCase):
    def test_tile_path_order(self):
        self.assertEqual(parse_tile_path(SATELLITE_ROUTE + "17/34000/50000.jpg"), (17, 34000, 50000))
        self.assertEqual(parse_tile_path(SATELLITE_ROUTE + "20/1048575/0.jpg"), (20, 1048575, 0))

    def test_invalid_paths(self):
        for path in (
            "0/0/0.jpg", "21/0/0.jpg", "3/8/0.jpg", "3/0/8.jpg", "-3/0/0.jpg",
            "3/-1/0.jpg", "3/0/-1.jpg", "z/1/2.jpg", "3/1b/2.jpg", "3/1/no.jpg",
            "3/../2.jpg", "3/%2e%2e/2.jpg", "3/1/extra/2.jpg", "3/1/2.jpg/extra",
            "3/1/2.png", "3/1/2.jpg?cached=1",
        ):
            with self.subTest(path=path):
                self.assertIsNone(parse_tile_path(SATELLITE_ROUTE + path))


class TilePlanTest(unittest.TestCase):
    def test_prefetch_covers_bounding_box_at_each_zoom(self):
        lat, lon = SITE["lat"], SITE["lon"]
        delta_lat = 1500 / 111320
        delta_lon = delta_lat / math.cos(math.radians(lat))
        north, south = lat + delta_lat, lat - delta_lat
        west, east = lon - delta_lon, lon + delta_lon
        plan = plan_tiles(**SITE)
        counts = Counter(z for z, _, _ in plan)
        keys = set(plan)
        self.assertEqual(len(keys), len(plan))
        self.assertEqual(set(counts), set(range(14, 20)))
        self.assertGreater(len(plan), 1000)
        self.assertLess(len(plan), MAX_PREFETCH_TILES)

        for z, count in sorted(counts.items()):
            with self.subTest(zoom=z):
                n = 1 << z

                def row(latitude):
                    radians = math.radians(latitude)
                    mercator = math.log(math.tan(radians) + 1 / math.cos(radians))
                    return math.floor(n * (math.pi - mercator) / (2 * math.pi))

                x0, x1 = (math.floor((corner + 180) * n / 360) for corner in (west, east))
                y0, y1 = row(north), row(south)
                self.assertEqual(count, (x1 - x0 + 1) * (y1 - y0 + 1))
                for x, longitude in ((x0, west), (x1, east)):
                    for y, latitude in ((y0, north), (y1, south)):
                        north_edge = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / n))))
                        south_edge = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * (y + 1) / n))))
                        self.assertIn((z, x, y), keys)
                        self.assertLessEqual(south_edge, latitude)
                        self.assertLessEqual(latitude, north_edge)
                        self.assertLessEqual(x * 360 / n - 180, longitude)
                        self.assertLessEqual(longitude, (x + 1) * 360 / n - 180)

    def test_invalid_coordinates_zooms_and_excessive_area(self):
        for latitude in (-86, 86, math.nan):
            with self.subTest(latitude=latitude), self.assertRaisesRegex(ValueError, "latitude"):
                plan_tiles(latitude, SITE["lon"])
        for zooms in ((), (0,), (21,), (17.5,)):
            with self.subTest(zooms=zooms), self.assertRaisesRegex(ValueError, "zoom"):
                plan_tiles(**SITE, zooms=zooms)
        with self.assertRaisesRegex(ValueError, "tile limit"):
            plan_tiles(**SITE, radius_m=20_000_000)


class FakeTileHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if not re.fullmatch(r"/\d+/\d+/\d+", self.path):
            self.send_error(404)
            return
        self.server.requests.append((self.path, self.headers.get("User-Agent")))
        data, content_type = self.server.tile_response
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


class TileHTTPTestCase(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory())) / "sat"
        self.upstream = self.serve(ThreadingHTTPServer(("127.0.0.1", 0), FakeTileHandler))
        self.upstream.requests = []
        self.upstream.tile_response = (JPEG, "image/jpeg")
        self.template = f"http://127.0.0.1:{self.upstream.server_port}/{{z}}/{{y}}/{{x}}"

    def serve(self, server):
        self.enterContext(server)
        worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(server.shutdown)
        return server


class TileCacheTest(TileHTTPTestCase):
    def test_cache_miss_then_hit_uses_upstream_row_column_order(self):
        cache = TileCache(self.root, self.template)
        key = (17, 34000, 50000)
        self.assertEqual(cache.get(*key), (JPEG, "image/jpeg"))
        self.assertEqual((self.root / "17/34000/50000.jpg").read_bytes(), JPEG)
        self.assertEqual(cache.get(*key), (JPEG, "image/jpeg"))
        self.assertEqual(self.upstream.requests, [("/17/50000/34000", "Roboat-GCS/1.0")])

    def test_connection_failure_backs_off_without_hiding_cache_hits(self):
        path = self.root / "3/1/2.jpg"
        path.parent.mkdir(parents=True)
        path.write_bytes(JPEG)
        # Keep the port reserved but never listen, so connecting must fail.
        with socket.socket() as closed, patch("roboat.core.tile_cache.urlopen", wraps=urlopen) as open_url:
            closed.bind(("127.0.0.1", 0))
            port = closed.getsockname()[1]
            # Some Windows hosts retransmit the initial loopback SYN for two seconds.
            cache = TileCache(self.root, f"http://127.0.0.1:{port}/{{z}}/{{y}}/{{x}}", timeout=0.5)
            started = time.monotonic()
            self.assertIsNone(cache.get(3, 2, 2))
            self.assertLess(time.monotonic() - started, 2)
            self.assertIsNone(cache.get(3, 3, 2))
            self.assertEqual(cache.get(3, 1, 2), (JPEG, "image/jpeg"))
            self.assertFalse(cache.stats()["online"])
            open_url.assert_called_once()

    def test_html_success_response_is_not_cached(self):
        self.upstream.tile_response = (b"<html>Not a tile</html>", "text/html")
        cache = TileCache(self.root, self.template)
        self.assertIsNone(cache.get(3, 1, 2))
        self.assertEqual(len(self.upstream.requests), 1)
        self.assertFalse((self.root / "3/1/2.jpg").exists())
        self.assertEqual(cache.stats()["tiles"], 0)

    def test_cap_evicts_oldest_tile_by_mtime(self):
        cache = TileCache(self.root, self.template, max_bytes=5 * len(JPEG) // 2)
        for x in (1, 2):
            self.assertEqual(cache.get(3, x, 0), (JPEG, "image/jpeg"))
        first, second = (self.root / f"3/{x}/0.jpg" for x in (1, 2))
        now = time.time()
        # Fetch order and eviction order differ.
        os.utime(first, (now - 10, now - 10))
        os.utime(second, (now - 20, now - 20))
        self.assertEqual(cache.get(3, 3, 0), (JPEG, "image/jpeg"))
        self.assertFalse(second.exists())
        self.assertTrue(first.exists())
        self.assertTrue((self.root / "3/3/0.jpg").exists())
        self.assertEqual(cache.stats()["bytes"], 2 * len(JPEG))


class PilotTileRouteTest(TileHTTPTestCase):
    def setUp(self):
        super().setUp()
        done = Event()
        self.addCleanup(done.set)
        cache = TileCache(self.root, self.template)
        self.addCleanup(cache.stop)
        gateway = GcsGateway(0, done, satellite=cache)
        control = Control(100, simulated=True, pilot_password="test-key", simulation_only=True)
        control.serial_feedback(None, False, (0, 0))
        self.pilot = self.serve(PilotServer(("127.0.0.1", 0), control, {}, gcs=gateway))

    def call(self, method, path, body=None, *, password=None, headers=None):
        # HTTPConnection sets the direct listener's Host, as in GatewayTest.
        conn = HTTPConnection("127.0.0.1", self.pilot.server_port, timeout=2)
        if headers is None:
            headers = {"Origin": f"http://127.0.0.1:{self.pilot.server_port}",
                       "Sec-Fetch-Site": "same-origin"} if method == "POST" else {}
        else:
            headers = dict(headers)
        if body is not None:
            headers["Content-Type"] = "application/json"
        if password is not None:
            headers["X-Pilot-Password"] = password
        try:
            conn.request(method, path, None if body is None else json.dumps(body), headers)
            response = conn.getresponse()
            content_type = response.headers.get_content_type()
            data = response.read()
            self.assertNotIn(b"test-key", data)
            return response.status, content_type, json.loads(data) if content_type == "application/json" else data
        finally:
            conn.close()

    def test_tile_route_serves_cached_jpeg_with_upstream_offline(self):
        route = SATELLITE_ROUTE + "17/34000/50000.jpg"
        self.assertEqual(self.call("GET", route), (200, "image/jpeg", JPEG))
        self.upstream.shutdown()
        self.upstream.server_close()
        self.assertEqual(self.call("GET", route), (200, "image/jpeg", JPEG))
        self.assertEqual(self.call("GET", SATELLITE_ROUTE + "3/8/0.jpg")[0], 404)
        self.assertEqual(self.upstream.requests, [("/17/50000/34000", "Roboat-GCS/1.0")])

    def test_prefetch_requires_password_and_position(self):
        self.assertEqual(self.call("POST", PREFETCH_ROUTE, SITE)[0], 401)
        self.assertEqual(self.call("POST", PREFETCH_ROUTE, SITE, password="wrong")[0], 401)
        self.assertEqual(self.call("POST", PREFETCH_ROUTE, password="test-key")[0], 409)
        self.assertEqual(self.call("POST", PREFETCH_ROUTE, {"lat": 39.774}, password="test-key")[0], 400)
        self.assertEqual(self.upstream.requests, [])
        status, content_type, progress = self.call("GET", PREFETCH_ROUTE)
        self.assertEqual((status, content_type, progress["state"]), (200, "application/json", "idle"))

    def test_prefetch_requires_an_allowed_host_and_matching_origin(self):
        for headers in ({}, {"Origin": "http://invalid.test"},
                        {"Host": "invalid.test", "Origin": "http://invalid.test"}):
            with self.subTest(headers=headers):
                self.assertEqual(self.call("POST", PREFETCH_ROUTE, SITE, password="test-key", headers=headers)[0], 403)
        self.assertEqual(self.call("GET", PREFETCH_ROUTE)[2]["state"], "idle")
        self.assertEqual(self.upstream.requests, [])

    def test_authorized_prefetch_downloads_and_reports_progress(self):
        small_plan = plan_tiles(**SITE, zooms=(14,))
        with patch("roboat.core.tile_cache.plan_tiles", return_value=small_plan) as planner:
            status, _, progress = self.call("POST", PREFETCH_ROUTE, SITE, password="test-key")
        self.assertEqual((status, progress["state"], progress["total"]), (202, "running", len(small_plan)))
        self.assertEqual(planner.call_args.args[:2], (SITE["lat"], SITE["lon"]))

        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            status, content_type, progress = self.call("GET", PREFETCH_ROUTE)
            self.assertEqual((status, content_type), (200, "application/json"))
            if progress["state"] != "running":
                break
            time.sleep(0.01)
        self.assertEqual(progress["state"], "done", progress)
        self.assertEqual(progress["done"], len(small_plan))
        self.assertEqual(progress["fetched"], len(small_plan))
        self.assertEqual(progress["cache"]["tiles"], len(small_plan))
        self.assertEqual(len(self.upstream.requests), len(small_plan))
