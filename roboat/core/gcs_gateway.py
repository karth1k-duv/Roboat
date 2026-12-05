"""Serve same-origin observations while the recorder keeps its own process."""

import base64
from collections import deque
import hashlib
from http.client import HTTPConnection, HTTPException
from ipaddress import IPv4Address
import json
import re
import select
import struct
import threading
import time
from urllib.parse import urlsplit


LAB_COLLECTIONS = {"/api/status", "/api/runs"}
LAB_WRITES = {"/api/start", "/api/stop", "/api/marker", "/api/note", "/api/runs/delete"}
LAB_EXPORT = re.compile(r"/api/runs/[A-Za-z0-9][A-Za-z0-9_-]{0,79}/(?:records\.csv|records\.jsonl|report\.json|replay\.json)")
REPLAY_QUERY = re.compile(r"(?:offset=[0-9]{1,6}(?:&limit=[0-9]{1,3})?|limit=[0-9]{1,3})")
CONTENT_TYPES = {"application/json", "application/x-ndjson", "text/csv"}
TILE_ROUTE = re.compile(r"/tiles/(\d{1,2})/(\d{1,7})/(\d{1,7})\.png")
MAX_EXPORT = 32 * 1024 * 1024
DEFAULT_PORTS = {"http": 80, "https": 443}
DNS_LABEL = re.compile(r"[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?")
WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def lab_route(method, target):
    path = urlsplit(target)
    if path.netloc or path.scheme or path.fragment or not path.path.startswith("/api/gcs/lab/"):
        return None
    route = "/api/" + path.path.removeprefix("/api/gcs/lab/")
    if path.query and not (method == "GET" and route.endswith("/replay.json")
                           and REPLAY_QUERY.fullmatch(path.query)):
        return None
    if method == "POST":
        return route if route in LAB_WRITES else None
    if method == "GET" and (route in LAB_COLLECTIONS or LAB_EXPORT.fullmatch(route)):
        return route + ("?" + path.query if path.query else "")
    return None


def host_alias(name):
    if len(name) <= 253 and all(DNS_LABEL.fullmatch(label) for label in name.split(".")):
        return name
    raise ValueError(f"Expected a lowercase DNS name for a host alias, got {name!r}.")


def listener_hosts(local, scheme, aliases=()):
    """Return the local address and explicitly configured Host values."""
    address, port = local[0], local[1]
    names = [address]
    try:
        if IPv4Address(address).is_loopback:
            names.append("localhost")
    except ValueError:
        pass
    hosts = {f"{name}:{port}" for name in names}
    default_port = DEFAULT_PORTS[scheme]
    if port == default_port:
        hosts.update(names)
    if aliases and scheme == "https":
        hosts.add(address)  # The public HTTPS port can be redirected to this listener.
    for alias in aliases:
        hosts.update((alias, f"{alias}:{port}", f"{alias}:{default_port}"))
    return hosts


def listener_host(headers, local, scheme, aliases=()):
    """Return the single Host header if it names the connected listener; otherwise None."""
    values = headers.get_all("Host") or []
    if len(values) != 1:
        return None
    host = values[0].strip().lower()
    return host if host in listener_hosts(local, scheme, aliases) else None


def same_origin_browser(headers, host, scheme, *, stop=False):
    """Require a same-origin browser write or a STOP without cross-site evidence."""
    origins = headers.get_all("Origin") or []
    sites = [site.strip().lower() for site in headers.get_all("Sec-Fetch-Site") or []]
    expected = f"{scheme}://{host}"
    matching_origin = origins == [expected]
    if stop:
        # Browsers omit the default port from Origin even if Host includes it.
        hostname, separator, port = host.partition(":")
        default_port = str(DEFAULT_PORTS[scheme])
        if not separator:
            matching_origin |= origins == [f"{expected}:{default_port}"]
        elif port == default_port:
            matching_origin |= origins == [f"{scheme}://{hostname}"]
        return matching_origin or (
            origins in ([], ["null"]) and not {"same-site", "cross-site"}.intersection(sites)
        )
    # Sec-Fetch-Site is only sent to trustworthy origins, so plain hotspot HTTP may omit it.
    return matching_origin and sites in ([], ["same-origin"])


def websocket_accept(key):
    try:
        if len(key) != 24 or len(base64.b64decode(key, validate=True)) != 16:
            return None
    except ValueError:
        return None
    # SHA-1 here is the WebSocket protocol handshake rather than authentication.
    return base64.b64encode(hashlib.sha1((key + WS_MAGIC).encode("ascii")).digest()).decode("ascii")


def text_frame(payload):
    size = len(payload)
    if size < 126:
        return bytes((0x81, size)) + payload
    return b"\x81\x7e" + struct.pack("!H", size) + payload


class GcsGateway:
    def __init__(self, port, done, tiles=None, *, satellite=None):
        self.port = port
        self.done = done
        self.tiles = tiles.resolve() if tiles else None
        self.satellite = satellite
        self._lab_slots = threading.BoundedSemaphore(3)
        self._export_slots = threading.BoundedSemaphore(2)
        self._watch_slot = threading.BoundedSemaphore(1)
        self._navigation_slot = threading.BoundedSemaphore(1)
        self._streams = threading.BoundedSemaphore(4)
        self._lock = threading.Lock()
        self._status = None
        self._track = deque(maxlen=300)
        self._track_sample = None

    def request(self, method, route, data=None, *, limit=MAX_EXPORT, observer=False, navigation=False):
        export = LAB_EXPORT.fullmatch(route.partition("?")[0]) is not None
        slots = (self._navigation_slot if navigation else self._watch_slot if observer else
                 self._export_slots if export else self._lab_slots)
        if not slots.acquire(blocking=False):
            return 503, b'{"error":"Experiment service is busy."}', "application/json"
        try:
            connection = HTTPConnection("127.0.0.1", self.port, timeout=0.08 if navigation else 10 if export else 1)
            try:
                headers = {"Content-Type": "application/json"} if data is not None else {}
                connection.request(method, route, body=data, headers=headers)
                response = connection.getresponse()
                content_type = response.headers.get_content_type()
                length = response.length
                if content_type not in CONTENT_TYPES or (length is not None and length > limit):
                    raise ValueError("Unexpected recorder response.")
                body = response.read(limit + 1)
                if len(body) > limit:
                    raise ValueError("Recorder response is too large.")
                return response.status, body, content_type
            finally:
                connection.close()
        except (OSError, HTTPException, ValueError):
            return 503, b'{"error":"Experiment recorder is unavailable."}', "application/json"
        finally:
            slots.release()

    def navigation(self):
        code, body, _ = self.request("GET", "/api/navigation", limit=4096, navigation=True)
        try:
            snapshot = json.loads(body) if code == 200 else None
        except (ValueError, RecursionError):
            snapshot = None
        return snapshot if isinstance(snapshot, dict) else None

    def watch(self):
        while not self.done.is_set():
            code, body, _ = self.request("GET", "/api/status", limit=128 * 1024, observer=True)
            try:
                snapshot = json.loads(body) if code == 200 else None
            except (ValueError, RecursionError):
                snapshot = None
            self.capture(snapshot if isinstance(snapshot, dict) else None)
            self.done.wait(1)

    def capture(self, snapshot):
        with self._lock:
            self._status = snapshot
            if not snapshot:
                return
            latest = mapping(snapshot.get("latest"))
            gps = mapping(latest.get("gps"))
            data = mapping(gps.get("data"))
            lat, lon = data.get("latitude_deg"), data.get("longitude_deg")
            timestamp = gps.get("capture_seconds")
            simulated = bool(snapshot.get("simulated"))
            if self._track and self._track[-1]["simulated"] != simulated:
                self._track.clear()
                self._track_sample = None
            if (gps.get("valid") is True and timestamp != self._track_sample and finite(timestamp)
                    and finite(lat) and finite(lon) and abs(lat) <= 90 and abs(lon) <= 180):
                self._track_sample = timestamp
                self._track.append({"timestamp": timestamp, "lat": lat, "lon": lon, "simulated": simulated})

    def health(self):
        with self._lock:
            return {"recorder_online": self._status is not None,
                    "recording": bool(self._status and self._status.get("active"))}

    def overview(self):
        with self._lock:
            return {"lab": self._status, "track": list(self._track), "offline_tiles": self.tiles is not None,
                    "satellite_tiles": self.satellite is not None}

    def latest_tile_position(self):
        with self._lock:
            return (self._track[-1]["lat"], self._track[-1]["lon"]) if self._track else None

    def tile(self, path):
        match = TILE_ROUTE.fullmatch(path) if self.tiles is not None else None
        if match is None:
            return None
        z, x, y = map(int, match.groups())
        if z > 22 or x >= 2 ** z or y >= 2 ** z:
            return None
        tile = (self.tiles / str(z) / str(x) / f"{y}.png").resolve()
        try:
            if not tile.is_relative_to(self.tiles) or not tile.is_file():
                return None
            with tile.open("rb") as source:
                payload = source.read(1024 * 1024 + 1)
            if len(payload) <= 1024 * 1024 and payload.startswith(b"\x89PNG\r\n\x1a\n"):
                return payload
        except OSError:
            pass
        return None

    def stream(self, handler, host):
        headers = handler.headers
        scheme = "https" if handler.server.tls is not None else "http"
        key = websocket_accept(headers.get("Sec-WebSocket-Key", ""))
        connection = {value.strip().lower() for value in headers.get("Connection", "").split(",")}
        if (not same_origin_browser(headers, host, scheme) or key is None
                or headers.get("Upgrade", "").lower() != "websocket" or "upgrade" not in connection
                or headers.get("Sec-WebSocket-Version") != "13"):
            handler.reply(400, {"error": "Expected a same-origin telemetry WebSocket."})
            return
        if not self._streams.acquire(blocking=False):
            handler.reply(503, {"error": "All telemetry stream slots are in use."})
            return
        try:
            handler.protocol_version = "HTTP/1.1"
            handler.close_connection = True
            handler.send_response(101)
            handler.send_header("Upgrade", "websocket")
            handler.send_header("Connection", "Upgrade")
            handler.send_header("Sec-WebSocket-Accept", key)
            handler.end_headers()
            # This stream is server-only. Browser telemetry has no messages to send.
            deadline = time.monotonic() + 120
            while not self.done.is_set() and time.monotonic() < deadline:
                state = handler.server.control.status()
                keys = ("online", "simulated", "armed", "firmware_armed", "left", "right")
                pilot = {name: state[name] for name in keys}
                payload = json.dumps({"pilot": pilot, **self.health()}).encode()
                handler.wfile.write(text_frame(payload))
                readable, _, _ = select.select([handler.connection], [], [], 0.25)
                if readable:
                    break
            handler.wfile.write(b"\x88\x02\x03\xe8")
        except (OSError, ValueError):
            pass
        finally:
            self._streams.release()


def finite(value):
    return type(value) in (float, int) and -1e15 < value < 1e15


def mapping(value):
    return value if isinstance(value, dict) else {}
