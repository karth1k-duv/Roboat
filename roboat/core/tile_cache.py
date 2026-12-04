"""Disk cache and background downloads for the Ground Control satellite map."""

from http.client import HTTPException
import math
import os
from pathlib import Path
import re
import stat
from string import Formatter
import tempfile
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


DEFAULT_URL = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
SATELLITE_ROUTE = "/api/gcs/tiles/sat/"
PREFETCH_ROUTE = "/api/gcs/tiles/prefetch"
TILE_PATH = re.compile(SATELLITE_ROUTE + r"([0-9]{1,2})/([0-9]{1,7})/([0-9]{1,7})\.jpg")
MAX_TILE_BYTES = 1024 * 1024
MAX_PREFETCH_TILES = 6000
PREFETCH_RADIUS = 1500
PREFETCH_ZOOMS = range(14, 20)
MERCATOR_LIMIT = 85.0511


def tile_url_host(template):
    message = "Tile URL must be an HTTP or HTTPS template with {z}, {x}, and {y}."
    try:
        fields = {field for _, field, _, _ in Formatter().parse(template)}
        url = urlsplit(template.format(z=1, x=0, y=0))
        if (not {"z", "x", "y"} <= fields or url.scheme not in ("http", "https")
                or not url.hostname or url.username is not None):
            raise ValueError
        url.port  # Validate a configured port before serving requests.
    except (ValueError, KeyError, IndexError, AttributeError) as error:
        raise ValueError(message) from error
    return url.hostname


def valid_tile(z, x, y):
    return (all(type(value) is int for value in (z, x, y))
            and 1 <= z <= 20 and 0 <= x < 2 ** z and 0 <= y < 2 ** z)


def parse_tile_path(path):
    match = TILE_PATH.fullmatch(path)
    if match:
        key = tuple(map(int, match.groups()))
        if valid_tile(*key):
            return key
    return None


def plan_tiles(lat, lon, radius_m=PREFETCH_RADIUS, zooms=PREFETCH_ZOOMS):
    if (type(lat) not in (int, float) or type(lon) not in (int, float)
            or not (-85 <= lat <= 85 and -180 <= lon <= 180)):
        raise ValueError("Use a latitude between -85 and 85 and a longitude between -180 and 180.")
    if type(radius_m) not in (int, float) or not 0 <= radius_m < math.inf:
        raise ValueError("Use a finite, non-negative radius.")
    zooms = tuple(zooms)
    if not zooms or any(type(z) is not int or not 1 <= z <= 20 for z in zooms):
        raise ValueError("Use zoom levels from 1 to 20.")

    dlat = min(radius_m, 40_100_000) / 111320
    dlon = dlat / math.cos(math.radians(lat))
    north, south = min(MERCATOR_LIMIT, lat + dlat), max(-MERCATOR_LIMIT, lat - dlat)
    west, east = max(-180, lon - dlon), min(180, lon + dlon)

    def mercator_y(deg):
        return (1 - math.asinh(math.tan(math.radians(deg))) / math.pi) / 2

    plan = []
    for z in sorted(set(zooms)):
        n = 2 ** z
        x0, x1 = (min(n - 1, int((deg + 180) / 360 * n)) for deg in (west, east))
        y0, y1 = (max(0, min(n - 1, int(mercator_y(deg) * n))) for deg in (north, south))
        if len(plan) + (x1 - x0 + 1) * (y1 - y0 + 1) > MAX_PREFETCH_TILES:
            raise ValueError(f"Map area exceeds the {MAX_PREFETCH_TILES:,}-tile limit.")
        plan.extend((z, x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1))
    return plan


def image_type(data):
    if data.startswith(b"\xff\xd8\xff"):
        return "image/jpeg"
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png"
    return None


def local_stat(path):
    info = path.lstat()
    # Windows junctions can also redirect a cache path outside the root.
    if stat.S_ISLNK(info.st_mode) or getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT:
        raise OSError("Cache path is a link.")
    return info


def is_directory(path):
    try:
        return stat.S_ISDIR(local_stat(path).st_mode)
    except OSError:
        return False


class TileCache:
    def __init__(self, root, url_template=DEFAULT_URL, *, max_bytes=2 * 1024 ** 3,
                 timeout=4.0, max_fetches=4, offline_backoff=30.0):
        self.root = Path(root).absolute()
        self.url_template = url_template
        self.url_host = tile_url_host(url_template)
        self.max_bytes = max_bytes
        self.timeout = timeout
        self.offline_backoff = offline_backoff
        self._slots = threading.BoundedSemaphore(max_fetches)
        self._lock = threading.Lock()
        self._offline_at = None
        self._online = None
        self._totals = None
        self._stop = threading.Event()
        self._job = self._status("idle", None, None, PREFETCH_RADIUS, PREFETCH_ZOOMS, 0)

    def _tile_file(self, key, *, create=False):
        z, x, y = key
        zoom_dir = self.root / str(z)
        column = zoom_dir / str(x)
        for directory in (self.root, zoom_dir, column):
            if create:
                directory.mkdir(parents=directory == self.root, exist_ok=True)
            if not is_directory(directory):
                raise OSError("Cache directory is unavailable.")
        return column / f"{y}.jpg"

    def _read(self, key):
        try:
            path = self._tile_file(key)
            info = local_stat(path)
            if not stat.S_ISREG(info.st_mode) or info.st_size > MAX_TILE_BYTES:
                return None
            with path.open("rb") as source:
                data = source.read(MAX_TILE_BYTES + 1)
        except OSError:
            return None
        content_type = image_type(data)
        if len(data) > MAX_TILE_BYTES or content_type is None:
            return None
        now = time.time()
        if now - info.st_mtime >= 3600:
            try:
                os.utime(path, (info.st_atime, now), follow_symlinks=False)
            except OSError:
                pass
        return data, content_type

    def _files(self):
        def children(path):
            try:
                return list(path.iterdir()) if is_directory(path) else []
            except OSError:
                return []

        for zoom in children(self.root):
            if not re.fullmatch(r"[0-9]+", zoom.name):
                continue
            for column in children(zoom):
                if not re.fullmatch(r"[0-9]+", column.name):
                    continue
                for path in children(column):
                    if re.fullmatch(r"[0-9]+\.jpg", path.name):
                        try:
                            info = local_stat(path)
                            if stat.S_ISREG(info.st_mode):
                                yield path, info
                        except OSError:
                            continue

    def _usage(self):
        if self._totals is None:
            count = size = 0
            for _, info in self._files():
                count += 1
                size += info.st_size
            self._totals = count, size
        return self._totals

    def _store(self, key, data):
        count, size = self._usage()
        temp = None
        try:
            path = self._tile_file(key, create=True)
            try:
                previous = local_stat(path)
                if not stat.S_ISREG(previous.st_mode):
                    return False
            except FileNotFoundError:
                previous = None
            with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as output:
                temp = Path(output.name)
                output.write(data)
                output.flush()
            os.replace(temp, path)
            temp = None
        except OSError:
            return False
        finally:
            if temp is not None:
                try:
                    temp.unlink()
                except OSError:
                    pass

        count += previous is None
        size += len(data) - (previous.st_size if previous else 0)
        if size > self.max_bytes:
            for victim, info in sorted(self._files(), key=lambda entry: entry[1].st_mtime):
                try:
                    victim.unlink()
                except OSError:
                    continue
                count -= 1
                size -= info.st_size
                if size <= self.max_bytes * 0.9:
                    break
        self._totals = count, size
        return path.is_file()

    def _backing_off(self):
        return self._offline_at is not None and time.monotonic() - self._offline_at < self.offline_backoff

    def _fetch(self, key):
        z, x, y = key
        url = self.url_template.format(z=z, x=x, y=y)
        try:
            with urlopen(Request(url, headers={"User-Agent": "Roboat-GCS/1.0"}), timeout=self.timeout) as response:
                length = response.length
                data = response.read(MAX_TILE_BYTES + 1) if response.status == 200 else b""
        except HTTPError as error:
            error.close()
            data, length = b"", None
        except (URLError, OSError, HTTPException):
            with self._lock:
                self._online = False
                self._offline_at = time.monotonic()
            return None
        with self._lock:
            self._online = True
            self._offline_at = None
        content_type = image_type(data)
        if content_type and len(data) <= MAX_TILE_BYTES and (length is None or len(data) == length):
            return data, content_type
        return None

    def _get(self, key):
        with self._lock:
            hit = self._read(key)
            if hit is not None:
                return hit, "cached"
            if self._backing_off():
                return None, "failed"
        if not self._slots.acquire(timeout=min(0.25, self.timeout)):
            return None, "failed"
        try:
            with self._lock:
                if self._backing_off():
                    return None, "failed"
            tile = self._fetch(key)
            if tile is None:
                return None, "failed"
            with self._lock:
                saved = self._store(key, tile[0])
            return tile, "fetched" if saved else "failed"
        finally:
            self._slots.release()

    def get(self, z, x, y):
        return self._get((z, x, y))[0] if valid_tile(z, x, y) else None

    def stats(self):
        with self._lock:
            count, size = self._usage()
            return {"tiles": count, "bytes": size, "online": self._online, "url_host": self.url_host}

    @staticmethod
    def _status(state, lat, lon, radius_m, zooms, total):
        return {"state": state, "total": total, "done": 0, "fetched": 0, "cached": 0, "failed": 0,
                "lat": lat, "lon": lon, "zooms": [min(zooms), max(zooms)], "radius_m": radius_m, "message": ""}

    def prefetch_status(self):
        with self._lock:
            status = self._job.copy()
        return {**status, "cache": self.stats()}

    def start_prefetch(self, lat, lon, *, radius_m=PREFETCH_RADIUS, zooms=PREFETCH_ZOOMS):
        zooms = tuple(zooms)
        plan = plan_tiles(lat, lon, radius_m, zooms)
        with self._lock:
            busy = self._job["state"] == "running"
            if not busy:
                self._job = self._status("running", lat, lon, radius_m, zooms, len(plan))
                threading.Thread(target=self._prefetch, args=(plan,), name="GCS map prefetch", daemon=True).start()
            status = self._job.copy()
        return {**status, "cache": self.stats(), **({"busy": True} if busy else {})}

    def _prefetch(self, plan):
        state, message = "done", "Map download complete."
        try:
            for key in plan:
                if self._stop.is_set():
                    state, message = "error", "Map saving stopped."
                    break
                _, result = self._get(key)
                with self._lock:
                    self._job[result] += 1
                    self._job["done"] += 1
                    if result == "failed" and self._backing_off():
                        state, message = "offline", "The tile service is unreachable."
                        break
            else:
                if self._job["failed"]:
                    message = "Map download finished with missing tiles."
        except Exception:
            state, message = "error", "Map saving stopped unexpectedly."
        with self._lock:
            self._job.update(state=state, message=message)

    def stop(self):
        self._stop.set()
