"""Live buoy perception: shared camera frames in, a one-line boat map out.

Run as its own process (python -m roboat.perception.live). It reads the ZED
frame files that roboat-live exports and the OAK preview JPEG, detects and
ranges buoys, fuses them, and atomically rewrites the boat map snapshot that
the server shows. A snapshot is written every cycle; it is invalid with no
objects when no camera has a fresh frame. A bad frame is counted and logged
and never stops the loop. This process only reads frames and writes files:
it never imports server, serial, or actuator code.
"""

import argparse
from collections import deque
from dataclasses import asdict, dataclass
import logging
import math
import os
from pathlib import Path
import signal
import threading
import time

from roboat.core.mounts import REPO_DEFAULT as DEFAULT_MOUNTS
from roboat.core.mounts import load_config as load_mounts
from roboat.core.records import Record, write_record
from roboat.perception import detector, frames, pipeline
from roboat.perception.boat_map import fuse, snapshot_record, write_snapshot
from roboat.perception.camera_model import load_zed_stereo_conf


LOGGER = logging.getLogger("roboat.perception.live")
DEFAULT_COLORS = Path(__file__).resolve().parents[2] / "config" / "buoy-colors.json"
ZED_CAMERAS = ("zed_front", "zed_rear")
OAK_CAMERA = "oak"
SNAPSHOT_SOURCE = "perception"
FUTURE_TOLERANCE_S = 0.25  # the map reader's own tolerance for clock skew
ERROR_LOG_INTERVAL_S = 5.0
REPORT_INTERVAL_S = 30.0


@dataclass(frozen=True)
class Source:
    camera: str
    path: Path
    kind: str  # "rbf" (shared frame file) or "jpeg" (plain JPEG, capture time = mtime)


@dataclass(frozen=True)
class Frame:
    camera: str
    sequence: int
    capture_seconds: float
    layout: str
    jpeg: bytes


def build_sources(frames_dir=None, oak_preview=None):
    sources = []
    if frames_dir is not None:
        sources += [Source(camera, Path(frames_dir) / f"{camera}.rbf", "rbf") for camera in ZED_CAMERAS]
    if oak_preview is not None:
        sources.append(Source(OAK_CAMERA, Path(oak_preview), "jpeg"))
    return sources


def _observation_json(observation):
    data = asdict(observation)
    data["bbox"] = list(observation.bbox)
    for key, digits in (("bearing_deg", 2), ("depth_m", 3), ("range_m", 3), ("starboard_m", 3), ("ahead_m", 3),
                        ("score", 4)):
        if data[key] is not None:
            data[key] = round(data[key], digits)
    return data


class LiveLoop:
    """One perception cycle at a time; process(frame) -> observations is injected."""

    def __init__(self, sources, process, *, output, run_id, revision, max_age_s=0.5, log=None,
                 clock=time.time, timer=time.perf_counter):
        self.sources = list(sources)
        self.process = process
        self.output = Path(output)
        self.run_id = run_id
        self.revision = revision
        self.max_age_s = max_age_s
        self.clock = clock
        self.timer = timer
        self.sequence = 0
        self.stats = {"cycles": 0, "frames": 0, "errors": 0, "stale": 0, "repeats": 0, "write_failures": 0}
        self.latencies_s = deque(maxlen=200)
        self._signatures = {}
        self._last_sequence = {}
        self._jpeg_sequence = {}
        self._current = {}  # camera -> (capture_seconds, observations)
        self._last_error_log = {}
        self._log = None if log is None else Path(log).open("a", encoding="utf-8", buffering=1)

    def close(self):
        if self._log is not None:
            self._log.close()
            self._log = None

    def _read(self, source):
        """The source's new frame, or None when absent or unchanged."""
        try:
            with source.path.open("rb") as handle:
                status = os.fstat(handle.fileno())
                signature = (status.st_ino, status.st_mtime_ns, status.st_size)
                if self._signatures.get(source.camera) == signature:
                    return None
                # Remember the file before decoding so a corrupt one is counted once.
                self._signatures[source.camera] = signature
                data = handle.read(frames.MAX_FRAME_BYTES + 1)
        except FileNotFoundError:
            return None
        if source.kind == "jpeg":
            if len(data) > frames.MAX_FRAME_BYTES or data[:2] != b"\xff\xd8":
                raise ValueError("Preview file is not a JPEG.")
            sequence = self._jpeg_sequence.get(source.camera, -1) + 1
            self._jpeg_sequence[source.camera] = sequence
            return Frame(source.camera, sequence, status.st_mtime_ns / 1e9, "mono", data)
        header, jpeg = frames.decode_frame(data)
        if self._last_sequence.get(source.camera) == header["sequence"]:
            self.stats["repeats"] += 1
            return None
        self._last_sequence[source.camera] = header["sequence"]
        return Frame(source.camera, header["sequence"], float(header["capture_seconds"]), header["layout"], jpeg)

    def _error(self, camera, error, now):
        self.stats["errors"] += 1
        if now - self._last_error_log.get(camera, -math.inf) >= ERROR_LOG_INTERVAL_S:
            self._last_error_log[camera] = now
            LOGGER.warning("%s frame failed (%d errors so far): %s: %s", camera, self.stats["errors"],
                           type(error).__name__, error)

    def _write_log(self, frame, valid, data):
        if self._log is None:
            return
        try:
            write_record(self._log, Record(self.run_id, frame.camera, frame.sequence, frame.capture_seconds,
                                           self.revision, "buoy_detections", valid, data))
        except (OSError, ValueError) as error:
            self._error(frame.camera, error, self.clock())

    def _handle(self, source, now):
        try:
            frame = self._read(source)
        except (OSError, ValueError) as error:
            self._error(source.camera, error, now)
            return
        if frame is None:
            return
        if not now - self.max_age_s <= frame.capture_seconds <= now + FUTURE_TOLERANCE_S:
            self.stats["stale"] += 1
            return
        started = self.timer()
        try:
            observations = list(self.process(frame))
        except Exception as error:  # one bad frame must never stop the loop
            self._current.pop(source.camera, None)
            self._error(source.camera, error, now)
            self._write_log(frame, False, {"camera": frame.camera, "frame_sequence": frame.sequence,
                                           "error": f"{type(error).__name__}: {error}"[:300]})
            return
        latency = self.timer() - started
        self.latencies_s.append(latency)
        self.stats["frames"] += 1
        self._current[source.camera] = (frame.capture_seconds, observations)
        self._write_log(frame, True, {
            "camera": frame.camera, "frame_sequence": frame.sequence, "layout": frame.layout,
            "latency_s": round(latency, 4), "age_s": round(max(0.0, self.clock() - frame.capture_seconds), 4),
            "observations": [_observation_json(item) for item in observations]})

    def cycle(self):
        """Read new frames, process fresh ones, and write one snapshot. Returns the snapshot record."""
        now = self.clock()
        self.stats["cycles"] += 1
        for source in self.sources:
            self._handle(source, now)
        now = self.clock()
        self._current = {camera: entry for camera, entry in self._current.items()
                         if now - entry[0] <= self.max_age_s}
        if self._current:
            capture = min(entry[0] for entry in self._current.values())
            objects = fuse([item for _, observations in self._current.values() for item in observations])
            valid = True
        else:
            capture, objects, valid = now, [], False
        record = snapshot_record(objects, run_id=self.run_id, source=SNAPSHOT_SOURCE, sequence=self.sequence,
                                 capture_seconds=capture, revision=self.revision, valid=valid)
        self.sequence += 1
        try:
            write_snapshot(self.output, record)
        except OSError as error:
            self.stats["write_failures"] += 1
            self._error("snapshot", error, now)
        return record

    def summary(self):
        latencies = sorted(self.latencies_s)
        p95 = latencies[math.ceil(0.95 * len(latencies)) - 1] if latencies else None
        return {**self.stats, "latency_p95_s": None if p95 is None else round(p95, 4)}


def decode_jpeg(jpeg):
    import cv2
    import numpy as np

    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("JPEG did not decode.")
    return image


class FrameProcessor:
    """Default process(frame): decode, detect, range, and place in the boat frame."""

    def __init__(self, config, mounts, models, *, water_z_m=None, decode=decode_jpeg,
                 stereo=pipeline.process_stereo, mono=pipeline.process_mono):
        self.config = config
        self.mounts = mounts
        self.models = models
        self.water_z_m = water_z_m
        self.decode = decode
        self.stereo = stereo
        self.mono = mono

    def __call__(self, frame):
        image = self.decode(frame.jpeg)
        height, width = image.shape[:2]
        mount = self.mounts[frame.camera]
        if frame.layout == "side_by_side":
            model = self.models.model(frame.camera, width // 2, height)
            rectifier = self.models.stereo(frame.camera, width // 2, height)
            return self.stereo(image, frame.camera, model, mount, self.config, rectifier=rectifier)
        model = self.models.model(frame.camera, width, height)
        return self.mono(image, frame.camera, model, mount, self.config, water_z_m=self.water_z_m)


def run(loop, stop, *, rate_hz, once=False, monotonic=time.monotonic):
    period = 1.0 / rate_hz
    last_report = monotonic()
    while not stop.is_set():
        started = monotonic()
        try:
            loop.cycle()
        except Exception:  # keep running; the next cycle rewrites the snapshot
            loop.stats["errors"] += 1
            LOGGER.exception("Perception cycle failed")
        if once:
            break
        if started - last_report >= REPORT_INTERVAL_S:
            last_report = started
            LOGGER.info("perception %s", loop.summary())
        stop.wait(max(0.0, period - (monotonic() - started)))


def _positive(text):
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not a number") from None
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError(f"{text!r} must be a positive number")
    return value


def _calibration(text):
    camera, separator, path = text.partition("=")
    if not separator or camera not in ZED_CAMERAS or not path:
        raise argparse.ArgumentTypeError(f"use CAMERA=PATH with CAMERA one of {', '.join(ZED_CAMERAS)}")
    return camera, Path(path)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--frames", type=Path, help="directory of zed_front.rbf / zed_rear.rbf frame files")
    parser.add_argument("--oak-preview", type=Path, help="OAK preview JPEG (capture time = file mtime)")
    parser.add_argument("--mounts", type=Path, default=DEFAULT_MOUNTS)
    parser.add_argument("--colors", type=Path, default=DEFAULT_COLORS)
    parser.add_argument("--zed-calibration", type=_calibration, action="append", default=[],
                        metavar="CAMERA=PATH", help="Stereolabs SN<serial>.conf for a ZED (else nominal)")
    parser.add_argument("--zed-lens", choices=("2.1mm", "4mm"), default="2.1mm")
    parser.add_argument("--oak-hfov-deg", type=_positive, default=127.0)
    parser.add_argument("--deck-above-water-m", type=_positive, help="enables water-plane ranging on mono images")
    parser.add_argument("--output", type=Path, required=True, help="boat map snapshot (one JSONL line)")
    parser.add_argument("--log", type=Path, help="append per-frame buoy_detections records here")
    parser.add_argument("--rate-hz", type=_positive, default=10.0)
    parser.add_argument("--max-age-s", type=_positive, default=0.5)
    parser.add_argument("--run-id", default="live")
    parser.add_argument("--revision", default=os.environ.get("ROBOAT_RELEASE") or "working-tree")
    parser.add_argument("--once", action="store_true", help="run one cycle and exit")
    args = parser.parse_args(argv)
    if args.frames is None and args.oak_preview is None:
        parser.error("give --frames and/or --oak-preview")
    if args.oak_hfov_deg >= 180:
        parser.error("--oak-hfov-deg must be below 180")
    if args.rate_hz > 60:
        parser.error("--rate-hz must be at most 60")
    if args.max_age_s > 2:
        parser.error("--max-age-s must be at most 2 (the map reader drops older snapshots)")
    cameras = [camera for camera, _ in args.zed_calibration]
    if len(cameras) != len(set(cameras)):
        parser.error("give each --zed-calibration camera once")
    if not args.run_id.strip() or not args.revision.strip():
        parser.error("--run-id and --revision must be nonempty")
    return args


def load_mount_config(path, fallback=DEFAULT_MOUNTS):
    """Load the mounts Pilot saved, or the repository default before the first save (as server.py does)."""
    try:
        return load_mounts(path)
    except FileNotFoundError:
        LOGGER.info("perception: %s not found, using %s", path, fallback)
        return load_mounts(fallback)


def main(argv=None):
    args = parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    config = detector.load_config(args.colors)
    mounts = load_mount_config(args.mounts).mounts
    sources = build_sources(args.frames, args.oak_preview)
    for _, path in args.zed_calibration:
        load_zed_stereo_conf(path, 1280, 720)  # fail at startup, not on every frame
    models = pipeline.ModelSource(zed_calibrations=dict(args.zed_calibration), zed_lens=args.zed_lens,
                                  oak_hfov_deg=args.oak_hfov_deg)
    water_z = None if args.deck_above_water_m is None else -args.deck_above_water_m
    loop = LiveLoop(sources, FrameProcessor(config, mounts, models, water_z_m=water_z), output=args.output,
                    run_id=args.run_id, revision=args.revision, max_age_s=args.max_age_s, log=args.log)
    stop = threading.Event()
    previous = {signum: signal.signal(signum, lambda *_: stop.set()) for signum in (signal.SIGTERM, signal.SIGINT)}
    try:
        LOGGER.info("perception: %s -> %s", ", ".join(str(source.path) for source in sources), args.output)
        run(loop, stop, rate_hz=args.rate_hz, once=args.once)
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)
        loop.close()
        LOGGER.info("perception stopped %s", loop.summary())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
