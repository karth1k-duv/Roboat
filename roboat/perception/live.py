"""Live buoy perception: shared camera frames in, a one-line boat map out.

Run as its own process (python -m roboat.perception.live). It reads the ZED
frame files that roboat-live exports and the OAK preview JPEG, detects and
ranges buoys, fuses them, and atomically rewrites the boat map snapshot that
the server shows.

Each camera has its own worker thread. It checks its file's stat every
--poll-s (default 1 ms), processes a new frame at once, and publishes a fresh
snapshot as soon as that frame is done, so a buoy reaches the map with the
least delay. Raw (bgr24) frames are wrapped in place with no decode. A ZED's
two eyes are detected at the same time on a small per-camera pool. A
heartbeat at --rate-hz rewrites the snapshot when nothing else has, so with
no fresh camera the map gets an invalid snapshot with no objects. A bad frame
is counted and logged and never stops its thread or the others. This process
only reads frames and writes files: it never imports server, serial, or
actuator code.
"""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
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
from roboat.core.tuning import TuningStore, TuningWatcher, default_path as tuning_path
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
DEFAULT_POLL_S = 0.001
MISSING_POLL_S = 0.05
JOIN_TIMEOUT_S = 5.0
EYE_WORKERS = 2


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
    payload: object  # JPEG bytes, or raw BGR rows when encoding is "bgr24" (often a memoryview)
    encoding: str = "jpeg"
    width: int | None = None
    height: int | None = None


@dataclass(frozen=True)
class RuntimeTuning:
    config: detector.DetectorConfig
    version: int
    zed_lens: str
    oak_hfov_deg: float
    deck_above_water_m: float | None
    rate_hz: float
    poll_s: float
    max_age_s: float
    merge_m: float


class PerceptionTuning:
    """Translate a saved section into the detector and runtime's typed settings."""

    def __init__(self, watcher, *, colors=DEFAULT_COLORS, overrides=None):
        self.watcher = watcher
        self.custom_colors = None if Path(colors).resolve() == DEFAULT_COLORS else detector.load_config(colors)
        self.overrides = dict(overrides or {})
        self.snapshot = None
        self.settings = None

    def poll(self):
        snapshot = self.watcher.poll()
        if snapshot != self.snapshot:
            document = self.watcher.configuration(snapshot)
            runtime = document.pop("runtime")
            config = self.custom_colors or detector.parse_config(document)
            self.settings = RuntimeTuning(config, snapshot["version"], **{**runtime, **self.overrides})
            self.snapshot = snapshot
        return self.settings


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


def _signature(status):
    return status.st_ino, status.st_mtime_ns, status.st_size


def _p95(values):
    values = sorted(values)
    return round(values[math.ceil(0.95 * len(values)) - 1], 4) if values else None


class LiveLoop:
    """Shared perception state; process(frame) -> observations is injected.

    Each source is read by one thread at a time (step), while the fused map
    state, counters, the log and the snapshot file are guarded by one lock.
    cycle() runs every source once in the calling thread (--once and tests).
    """

    def __init__(self, sources, process, *, output, run_id, revision, max_age_s=0.5, log=None,
                 clock=time.time, timer=time.perf_counter):
        self.sources = list(sources)
        self.process = process
        self.output = Path(output)
        self.run_id = run_id
        self.revision = revision
        self.max_age_s = max_age_s
        self.merge_m = 0.75
        self.tuning = None
        self.clock = clock
        self.timer = timer
        self.sequence = 0
        self.stats = {"cycles": 0, "snapshots": 0, "frames": 0, "errors": 0, "stale": 0, "repeats": 0,
                      "write_failures": 0}
        self.latencies_s = deque(maxlen=200)  # wrap or decode + detect + range, per frame
        self.ages_s = deque(maxlen=200)  # capture to processed; the snapshot is written right after
        self._lock = threading.RLock()
        self._last_publish = None  # time.monotonic() of the last snapshot
        # Per-camera read state: each camera's entries are only touched by that camera's thread.
        self._signatures = {}
        self.missing = set()  # cameras whose frame file is absent
        self._last_sequence = {}
        self._jpeg_sequence = {}
        self._current = {}  # camera -> (capture_seconds, sequence, observations), guarded by _lock
        self._last_error_log = {}
        self._log = None if log is None else Path(log).open("a", encoding="utf-8", buffering=1)

    def close(self):
        with self._lock:
            if self._log is not None:
                self._log.close()
                self._log = None

    def apply_tuning(self, settings):
        with self._lock:
            if self.tuning == settings:
                return
            self.process.configure(settings)
            self.max_age_s = settings.max_age_s
            self.merge_m = settings.merge_m
            self.tuning = settings
            self._current.clear()
            self._last_publish = None

    def _count(self, key):
        with self._lock:
            self.stats[key] += 1

    def _read(self, source):
        """The source's new frame, or None when absent or unchanged."""
        try:
            # A stat is the cheap check made every poll; the file is opened only when it changed.
            signature = _signature(os.stat(source.path))
            if self._signatures.get(source.camera) == signature:
                return None
            # Remember the file before decoding so a corrupt one is counted once.
            self._signatures[source.camera] = signature
            data, status = frames.read_bytes(source.path)
        except FileNotFoundError:
            self.missing.add(source.camera)
            return None
        self.missing.discard(source.camera)
        # The file read may be newer than the one stat saw; remember what was actually read.
        self._signatures[source.camera] = _signature(status)
        if source.kind == "jpeg":
            if data[:2] != b"\xff\xd8":
                raise ValueError("Preview file is not a JPEG.")
            sequence = self._jpeg_sequence.get(source.camera, -1) + 1
            self._jpeg_sequence[source.camera] = sequence
            return Frame(source.camera, sequence, status.st_mtime_ns / 1e9, "mono", data)
        header, payload = frames.decode_frame(data)
        if self._last_sequence.get(source.camera) == header["sequence"]:
            self._count("repeats")
            return None
        self._last_sequence[source.camera] = header["sequence"]
        return Frame(source.camera, header["sequence"], float(header["capture_seconds"]), header["layout"],
                     payload, frames.encoding(header), header["width"], header["height"])

    def _error(self, camera, error, now):
        with self._lock:
            self.stats["errors"] += 1
            errors = self.stats["errors"]
            if now - self._last_error_log.get(camera, -math.inf) < ERROR_LOG_INTERVAL_S:
                return
            self._last_error_log[camera] = now
        LOGGER.warning("%s frame failed (%d errors so far): %s: %s", camera, errors, type(error).__name__, error)

    def _write_log(self, frame, valid, data):
        with self._lock:
            if self._log is None:
                return
            try:
                write_record(self._log, Record(self.run_id, frame.camera, frame.sequence, frame.capture_seconds,
                                               self.revision, "buoy_detections", valid, data))
            except (OSError, ValueError) as error:
                self._error(frame.camera, error, self.clock())

    def _handle(self, source, now):
        """Read and process the source's new frame; True when the map state changed."""
        try:
            frame = self._read(source)
        except (OSError, ValueError) as error:
            self._error(source.camera, error, now)
            return False
        if frame is None:
            return False
        with self._lock:
            tuning, max_age_s = self.tuning, self.max_age_s
        if not now - max_age_s <= frame.capture_seconds <= now + FUTURE_TOLERANCE_S:
            self._count("stale")
            return False
        started = self.timer()
        try:
            observations = list(self.process(frame))
        except Exception as error:  # one bad frame must never stop the loop
            with self._lock:
                if tuning is not self.tuning:
                    return False
                self._current.pop(source.camera, None)
            self._error(source.camera, error, now)
            self._write_log(frame, False, {"camera": frame.camera, "frame_sequence": frame.sequence,
                                           "error": f"{type(error).__name__}: {error}"[:300]})
            return True
        latency = self.timer() - started
        age = max(0.0, self.clock() - frame.capture_seconds)
        with self._lock:
            if tuning is not self.tuning:
                return False
            self.latencies_s.append(latency)
            self.ages_s.append(age)
            self.stats["frames"] += 1
            self._current[source.camera] = (frame.capture_seconds, frame.sequence, observations)
        self._write_log(frame, True, {
            "camera": frame.camera, "frame_sequence": frame.sequence, "layout": frame.layout,
            **({"tuning_version": tuning.version} if tuning is not None else {}),
            "latency_s": round(latency, 4), "age_s": round(age, 4),
            "observations": [_observation_json(item) for item in observations]})
        return True

    def publish(self):
        """Fuse every fresh camera's latest observations and write one snapshot. Returns the record."""
        with self._lock:
            now = self.clock()
            self._current = {camera: entry for camera, entry in self._current.items()
                             if now - entry[0] <= self.max_age_s}
            if self._current:
                capture = min(entry[0] for entry in self._current.values())
                objects = fuse([item for _, _, observations in self._current.values() for item in observations],
                               merge_m=self.merge_m)
                valid = True
            else:
                capture, objects, valid = now, [], False
            record = snapshot_record(objects, run_id=self.run_id, source=SNAPSHOT_SOURCE, sequence=self.sequence,
                                     capture_seconds=capture, revision=self.revision, valid=valid,
                                     inputs=[{"source": source, "sequence": seq, "capture_seconds": timestamp,
                                              "revision": self.revision, "valid": True}
                                             for source, (timestamp, seq, _) in sorted(self._current.items())])
            self.sequence += 1
            self.stats["snapshots"] += 1
            self._last_publish = time.monotonic()
            try:
                write_snapshot(self.output, record)
            except OSError as error:
                self.stats["write_failures"] += 1
                self._error("snapshot", error, now)
            return record

    def step(self, source):
        """One poll of one source; publishes right after a frame is processed. True when it did."""
        if not self._handle(source, self.clock()):
            return False
        self.publish()
        return True

    def heartbeat(self, period_s):
        """Publish when no snapshot was written for period_s, so a silent camera expires on the map."""
        with self._lock:
            due = self._last_publish is None or time.monotonic() - self._last_publish >= period_s
            if due:
                self.publish()
        return due

    def cycle(self):
        """Read new frames, process fresh ones, and write one snapshot. Returns the snapshot record."""
        now = self.clock()
        self._count("cycles")
        for source in self.sources:
            self._handle(source, now)
        return self.publish()

    def summary(self):
        with self._lock:
            return {**self.stats, "latency_p95_s": _p95(self.latencies_s), "age_p95_s": _p95(self.ages_s)}


def decode_jpeg(jpeg):
    import cv2
    import numpy as np

    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("JPEG did not decode.")
    return image


def wrap_bgr24(payload, width, height):
    """A (height, width, 3) uint8 view of raw BGR rows: no copy and no decode."""
    import numpy as np

    return np.frombuffer(payload, np.uint8).reshape(height, width, 3)


class FrameProcessor:
    """Default process(frame): wrap or decode, detect, range, and place in the boat frame.

    Each camera gets its own small thread pool so a ZED's two eyes are
    detected at once; close() shuts the pools down.
    """

    def __init__(self, config, mounts, models, *, water_z_m=None, decode=decode_jpeg,
                 stereo=pipeline.process_stereo, mono=pipeline.process_mono, eye_workers=EYE_WORKERS):
        self._processing = config, models, water_z_m
        self.mounts = mounts
        self.decode = decode
        self.stereo = stereo
        self.mono = mono
        self.eye_workers = eye_workers
        self._executors = {}
        self._lock = threading.Lock()

    def configure(self, settings):
        _, models, _ = self._processing
        if (settings.zed_lens, settings.oak_hfov_deg) != (models.zed_lens, models.oak_hfov_deg):
            models = pipeline.ModelSource(zed_calibrations=models.zed_calibrations, zed_lens=settings.zed_lens,
                                          oak_hfov_deg=settings.oak_hfov_deg)
        height = settings.deck_above_water_m
        self._processing = settings.config, models, None if height is None else -height

    def executor(self, camera):
        with self._lock:
            if camera not in self._executors:
                self._executors[camera] = ThreadPoolExecutor(max_workers=self.eye_workers,
                                                             thread_name_prefix=f"perception-{camera}-eye")
            return self._executors[camera]

    def close(self):
        with self._lock:
            executors, self._executors = list(self._executors.values()), {}
        for executor in executors:
            executor.shutdown(wait=True)

    def image(self, frame):
        if frame.encoding == "bgr24":
            return wrap_bgr24(frame.payload, frame.width, frame.height)
        return self.decode(frame.payload)

    def __call__(self, frame):
        config, models, water_z_m = self._processing
        image = self.image(frame)
        height, width = image.shape[:2]
        mount = self.mounts[frame.camera]
        if frame.layout == "side_by_side":
            model = models.model(frame.camera, width // 2, height)
            rectifier = models.stereo(frame.camera, width // 2, height)
            return self.stereo(image, frame.camera, model, mount, config, rectifier=rectifier,
                               executor=self.executor(frame.camera))
        model = models.model(frame.camera, width, height)
        return self.mono(image, frame.camera, model, mount, config, water_z_m=water_z_m)


def _worker(loop, source, stop, poll_s):
    """Poll one source until stop; a new frame is processed and published as soon as it appears."""
    while not stop.is_set():
        try:
            busy = loop.step(source)
        except Exception as error:  # never let one camera's thread die
            loop._error(source.camera, error, loop.clock())
            busy = False
        if not busy:
            # An absent file (camera unplugged, Pilot restarting) is polled slowly instead of every millisecond.
            interval = poll_s if loop.tuning is None else loop.tuning.poll_s
            stop.wait(max(interval, MISSING_POLL_S) if source.camera in loop.missing else interval)


def run(loop, stop, *, rate_hz, poll_s=DEFAULT_POLL_S, once=False, monotonic=time.monotonic, tuning=None):
    """Run until stop: one worker thread per source plus a heartbeat here. once runs a single cycle."""
    if tuning is not None:
        loop.apply_tuning(tuning.poll())
        rate_hz = loop.tuning.rate_hz
    if once:
        try:
            loop.cycle()
        except Exception:
            loop.stats["errors"] += 1
            LOGGER.exception("Perception cycle failed")
        return
    workers = [threading.Thread(target=_worker, args=(loop, source, stop, poll_s), daemon=True,
                                name=f"perception-{source.camera}") for source in loop.sources]
    for worker in workers:
        worker.start()
    period = 1.0 / rate_hz
    last_report = monotonic()
    try:
        while not stop.wait(period if tuning is None else min(period, 1.0)):
            try:
                if tuning is not None:
                    loop.apply_tuning(tuning.poll())
                    period = 1.0 / loop.tuning.rate_hz
                loop.heartbeat(period)
            except Exception:  # keep running; the next heartbeat or frame rewrites the snapshot
                loop._count("errors")
                LOGGER.exception("Perception heartbeat failed")
            if monotonic() - last_report >= REPORT_INTERVAL_S:
                last_report = monotonic()
                LOGGER.info("perception %s", loop.summary())
    finally:
        stop.set()
        for worker in workers:
            worker.join(JOIN_TIMEOUT_S)
            if worker.is_alive():
                LOGGER.warning("perception: %s did not stop within %g s", worker.name, JOIN_TIMEOUT_S)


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
    parser.add_argument("--tuning", type=Path, default=tuning_path(), help="shared Ground Control tuning file")
    parser.add_argument("--zed-calibration", type=_calibration, action="append", default=[],
                        metavar="CAMERA=PATH", help="Stereolabs SN<serial>.conf for a ZED (else nominal)")
    parser.add_argument("--zed-lens", choices=("2.1mm", "4mm"), default=argparse.SUPPRESS)
    parser.add_argument("--oak-hfov-deg", type=_positive, default=argparse.SUPPRESS)
    parser.add_argument("--deck-above-water-m", type=_positive, default=argparse.SUPPRESS,
                        help="enables water-plane ranging on mono images")
    parser.add_argument("--output", type=Path, required=True, help="boat map snapshot (one JSONL line)")
    parser.add_argument("--log", type=Path, help="append per-frame buoy_detections records here")
    parser.add_argument("--rate-hz", type=_positive, default=argparse.SUPPRESS,
                        help="heartbeat: rewrite the snapshot at least this often when no frame arrives (default 10)")
    parser.add_argument("--poll-s", type=_positive, default=argparse.SUPPRESS,
                        help="how often each camera thread checks its file for a new frame (default 0.001)")
    parser.add_argument("--max-age-s", type=_positive, default=argparse.SUPPRESS)
    parser.add_argument("--run-id", default="live")
    parser.add_argument("--revision", default=os.environ.get("ROBOAT_RELEASE") or "working-tree")
    parser.add_argument("--once", action="store_true", help="read every source once, write one snapshot, and exit")
    args = parser.parse_args(argv)
    if args.frames is None and args.oak_preview is None:
        parser.error("give --frames and/or --oak-preview")
    section = TuningStore(args.tuning).section("perception")
    runtime = section.configuration(section.defaults)["runtime"]
    args.runtime_overrides = {key: vars(args)[key] for key in runtime if key in vars(args)}
    for key, value in runtime.items():
        if not hasattr(args, key):
            setattr(args, key, value)
    if args.oak_hfov_deg >= 180:
        parser.error("--oak-hfov-deg must be below 180")
    if args.rate_hz > 60:
        parser.error("--rate-hz must be at most 60")
    if args.poll_s > 1:
        parser.error("--poll-s must be at most 1")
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


def detector_backend():
    """The detector backend for the startup log; never fails startup."""
    try:
        return detector.backend()
    except ImportError as error:
        return f"unavailable ({error})"


def main(argv=None):
    args = parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    tuning = PerceptionTuning(TuningWatcher(TuningStore(args.tuning), "perception"), colors=args.colors,
                             overrides=args.runtime_overrides)
    settings = tuning.poll()
    mounts = load_mount_config(args.mounts).mounts
    sources = build_sources(args.frames, args.oak_preview)
    for _, path in args.zed_calibration:
        load_zed_stereo_conf(path, 1280, 720)  # fail at startup, not on every frame
    models = pipeline.ModelSource(zed_calibrations=dict(args.zed_calibration), zed_lens=settings.zed_lens,
                                  oak_hfov_deg=settings.oak_hfov_deg)
    processor = FrameProcessor(settings.config, mounts, models)
    loop = LiveLoop(sources, processor, output=args.output, run_id=args.run_id, revision=args.revision,
                    max_age_s=args.max_age_s, log=args.log)
    stop = threading.Event()
    previous = {signum: signal.signal(signum, lambda *_: stop.set()) for signum in (signal.SIGTERM, signal.SIGINT)}
    try:
        LOGGER.info("perception: %s -> %s (detector backend %s)", ", ".join(str(source.path) for source in sources),
                    args.output, detector_backend())
        run(loop, stop, rate_hz=settings.rate_hz, poll_s=settings.poll_s, once=args.once, tuning=tuning)
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)
        processor.close()
        loop.close()
        LOGGER.info("perception stopped %s", loop.summary())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
