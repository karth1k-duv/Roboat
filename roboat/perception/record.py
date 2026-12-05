"""Record shared camera frames to disk for replay, labeling, and evidence.

Polls the .rbf frame files that roboat-live exports and saves each new
frame's JPEG bytes unchanged as <out>/<camera>/<sequence>.jpg (a -N suffix
keeps an earlier file when the exporter restarted and reused a sequence). Each
saved frame appends a camera_frame record to <out>/index.jsonl. Reads files
only; never touches cameras or motors. Stdlib only.
"""

import argparse
import json
import logging
import math
import os
from pathlib import Path
import re
import signal
import sys
import threading
import time

from roboat.core.records import Record, write_record
from roboat.perception import frames


LOGGER = logging.getLogger("roboat.perception.record")
CAMERA_ID = re.compile(r"[a-z][a-z0-9_]{0,31}")
DEFAULT_CAMERAS = ("zed_front", "zed_rear")


class Recorder:
    def __init__(self, frames_dir, out_dir, cameras, *, run_id, revision):
        cameras = list(dict.fromkeys(cameras))
        bad = [camera for camera in cameras if not CAMERA_ID.fullmatch(camera)]
        if bad or not cameras:
            raise ValueError(f"Camera ids must be lowercase letters, digits, or _: {', '.join(bad) or 'none given'}.")
        # Record validates run ID and revision; check them before creating any file.
        Record(run_id, "record", 0, 0, revision, "camera_frame", True, {})
        self.frames_dir = Path(frames_dir)
        self.out_dir = Path(out_dir)
        self.cameras = cameras
        self.run_id = run_id
        self.revision = revision
        self.saved = dict.fromkeys(cameras, 0)
        self.repeats = 0
        self.errors = 0
        self._sequence = 0
        self._last_sequence = {}
        self._signatures = {}
        self.out_dir.mkdir(parents=True, exist_ok=True)
        index = self.out_dir / "index.jsonl"
        try:
            self._index = index.open("x", encoding="utf-8", buffering=1)
        except FileExistsError:
            raise ValueError(f"{index} already exists; record into a new --out directory.") from None

    def close(self):
        self._index.close()

    def _save(self, camera, header, jpeg):
        directory = self.out_dir / camera
        directory.mkdir(exist_ok=True)
        sequence, suffix = header["sequence"], 0
        while True:
            name = f"{sequence}.jpg" if suffix == 0 else f"{sequence}-{suffix}.jpg"
            try:
                with (directory / name).open("xb") as handle:
                    handle.write(jpeg)
                break
            except FileExistsError:
                suffix += 1
        data = {"camera": camera, "path": f"{camera}/{name}", "width": header["width"],
                "height": header["height"], "layout": header["layout"], "frame_sequence": sequence,
                "mode": header.get("mode")}
        write_record(self._index, Record(self.run_id, camera, self._sequence, header["capture_seconds"],
                                         self.revision, "camera_frame", True, data))
        self._sequence += 1
        self.saved[camera] += 1

    def poll(self):
        """Save every camera's frame that is new since the last poll; returns how many were saved."""
        saved = 0
        for camera in self.cameras:
            path = self.frames_dir / f"{camera}.rbf"
            try:
                status = path.stat()
                signature = (status.st_ino, status.st_mtime_ns, status.st_size)
                if self._signatures.get(camera) == signature:
                    continue
                self._signatures[camera] = signature
                header, jpeg = frames.read_frame(path)
            except FileNotFoundError:
                continue
            except (OSError, ValueError) as error:
                self.errors += 1
                LOGGER.warning("%s: %s", path.name, error)
                continue
            if self._last_sequence.get(camera) == header["sequence"]:
                self.repeats += 1
                continue
            self._last_sequence[camera] = header["sequence"]
            try:
                self._save(camera, header, jpeg)
            except (OSError, ValueError) as error:
                self.errors += 1
                LOGGER.warning("%s frame %s not saved: %s", camera, header["sequence"], error)
                continue
            saved += 1
        return saved

    def counts(self):
        return {"saved": dict(self.saved), "total": sum(self.saved.values()), "repeats": self.repeats,
                "errors": self.errors, "out": str(self.out_dir)}


def run(recorder, stop, *, fps, duration_s=None, monotonic=time.monotonic):
    period = 1.0 / fps
    started = monotonic()
    while not stop.is_set():
        tick = monotonic()
        if duration_s is not None and tick - started >= duration_s:
            break
        recorder.poll()
        stop.wait(max(0.0, period - (monotonic() - tick)))


def _positive(text):
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not a number") from None
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError(f"{text!r} must be a positive number")
    return value


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--frames", type=Path, required=True, help="directory of <camera>.rbf frame files")
    parser.add_argument("--out", type=Path, required=True, help="new recording directory")
    parser.add_argument("--camera", action="append", dest="cameras", metavar="ID",
                        help="camera id to record (repeatable; default zed_front and zed_rear)")
    parser.add_argument("--fps", type=_positive, default=5.0, help="polls per second (at most one frame per camera each)")
    parser.add_argument("--duration-s", type=_positive)
    parser.add_argument("--run-id", default=time.strftime("record-%Y%m%dT%H%M%SZ", time.gmtime()))
    parser.add_argument("--revision", default=os.environ.get("ROBOAT_RELEASE") or "working-tree")
    args = parser.parse_args(argv)
    if args.fps > 30:
        parser.error("--fps must be at most 30")
    args.cameras = args.cameras or list(DEFAULT_CAMERAS)
    return args


def main(argv=None):
    args = parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    try:
        recorder = Recorder(args.frames, args.out, args.cameras, run_id=args.run_id, revision=args.revision)
    except (OSError, ValueError) as error:
        print(f"record: {error}", file=sys.stderr)
        return 2
    stop = threading.Event()
    previous = {signum: signal.signal(signum, lambda *_: stop.set()) for signum in (signal.SIGTERM, signal.SIGINT)}
    try:
        run(recorder, stop, fps=args.fps, duration_s=args.duration_s)
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)
        recorder.close()
    print(json.dumps(recorder.counts()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
