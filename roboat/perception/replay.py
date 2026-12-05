"""Replay recorded frames or saved images through buoy perception and score them.

Input is a recording directory from roboat.perception.record (index.jsonl and
JPEGs) or a folder of .jpg/.png images (mono unless --stereo). Labels are YOLO
text files named by each frame's key (the image stem, or <camera>_<stem> for a
recording) and describe the LEFT eye. Frames without a label file are not
scored for detection; an empty label file means no buoys. Prints the
roboat.perception.metrics summary as JSON. Never touches live hardware.
"""

import argparse
import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path, PurePosixPath
import sys
import time

from roboat.core.mounts import REPO_DEFAULT as DEFAULT_MOUNTS
from roboat.core.mounts import load_config as load_mounts
from roboat.core.records import read_records
from roboat.perception import detector, metrics, pipeline
from roboat.perception.frames import LAYOUTS
from roboat.perception.live import DEFAULT_COLORS, _calibration, _positive


IMAGE_SUFFIXES = frozenset({".jpg", ".jpeg", ".png"})
BOX_COLORS = {"red": (0, 0, 255), "orange": (0, 140, 255), "yellow": (0, 255, 255), "green": (0, 200, 0),
              "blue": (255, 80, 0), "purple": (200, 0, 160)}


@dataclass(frozen=True)
class ReplayItem:
    key: str      # label file stem
    path: Path
    camera: str   # mount id
    layout: str   # "side_by_side" or "mono"


def _unique(items):
    keys = [item.key for item in items]
    duplicates = sorted({key for key in keys if keys.count(key) > 1})
    if duplicates:
        raise ValueError(f"Frames share label keys: {', '.join(duplicates[:5])}.")
    return items


def load_recording(directory):
    """Frames listed in a recording's index.jsonl, in recorded order."""
    directory = Path(directory)
    root = directory.resolve()
    items = []
    with (directory / "index.jsonl").open(encoding="utf-8") as stream:
        for record in read_records(stream):
            if record.kind != "camera_frame":
                continue
            data = record.data
            camera, relative, layout = data.get("camera"), data.get("path"), data.get("layout")
            if not isinstance(camera, str) or not camera or layout not in LAYOUTS:
                raise ValueError(f"camera_frame {record.sequence} needs a camera and a known layout.")
            if not isinstance(relative, str) or not relative:
                raise ValueError(f"camera_frame {record.sequence} has no image path.")
            pure = PurePosixPath(relative)
            path = (directory / pure).resolve()
            if pure.is_absolute() or ".." in pure.parts or root not in path.parents:
                raise ValueError(f"camera_frame {record.sequence} path {relative!r} leaves the recording.")
            items.append(ReplayItem(f"{camera}_{pure.stem}", path, camera, layout))
    return _unique(items)


def load_folder(directory, *, stereo, camera):
    paths = sorted(path for path in Path(directory).iterdir()
                   if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES)
    layout = "side_by_side" if stereo else "mono"
    return _unique([ReplayItem(path.stem, path, camera, layout) for path in paths])


def load_input(directory, *, stereo=False, camera="zed_front"):
    directory = Path(directory)
    if not directory.is_dir():
        raise ValueError(f"{directory} is not a directory.")
    if (directory / "index.jsonl").is_file():
        items = load_recording(directory)
    else:
        items = load_folder(directory, stereo=stereo, camera=camera)
    if not items:
        raise ValueError(f"{directory} has no images to replay.")
    return items


def load_names(path):
    names = [line.strip() for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip()]
    if not names:
        raise ValueError(f"{Path(path).name} lists no class names.")
    if len(names) != len(set(names)):
        raise ValueError(f"{Path(path).name} repeats a class name.")
    return names


def load_ranges(path):
    """{(frame key, box index): range_m} from CSV rows image,box_index,range_m (header optional)."""
    ranges = {}
    with Path(path).open(encoding="utf-8", newline="") as handle:
        for number, row in enumerate(csv.reader(handle), 1):
            if not row or not any(cell.strip() for cell in row):
                continue
            if number == 1 and row[0].strip().lower() == "image":
                continue
            try:
                if len(row) != 3:
                    raise ValueError("expected image,box_index,range_m")
                image = row[0].strip()
                if not image:
                    raise ValueError("image is empty")
                key = Path(image).stem if Path(image).suffix.lower() in IMAGE_SUFFIXES else image
                index, range_m = int(row[1]), float(row[2])
                if index < 0:
                    raise ValueError("box_index must be nonnegative")
                if not math.isfinite(range_m) or range_m <= 0:
                    raise ValueError("range_m must be a positive number")
                if (key, index) in ranges:
                    raise ValueError(f"duplicate range for {key} box {index}")
            except ValueError as error:
                raise ValueError(f"Invalid range on line {number}: {error}") from error
            ranges[key, index] = range_m
    return ranges


def load_truth(labels_dir, key, names, width, height, ranges):
    """Labeled boxes (with range_m where given) for one frame, or None when it has no label file."""
    path = Path(labels_dir) / f"{key}.txt"
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return None
    try:
        boxes = metrics.parse_yolo(text, names, width, height)
    except ValueError as error:
        raise ValueError(f"{path.name}: {error}") from error
    for (range_key, index), range_m in ranges.items():
        if range_key != key:
            continue
        if index >= len(boxes):
            raise ValueError(f"Range for {key} box {index} but {path.name} has {len(boxes)} boxes.")
        boxes[index]["range_m"] = range_m
    return boxes


def score(results, *, labels_dir=None, names=(), ranges=None):
    """metrics.summarize over replay results, plus a 'replay' block of counts.

    results: [(key, (left_width, left_height), observations, latency_s)].
    """
    ranges = ranges or {}
    frames, labeled, keys = [], set(), {key for key, *_ in results}
    missing = sorted({key for key, _ in ranges} - keys)
    if missing:
        raise ValueError(f"Ranges name frames that were not replayed: {', '.join(missing[:5])}.")
    detections = ranged = 0
    for key, (width, height), observations, latency in results:
        detections += len(observations)
        ranged += sum(item.range_m is not None for item in observations)
        truth = None if labels_dir is None else load_truth(labels_dir, key, names, width, height, ranges)
        if truth is None:
            frames.append({"latency_s": latency})
            continue
        labeled.add(key)
        frames.append({"predicted": [{"label": item.label, "bbox": tuple(item.bbox), "range_m": item.range_m}
                                     for item in observations],
                       "truth": truth, "latency_s": latency})
    unlabeled_ranges = sorted({key for key, _ in ranges} - labeled)
    if unlabeled_ranges:
        raise ValueError(f"Ranges name frames without a label file: {', '.join(unlabeled_ranges[:5])}.")
    summary = metrics.summarize(frames)
    summary["replay"] = {"images": len(results), "labeled_frames": len(labeled),
                         "detections": detections, "ranged_detections": ranged}
    return summary


def write_image(path, image):
    import cv2

    ok, encoded = cv2.imencode(Path(path).suffix, image)
    if not ok:
        raise ValueError(f"Could not encode {Path(path).name}.")
    Path(path).write_bytes(encoded.tobytes())


def annotate(image, observations):
    import cv2

    canvas = image.copy()
    for item in observations:
        x, y, w, h = item.bbox
        color = BOX_COLORS.get(item.label, (255, 255, 255))
        cv2.rectangle(canvas, (x, y), (x + w, y + h), color, 2)
        text = item.label if item.range_m is None else f"{item.label} {item.range_m:.1f}m {item.range_source}"
        cv2.putText(canvas, text, (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
    return canvas


class Analyzer:
    """Decode one item and run the live pipeline on it; returns (left image, observations, latency_s)."""

    def __init__(self, config, mounts, models, *, water_z_m=None):
        self.config, self.mounts, self.models, self.water_z_m = config, mounts, models, water_z_m

    def __call__(self, item):
        import cv2
        import numpy as np

        data = np.fromfile(str(item.path), np.uint8)
        started = time.perf_counter()
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"{item.path.name} did not decode as an image.")
        mount = self.mounts[item.camera]
        if item.layout == "side_by_side":
            left, _ = pipeline.split_stereo(image)
            model = self.models.model(item.camera, left.shape[1], left.shape[0])
            rectifier = self.models.stereo(item.camera, left.shape[1], left.shape[0])
            observations = pipeline.process_stereo(image, item.camera, model, mount, self.config,
                                                   rectifier=rectifier)
        else:
            left = image
            model = self.models.model(item.camera, image.shape[1], image.shape[0])
            observations = pipeline.process_mono(image, item.camera, model, mount, self.config,
                                                 water_z_m=self.water_z_m)
        return left, observations, time.perf_counter() - started


def replay(items, analyze, *, annotate_dir=None, export_dir=None, write=write_image):
    """Run analyze(item) on every item; returns results for score()."""
    results = []
    for item in items:
        left, observations, latency = analyze(item)
        if export_dir is not None:
            write(Path(export_dir) / f"{item.key}.png", left)
        if annotate_dir is not None:
            write(Path(annotate_dir) / f"{item.key}.jpg", annotate(left, observations))
        results.append((item.key, (left.shape[1], left.shape[0]), observations, latency))
    return results


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("input", type=Path, help="recording directory or folder of images")
    parser.add_argument("--stereo", action="store_true", help="folder images are ZED side-by-side frames")
    parser.add_argument("--camera", default="zed_front", help="mount id for folder images")
    parser.add_argument("--labels", type=Path, help="YOLO label folder (<key>.txt, left eye)")
    parser.add_argument("--names", type=Path, help="class names, one per line (default: color config order)")
    parser.add_argument("--ranges", type=Path,
                        help="CSV image,box_index,range_m: straight-line meters from the left lens to the buoy center")
    parser.add_argument("--annotate", type=Path, help="write images with boxes here")
    parser.add_argument("--export-left", type=Path, help="write left-eye images here for labeling")
    parser.add_argument("--output", type=Path, help="also save the summary JSON here")
    parser.add_argument("--colors", type=Path, default=DEFAULT_COLORS)
    parser.add_argument("--mounts", type=Path, default=DEFAULT_MOUNTS)
    parser.add_argument("--zed-calibration", type=_calibration, action="append", default=[], metavar="CAMERA=PATH")
    parser.add_argument("--zed-lens", choices=("2.1mm", "4mm"), default="2.1mm")
    parser.add_argument("--oak-hfov-deg", type=_positive, default=127.0)
    parser.add_argument("--deck-above-water-m", type=_positive)
    args = parser.parse_args(argv)
    if (args.names or args.ranges) and not args.labels:
        parser.error("--names and --ranges need --labels")
    if args.oak_hfov_deg >= 180:
        parser.error("--oak-hfov-deg must be below 180")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        config = detector.load_config(args.colors)
        mounts = load_mounts(args.mounts).mounts
        items = load_input(args.input, stereo=args.stereo, camera=args.camera)
        unknown = sorted({item.camera for item in items} - mounts.keys())
        if unknown:
            raise ValueError(f"No sensor mount for {', '.join(unknown)}.")
        names = load_names(args.names) if args.names else [color.name for color in config.classes]
        ranges = load_ranges(args.ranges) if args.ranges else {}
    except (OSError, ValueError) as error:
        print(f"replay: {error}", file=sys.stderr)
        return 2
    for directory in (args.annotate, args.export_left):
        if directory is not None:
            os.makedirs(directory, exist_ok=True)
    models = pipeline.ModelSource(zed_calibrations=dict(args.zed_calibration), zed_lens=args.zed_lens,
                                  oak_hfov_deg=args.oak_hfov_deg)
    water_z = None if args.deck_above_water_m is None else -args.deck_above_water_m
    results = replay(items, Analyzer(config, mounts, models, water_z_m=water_z),
                     annotate_dir=args.annotate, export_dir=args.export_left)
    try:
        summary = score(results, labels_dir=args.labels, names=names, ranges=ranges)
    except ValueError as error:
        print(f"replay: {error}", file=sys.stderr)
        return 2
    summary["replay"]["input"] = str(args.input)
    text = json.dumps(summary, indent=2, allow_nan=False)
    print(text)
    if args.output is not None:
        args.output.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
