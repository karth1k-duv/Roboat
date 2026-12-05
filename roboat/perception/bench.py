"""Time the live perception path on synthetic ZED frames: python -m roboat.perception.bench.

Builds side-by-side frames (VGA and HD720 eyes) with colored buoys on water,
then reports the median and 95th percentile milliseconds per frame for each
stage: writing and reading a raw shared frame, JPEG decode (what raw frames
skip), detection with the eyes in turn and at the same time, and the whole
raw path from frame file to observations. It also prints the detector
backend and the frames per second that the full path sustains on one camera.
It reads and writes only a temporary frame file and never touches hardware.
Numbers are for the machine it runs on; only a Jetson run counts for the
Jetson.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import platform
import statistics
import tempfile
import time

from roboat.core.mounts import REPO_DEFAULT, load_config as load_mounts
from roboat.perception import detector, frames, pipeline
from roboat.perception.live import DEFAULT_COLORS, decode_jpeg, wrap_bgr24


# ZED side-by-side eye sizes, as the ZED UVC modes deliver them.
RESOLUTIONS = {"vga": (672, 376), "hd720": (1280, 720)}
# (BGR, left-eye u and v as image fractions, disparity as a fraction of the eye width)
BUOYS = (((0, 0, 230), 0.30, 0.62, 0.030), ((0, 190, 0), 0.70, 0.60, 0.022), ((0, 230, 230), 0.50, 0.70, 0.045))
CAMERA = "zed_front"
# Without a ZED calibration file the bench uses the pinhole fallback, so its ranges are "stereo_uncalibrated".
STEREO_SOURCES = ("stereo", "stereo_uncalibrated")


def synthetic_sbs(eye_width, eye_height, *, seed=0):
    """A side-by-side BGR frame: sky, noisy water, and the BUOYS in both eyes at their disparities."""
    import cv2
    import numpy as np

    rng = np.random.default_rng(seed)
    eye = np.empty((eye_height, eye_width, 3), np.uint8)
    horizon = int(0.35 * eye_height)
    eye[:horizon] = (200, 180, 160)
    # Gray-blue water just under the blue class saturation, so its noise leaves specks but no buoys.
    water = rng.normal((95, 88, 65), 12, (eye_height - horizon, eye_width, 3))
    eye[horizon:] = np.clip(water, 0, 255).astype(np.uint8)
    left, right = eye.copy(), eye.copy()
    radius = max(4, round(eye_width / 60))
    for bgr, u, v, disparity in BUOYS:
        center = (round(u * eye_width), round(v * eye_height))
        cv2.circle(left, center, radius, bgr, -1)
        cv2.circle(right, (center[0] - round(disparity * eye_width), center[1]), radius, bgr, -1)
    return np.ascontiguousarray(np.hstack((left, right)))


def summarize(samples_s):
    samples = sorted(1000.0 * value for value in samples_s)
    p95 = samples[math.ceil(0.95 * len(samples)) - 1]
    return {"median_ms": round(statistics.median(samples), 3), "p95_ms": round(p95, 3)}


def measure(function, iterations, *, warmup=3):
    for _ in range(warmup):
        function()
    samples = []
    for _ in range(iterations):
        started = time.perf_counter()
        function()
        samples.append(time.perf_counter() - started)
    return summarize(samples)


def bench_resolution(name, iterations, directory, config, mount, models, executor):
    import cv2

    eye_width, eye_height = RESOLUTIONS[name]
    sbs = synthetic_sbs(eye_width, eye_height)
    height, width = sbs.shape[:2]
    model = models.model(CAMERA, eye_width, eye_height)
    rectifier = models.stereo(CAMERA, eye_width, eye_height)
    left, right = pipeline.split_stereo(sbs)
    header = {"camera": CAMERA, "sequence": 1, "capture_seconds": time.time(), "width": width, "height": height,
              "layout": "side_by_side", "encoding": "bgr24"}
    raw_path = Path(directory) / f"bench-{name}.rbf"
    jpeg_path = Path(directory) / f"bench-{name}-jpeg.rbf"
    jpeg_header = {**header, "encoding": "jpeg"}

    def encode_jpeg():
        ok, encoded = cv2.imencode(".jpg", sbs, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise RuntimeError("JPEG encode failed")
        return encoded

    def read_raw():
        _, payload = frames.read_frame(raw_path)
        return wrap_bgr24(payload, width, height)

    def read_jpeg():
        _, payload = frames.read_frame(jpeg_path)
        return decode_jpeg(payload)

    def observe(image):
        return pipeline.process_stereo(image, CAMERA, model, mount, config, rectifier=rectifier, executor=executor)

    jpeg = encode_jpeg()
    frames.write_frame(raw_path, header, sbs)
    frames.write_frame(jpeg_path, jpeg_header, jpeg)
    observations = observe(read_raw())
    stages = {
        # Exporter side (roboat-live): what each frame costs before perception sees it.
        "export_raw_write": measure(lambda: frames.write_frame(raw_path, header, sbs), iterations),
        "export_jpeg_encode_write": measure(lambda: frames.write_frame(jpeg_path, jpeg_header, encode_jpeg()),
                                            iterations),
        # Perception side: getting pixels out of the shared file.
        "read_raw_and_wrap": measure(read_raw, iterations),
        "read_jpeg_and_decode": measure(read_jpeg, iterations),
        "detect_one_eye": measure(lambda: detector.detect(left, config), iterations),
        "detect_eyes_sequential": measure(lambda: pipeline.detect_eyes(left, right, config), iterations),
        "detect_eyes_concurrent": measure(lambda: pipeline.detect_eyes(left, right, config, executor=executor),
                                          iterations),
        # Whole perception path for one frame, file to observations.
        "pipeline_raw": measure(lambda: observe(read_raw()), iterations),
        "pipeline_jpeg": measure(lambda: observe(read_jpeg()), iterations),
    }
    for path in (raw_path, jpeg_path):
        path.unlink(missing_ok=True)
    full = stages["pipeline_raw"]["median_ms"]
    return {
        "resolution": name, "frame": f"{width}x{height}", "raw_bytes": width * height * 3,
        "buoys_drawn": len(BUOYS), "observations": len(observations),
        "stereo_ranged": sum(item.range_source in STEREO_SOURCES for item in observations),
        "range_source": rectifier.range_source, "jpeg_bytes": len(jpeg),
        "stages": stages, "raw_pipeline_fps": round(1000.0 / full, 1) if full > 0 else None,
    }


def environment():
    import cv2
    import numpy as np

    return {"detector_backend": detector.backend(), "opencv": cv2.__version__, "numpy": np.__version__,
            "opencv_threads": cv2.getNumThreads(), "cpu_count": os.cpu_count(),
            "python": platform.python_version(), "machine": f"{platform.system()} {platform.machine()}"}


def default_directory():
    shm = Path("/dev/shm")  # tmpfs, like /run/roboat-frames on the Jetson
    return shm if shm.is_dir() and os.access(shm, os.W_OK) else Path(tempfile.gettempdir())


def run(resolutions, iterations, directory=None):
    config = detector.load_config(DEFAULT_COLORS)
    mount = load_mounts(REPO_DEFAULT).mounts[CAMERA]
    models = pipeline.ModelSource()
    directory = Path(directory) if directory is not None else default_directory()
    with ThreadPoolExecutor(max_workers=2, thread_name_prefix="bench-eye") as executor:
        results = [bench_resolution(name, iterations, directory, config, mount, models, executor)
                   for name in resolutions]
    return {"environment": environment(), "iterations": iterations, "frame_dir": str(directory),
            "results": results}


def format_report(report):
    lines = [" ".join(f"{key}={value}" for key, value in report["environment"].items()),
             f"iterations={report['iterations']} frame_dir={report['frame_dir']}"]
    for result in report["results"]:
        lines.append("")
        lines.append(f"{result['resolution']} side by side {result['frame']}: raw {result['raw_bytes']} B, "
                     f"JPEG q90 {result['jpeg_bytes']} B; {result['observations']} of {result['buoys_drawn']} "
                     f"buoys found, {result['stereo_ranged']} stereo-ranged ({result['range_source']})")
        lines.append(f"  {'stage':40} {'median ms':>10} {'p95 ms':>10}")
        for stage, numbers in result["stages"].items():
            lines.append(f"  {stage:40} {numbers['median_ms']:>10.3f} {numbers['p95_ms']:>10.3f}")
        lines.append(f"  raw path sustains {result['raw_pipeline_fps']} frames/s on one camera")
    return "\n".join(lines)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--resolution", choices=(*RESOLUTIONS, "all"), default="all")
    parser.add_argument("--iterations", type=int, default=50)
    parser.add_argument("--dir", type=Path, help="where to write the temporary frame file (default /dev/shm or temp)")
    parser.add_argument("--json", action="store_true", help="print the report as JSON")
    args = parser.parse_args(argv)
    if not 1 <= args.iterations <= 10000:
        parser.error("--iterations must be 1 to 10000")
    return args


def main(argv=None):
    args = parse_args(argv)
    resolutions = list(RESOLUTIONS) if args.resolution == "all" else [args.resolution]
    report = run(resolutions, args.iterations, args.dir)
    print(json.dumps(report, indent=2) if args.json else format_report(report))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
