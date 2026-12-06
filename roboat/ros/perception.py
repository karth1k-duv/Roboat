"""Config, image decoding, and snapshot freshness for the ROS perception edge."""

from dataclasses import dataclass, replace
import json
import os
from pathlib import Path
import re

from roboat.core.mounts import load_config as load_mounts
from roboat.perception import detector, pipeline
from roboat.perception.boat_map import fuse
from roboat.perception.types import Observation


NANOSECONDS = 1_000_000_000
TOPIC = re.compile(r"/[A-Za-z_][A-Za-z_0-9]*(?:/[A-Za-z_][A-Za-z_0-9]*)*")
CAMERA = re.compile(r"[a-z][a-z_0-9]{0,31}")
COLOR_ENCODINGS = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4}


@dataclass(frozen=True)
class CameraInput:
    name: str
    topic: str
    layout: str
    calibration: Path | None


@dataclass(frozen=True)
class PerceptionConfig:
    max_age_s: float
    heartbeat_hz: float
    error_log_interval_s: float
    merge_m: float
    zed_lens: str
    oak_hfov_deg: float
    deck_above_water_m: float | None
    cameras: tuple[CameraInput, ...]


def _bounded(value, name, minimum, maximum):
    if type(value) not in (int, float) or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be between {minimum} and {maximum}.")
    return float(value)


def load_perception_config(path: Path, *, use_sim: bool) -> PerceptionConfig:
    data = json.loads(path.read_text(encoding="utf-8"))
    keys = {"version", "max_age_s", "heartbeat_hz", "error_log_interval_s", "merge_m",
            "zed_lens", "oak_hfov_deg", "deck_above_water_m", "cameras"}
    if (not isinstance(data, dict) or set(data) != keys
            or type(data["version"]) is not int or data["version"] != 1):
        raise ValueError("Expected a ROS perception config with version 1 and its required fields.")
    if data["zed_lens"] not in ("2.1mm", "4mm"):
        raise ValueError("zed_lens must be 2.1mm or 4mm.")
    if not isinstance(data["cameras"], dict) or not 1 <= len(data["cameras"]) <= 32:
        raise ValueError("cameras must contain 1 to 32 mounted cameras.")
    cameras = []
    for name, item in data["cameras"].items():
        if (not CAMERA.fullmatch(name) or not isinstance(item, dict)
                or set(item) != {"sim_topic", "real_topic", "layout", "zed_calibration"}):
            raise ValueError(f"Invalid ROS camera configuration for {name}.")
        for field in ("sim_topic", "real_topic"):
            if not isinstance(item[field], str) or TOPIC.fullmatch(item[field]) is None:
                raise ValueError(f"{name}.{field} must be an absolute ROS topic.")
        layout, calibration = item["layout"], item["zed_calibration"]
        if layout not in ("mono", "side_by_side") or (layout == "side_by_side" and not name.startswith("zed")):
            raise ValueError(f"{name} must use mono layout or ZED side_by_side layout.")
        if calibration is not None:
            if not name.startswith("zed") or not isinstance(calibration, str) or not calibration.strip():
                raise ValueError(f"{name}.zed_calibration must be a nonempty ZED calibration path or null.")
            calibration = path.parent / calibration
        cameras.append(CameraInput(name, item["sim_topic" if use_sim else "real_topic"], layout, calibration))
    for mode in ("sim_topic", "real_topic"):
        if len({item[mode] for item in data["cameras"].values()}) != len(cameras):
            raise ValueError(f"{mode} must be unique per camera.")
    deck = data["deck_above_water_m"]
    return PerceptionConfig(
        _bounded(data["max_age_s"], "max_age_s", 0.01, 2),
        _bounded(data["heartbeat_hz"], "heartbeat_hz", 0.1, 60),
        _bounded(data["error_log_interval_s"], "error_log_interval_s", 0.01, 3600),
        _bounded(data["merge_m"], "merge_m", 0, 10),
        data["zed_lens"],
        _bounded(data["oak_hfov_deg"], "oak_hfov_deg", 0.1, 179.9),
        None if deck is None else _bounded(deck, "deck_above_water_m", 0.001, 10),
        tuple(cameras),
    )


def settings_watcher(defaults: Path, state: Path):
    if not (defaults / "tuning/perception.schema.json").is_file():
        return None
    from roboat.core.tuning import FILENAME, TuningStore, TuningWatcher

    path = Path(os.environ.get("ROBOAT_TUNING") or state / FILENAME)
    return TuningWatcher(TuningStore(path, config_dir=defaults), "perception")


class SharedSettings:
    """Reload validated mounts and colors together when a shared file changes."""

    def __init__(self, defaults: Path, state: Path, config: PerceptionConfig):
        self.defaults = defaults
        self.state = state
        self.base_config = config
        self.watcher = settings_watcher(defaults, state)
        self.signature = None

    def _file(self, name):
        path = self.state / name
        try:
            stat = path.stat()
        except FileNotFoundError:
            path = self.defaults / name
            stat = path.stat()
        return path, stat.st_ino, stat.st_mtime_ns, stat.st_size

    def reload(self) -> bool:
        mounts = self._file("sensor-mounts.json")
        colors = self.watcher.poll() if self.watcher is not None else self._file("buoy-colors.json")
        signature = colors, mounts
        if signature == self.signature:
            return False
        config = self.base_config
        if self.watcher is None:
            new_colors = detector.load_config(colors[0])
        else:
            # The Settings schema validates runtime values and uses JSON pointers
            # to reconstruct the same detector document consumed by the file path.
            document = self.watcher.configuration(colors)
            runtime = document.pop("runtime")
            new_colors = detector.parse_config(document)
            config = replace(
                config, max_age_s=runtime["max_age_s"], heartbeat_hz=runtime["rate_hz"],
                merge_m=runtime["merge_m"], zed_lens=runtime["zed_lens"],
                oak_hfov_deg=runtime["oak_hfov_deg"], deck_above_water_m=runtime["deck_above_water_m"],
            )
        new_mounts = load_mounts(mounts[0]).mounts
        missing = {camera.name for camera in config.cameras} - new_mounts.keys()
        if missing:
            raise ValueError(f"No sensor mounts for {', '.join(sorted(missing))}.")
        self.colors, self.mounts, self.config, self.signature = new_colors, new_mounts, config, signature
        return True


def color_image(width, height, encoding, step, data):
    """Wrap padded ROS image rows and convert supported color layouts to BGR."""
    channels = COLOR_ENCODINGS.get(encoding)
    if channels is None:
        raise ValueError(f"Unsupported color image encoding {encoding!r}.")
    row_bytes = width * channels
    if min(width, height) <= 0 or step < row_bytes or len(data) != step * height:
        raise ValueError("Invalid image dimensions, stride, or byte count.")
    import numpy as np

    rows = np.frombuffer(data, dtype=np.uint8).reshape(height, step)
    pixels = rows[:, :row_bytes].reshape(height, width, channels)
    bgr = pixels[:, :, :3]
    if encoding.startswith("rgb"):
        bgr = bgr[:, :, ::-1]
    return np.ascontiguousarray(bgr)


class RosFrameProcessor:
    def __init__(self, config: PerceptionConfig, settings: SharedSettings):
        self.settings = settings
        self.models = pipeline.ModelSource(
            zed_calibrations={cam.name: cam.calibration for cam in config.cameras if cam.calibration},
            zed_lens=config.zed_lens, oak_hfov_deg=config.oak_hfov_deg,
        )
        self.water_z_m = None if config.deck_above_water_m is None else -config.deck_above_water_m

    def process(self, camera: CameraInput, bgr):
        height, width = bgr.shape[:2]
        mount, colors = self.settings.mounts[camera.name], self.settings.colors
        if camera.layout == "side_by_side":
            left, _ = pipeline.split_stereo(bgr)
            eye_width = left.shape[1]
            model = self.models.model(camera.name, eye_width, height)
            rectifier = self.models.stereo(camera.name, eye_width, height)
            return pipeline.process_stereo(bgr, camera.name, model, mount, colors, rectifier=rectifier)
        model = self.models.model(camera.name, width, height)
        return pipeline.process_mono(bgr, camera.name, model, mount, colors, water_z_m=self.water_z_m)


@dataclass(frozen=True)
class CameraSnapshot:
    capture_ns: int
    receipt_ns: int
    observations: tuple[Observation, ...]


class MapCache:
    """One fresh frame per camera, with ROS-time and steady-time expiry."""

    def __init__(self, config: PerceptionConfig):
        self.frames: dict[str, CameraSnapshot] = {}
        self.last_capture: dict[str, int] = {}
        self.last_clock_ns = 0
        self.reconfigure(config)

    def reconfigure(self, config: PerceptionConfig):
        self.max_age_ns = round(config.max_age_s * NANOSECONDS)
        self.merge_m = config.merge_m
        self.frames.clear()

    def advance(self, now_ns: int, steady_ns: int) -> bool:
        previous = set(self.frames)
        if now_ns < self.last_clock_ns:
            self.frames.clear()
            self.last_capture.clear()
        self.last_clock_ns = now_ns
        self.frames = {camera: frame for camera, frame in self.frames.items()
                       if now_ns - frame.capture_ns <= self.max_age_ns
                       and steady_ns - frame.receipt_ns <= self.max_age_ns}
        return previous != self.frames.keys()

    def accepts(self, camera: str, capture_ns: int, now_ns: int) -> bool:
        return (0 < capture_ns <= now_ns and now_ns - capture_ns <= self.max_age_ns
                and capture_ns > self.last_capture.get(camera, 0))

    def put(self, camera: str, frame: CameraSnapshot):
        self.frames[camera] = frame
        self.last_capture[camera] = frame.capture_ns

    def snapshot(self, now_ns: int) -> tuple[int, bool, list[dict]]:
        if not self.frames:
            return now_ns, False, []
        stamp = min(frame.capture_ns for frame in self.frames.values())
        objects = fuse((item for frame in self.frames.values() for item in frame.observations),
                       merge_m=self.merge_m)
        return stamp, True, objects
