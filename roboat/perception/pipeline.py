"""Turn one camera frame into buoy observations relative to the boat.

Stereo (ZED side-by-side): detect in both eyes, match, and range matched
buoys by disparity. Unmatched left-eye buoys fall back to size ranging when
the class height is known, else stay unranged (bearing only). Mono: size
ranging, then water-plane ranging when the deck height is given, else
unranged. The ranging steps are pure Python; only detection needs OpenCV.
"""

from roboat.perception import detector, stereo
from roboat.perception.camera_model import load_zed_conf, nominal_from_hfov, nominal_zed2i
from roboat.perception.geometry import observe, size_depth, stereo_depth, water_depth


def _heights(config):
    return {color.name: color.height_m for color in config.classes}


def _check_model(model, width, height):
    if (model.width, model.height) != (width, height):
        raise ValueError(f"Camera model is {model.width}x{model.height} but the image is {width}x{height}.")


def _size_observation(item, camera, model, mount, heights):
    depth = size_depth(item.bbox[3], heights.get(item.label), model)
    if depth is None:
        return observe(item, camera, model, mount)
    return observe(item, camera, model, mount, depth_m=depth, range_source="size")


def range_stereo(left, right, camera, model, mount, config):
    """Observations for left-eye detections, ranged by stereo where they match."""
    heights = _heights(config)
    matched = {i: disparity for i, _, disparity in stereo.match(left, right, model)}
    observations = []
    for index, item in enumerate(left):
        depth = stereo_depth(matched[index], model) if index in matched else None
        if depth is None:
            observations.append(_size_observation(item, camera, model, mount, heights))
        else:
            observations.append(observe(item, camera, model, mount, depth_m=depth, range_source="stereo"))
    return observations


def range_mono(detections, camera, model, mount, config, *, water_z_m=None):
    """Observations ranged by known size, else the water plane, else unranged."""
    heights = _heights(config)
    observations = []
    for item in detections:
        observation = _size_observation(item, camera, model, mount, heights)
        if observation.depth_m is None and water_z_m is not None:
            depth = water_depth(item.u, item.v, model, mount, water_z_m)
            if depth is not None:
                observation = observe(item, camera, model, mount, depth_m=depth, range_source="water")
        observations.append(observation)
    return observations


def split_stereo(sbs):
    """Left and right eye views of a side-by-side frame."""
    width = sbs.shape[1]
    if width < 2 or width % 2:
        raise ValueError("A side-by-side frame needs an even width.")
    half = width // 2
    return sbs[:, :half], sbs[:, half:]


def detect_eyes(left, right, config, *, executor=None):
    """Detections in both eyes; with an executor the right eye runs on it while this thread does the left.

    OpenCV releases the GIL, so the two eyes really run at once. The results
    are the same either way.
    """
    if executor is None:
        return detector.detect(left, config), detector.detect(right, config)
    right_future = executor.submit(detector.detect, right, config)
    left_detections = detector.detect(left, config)
    return left_detections, right_future.result()


def process_stereo(sbs_bgr, camera, model, mount, config, *, executor=None):
    """Observations from a ZED side-by-side frame; model is the one-eye model.

    executor (a concurrent.futures.Executor) detects the two eyes concurrently.
    """
    left, right = split_stereo(sbs_bgr)
    _check_model(model, left.shape[1], left.shape[0])
    left_detections, right_detections = detect_eyes(left, right, config, executor=executor)
    return range_stereo(left_detections, right_detections, camera, model, mount, config)


def process_mono(bgr, camera, model, mount, config, *, water_z_m=None):
    _check_model(model, bgr.shape[1], bgr.shape[0])
    return range_mono(detector.detect(bgr, config), camera, model, mount, config, water_z_m=water_z_m)


class ModelSource:
    """Camera models per camera and eye resolution, from calibration or nominal lens data."""

    def __init__(self, *, zed_calibrations=None, zed_lens="2.1mm", oak_hfov_deg=127.0):
        self.zed_calibrations = dict(zed_calibrations or {})
        self.zed_lens = zed_lens
        self.oak_hfov_deg = oak_hfov_deg
        self._cache = {}

    def model(self, camera, width, height):
        key = (camera, width, height)
        if key not in self._cache:
            if camera.startswith("zed"):
                path = self.zed_calibrations.get(camera)
                model = (load_zed_conf(path, width, height) if path is not None
                         else nominal_zed2i(width, height, self.zed_lens))
            else:
                model = nominal_from_hfov(width, height, self.oak_hfov_deg)
            self._cache[key] = model
        return self._cache[key]
