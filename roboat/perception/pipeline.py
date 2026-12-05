"""Turn one camera frame into buoy observations relative to the boat.

Stereo (ZED side-by-side): detect in both eyes, rectify the centroids, match,
and range matched buoys by rectified disparity ("stereo" with a factory
calibration and OpenCV, "stereo_uncalibrated" with the pinhole fallback).
Unmatched left-eye buoys fall back to size ranging when the class height is
known, else stay unranged (bearing only). Mono: size ranging, then
water-plane ranging when the deck height is given, else unranged. Detection
and the calibrated rectifier need OpenCV; the rest is pure Python.
"""

from roboat.perception import detector, stereo
from roboat.perception.camera_model import (
    load_zed_conf, load_zed_stereo_conf, nominal_from_hfov, nominal_zed2i,
)
from roboat.perception.geometry import observe, size_depth, water_depth


def _heights(config):
    return {color.name: color.height_m for color in config.classes}


def _check_model(model, width, height):
    if (model.width, model.height) != (width, height):
        raise ValueError(f"Camera model is {model.width}x{model.height} but the image is {width}x{height}.")


def _size_observation(item, camera, model, mount, heights, ray=None):
    depth = size_depth(item.bbox[3], heights.get(item.label), model)
    if depth is None:
        return observe(item, camera, model, mount, ray=ray)
    return observe(item, camera, model, mount, depth_m=depth, range_source="size", ray=ray)


def range_stereo(left, right, camera, model, mount, config, *, rectifier=None):
    """Observations for left-eye detections, ranged by stereo where they match.

    rectifier defaults to the pinhole fallback for model (both eyes alike).
    """
    rectifier = stereo.StereoRectifier(model) if rectifier is None else rectifier
    heights = _heights(config)
    matched = {i: point for i, _, point in stereo.match(left, right, rectifier)}
    observations = []
    for index, item in enumerate(left):
        if index in matched:
            x, y, z = matched[index]
            observations.append(observe(item, camera, model, mount, depth_m=z, ray=(x / z, y / z, 1.0),
                                        range_source=rectifier.range_source))
        else:
            ray = rectifier.ray(item.u, item.v) if rectifier.calibrated else None
            observations.append(_size_observation(item, camera, model, mount, heights, ray))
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


def process_stereo(sbs_bgr, camera, model, mount, config, *, rectifier=None, executor=None):
    """Observations from a ZED side-by-side frame; model is the one-eye (left) model.

    rectifier: a stereo.StereoRectifier for this eye size (ModelSource.stereo);
    without one, the pinhole fallback for model. executor (a
    concurrent.futures.Executor) detects the two eyes concurrently.
    """
    left, right = split_stereo(sbs_bgr)
    _check_model(model, left.shape[1], left.shape[0])
    if rectifier is not None and (rectifier.width, rectifier.height) != (left.shape[1], left.shape[0]):
        raise ValueError(f"Stereo rectifier is {rectifier.width}x{rectifier.height} "
                         f"but the eye is {left.shape[1]}x{left.shape[0]}.")
    left_detections, right_detections = detect_eyes(left, right, config, executor=executor)
    return range_stereo(left_detections, right_detections, camera, model, mount, config, rectifier=rectifier)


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
        self._stereo = {}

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

    def stereo(self, camera, eye_width, eye_height):
        """Cached StereoRectifier for a ZED at this eye size.

        Calibrated (full rectification) with a calibration file and OpenCV;
        otherwise the per-eye pinhole fallback, whose ranges are marked
        "stereo_uncalibrated".
        """
        key = (camera, eye_width, eye_height)
        if key not in self._stereo:
            if not camera.startswith("zed"):
                raise ValueError(f"{camera} is not a stereo camera.")
            path = self.zed_calibrations.get(camera)
            if path is None:
                rectifier = stereo.StereoRectifier(self.model(camera, eye_width, eye_height))
            else:
                rectifier = stereo.build_rectifier(load_zed_stereo_conf(path, eye_width, eye_height))
            self._stereo[key] = rectifier
        return self._stereo[key]
