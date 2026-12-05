"""Stereo ranging of detections in a ZED side-by-side frame.

At buoy ranges the true disparity is only a few pixels (about 6 px at 10 m
for the ZED 2i 2.1 mm lens at HD), so the two eyes have to be put in one
rectified frame first: each eye's own principal point, lens distortion, and
the small rotation between the eyes each move a centroid by pixels.

StereoRectifier is the pinhole fallback: it maps each eye through its own
focal length and principal point only. With a factory calibration and OpenCV,
CalibratedStereoRectifier does the full rectification once
(cv2.stereoRectify) and then maps only the detection centroids
(cv2.undistortPoints with R and P), never a whole image. Both reconstruct the
3D point in the rectified left frame and rotate it back into the left optical
frame, ready for the mount transform.
"""

import math


RANGE_SOURCE_CALIBRATED = "stereo"
RANGE_SOURCE_UNCALIBRATED = "stereo_uncalibrated"
_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


class StereoRectifier:
    """Pinhole rectification from each eye's own intrinsics (no distortion, no eye rotation).

    left and right are CameraModels at the eye resolution; the baseline is the
    left model's. Ranges from it are marked "stereo_uncalibrated".
    """

    calibrated = False
    range_source = RANGE_SOURCE_UNCALIBRATED

    def __init__(self, left, right=None):
        right = left if right is None else right
        if left.baseline_m is None:
            raise ValueError("Stereo ranging needs a camera model with a baseline.")
        if (left.width, left.height) != (right.width, right.height):
            raise ValueError("Both eyes must have the same resolution.")
        self.width, self.height = left.width, left.height
        self.left, self.right = left, right
        self.focal_px, self.cx, self.cy = left.fx, left.cx, left.cy
        self.baseline_m = left.baseline_m
        self.left_from_rectified = _IDENTITY

    @property
    def row_tolerance_px(self):
        """Allowed row difference after rectification (unrectified rows only roughly agree)."""
        return max(6.0, 0.03 * self.height)

    def _pinhole(self, model, points):
        f = self.focal_px
        return [(self.cx + (u - model.cx) * f / model.fx, self.cy + (v - model.cy) * f / model.fy)
                for u, v in points]

    def rectify_left(self, points):
        return self._pinhole(self.left, points)

    def rectify_right(self, points):
        return self._pinhole(self.right, points)

    def ray(self, u, v):
        """Left optical-frame ray (z == 1) through left-eye pixel (u, v)."""
        return self.left.ray(u, v)

    def point(self, left_rectified, right_rectified):
        """Left optical-frame (x, y, z) of a rectified pair, or None for nonpositive disparity."""
        (u_left, v_left), (u_right, v_right) = left_rectified, right_rectified
        disparity = u_left - u_right
        if not math.isfinite(disparity) or disparity <= 0:
            return None
        f = self.focal_px
        z = f * self.baseline_m / disparity
        rectified = ((u_left - self.cx) * z / f, ((v_left + v_right) / 2 - self.cy) * z / f, z)
        return tuple(sum(a * b for a, b in zip(row, rectified)) for row in self.left_from_rectified)


class CalibratedStereoRectifier(StereoRectifier):
    """Full OpenCV rectification of detection centroids from a StereoCalibration."""

    calibrated = True
    range_source = RANGE_SOURCE_CALIBRATED

    def __init__(self, calibration):
        import cv2
        import numpy as np

        super().__init__(calibration.left, calibration.right)
        self._cv2, self._np = cv2, np
        size = (self.width, self.height)
        self._left_k, self._right_k = _matrix(np, calibration.left), _matrix(np, calibration.right)
        self._left_d = np.array(calibration.left_distortion, np.float64)
        self._right_d = np.array(calibration.right_distortion, np.float64)
        rotation, _ = cv2.Rodrigues(np.array(calibration.rotation_vector, np.float64))
        translation = np.array(calibration.translation_m, np.float64).reshape(3, 1)
        r1, r2, p1, p2, *_ = cv2.stereoRectify(
            self._left_k, self._left_d, self._right_k, self._right_d, size, rotation, translation,
            flags=cv2.CALIB_ZERO_DISPARITY, alpha=0, newImageSize=size)
        self._r1, self._r2, self._p1, self._p2 = r1, r2, p1, p2
        self.focal_px, self.cx, self.cy = float(p1[0, 0]), float(p1[0, 2]), float(p1[1, 2])
        # P2 = [f 0 cx -f*B; ...] for a right eye to the right of the left one.
        self.baseline_m = -float(p2[0, 3]) / float(p2[0, 0])
        if not self.baseline_m > 0:
            raise ValueError("The calibration does not put the right eye to the right of the left eye.")
        self.left_from_rectified = tuple(tuple(float(value) for value in row) for row in r1.T)

    @property
    def row_tolerance_px(self):
        """Rectified rows of one buoy agree to centroid noise, so the tolerance is tight."""
        return max(2.0, 0.005 * self.height)

    def _undistort(self, points, camera, distortion, rotation=None, projection=None):
        if not points:
            return []
        source = self._np.array(points, self._np.float64).reshape(-1, 1, 2)
        cv2 = self._cv2
        if hasattr(cv2, "undistortPointsIter"):
            criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-10)
            identity = self._np.eye(3)
            mapped = cv2.undistortPointsIter(source, camera, distortion,
                                             identity if rotation is None else rotation,
                                             identity if projection is None else projection, criteria)
        else:
            mapped = cv2.undistortPoints(source, camera, distortion, R=rotation, P=projection)
        return [(float(u), float(v)) for u, v in mapped.reshape(-1, 2)]

    def rectify_left(self, points):
        return self._undistort(points, self._left_k, self._left_d, self._r1, self._p1)

    def rectify_right(self, points):
        return self._undistort(points, self._right_k, self._right_d, self._r2, self._p2)

    def ray(self, u, v):
        (x, y), = self._undistort([(u, v)], self._left_k, self._left_d)
        return (x, y, 1.0)


def _matrix(np, model):
    return np.array([[model.fx, 0.0, model.cx], [0.0, model.fy, model.cy], [0.0, 0.0, 1.0]], np.float64)


def build_rectifier(calibration):
    """CalibratedStereoRectifier when OpenCV is available, else the per-eye pinhole fallback."""
    try:
        import cv2  # noqa: F401
        import numpy  # noqa: F401
    except ImportError:
        return StereoRectifier(calibration.left, calibration.right)
    return CalibratedStereoRectifier(calibration)


def match(left, right, rectifier, *, row_tolerance_px=None, min_depth_m=0.3, max_depth_m=40.0):
    """Return (left_index, right_index, point) triples, sorted by left index.

    point is the (x, y, z) of the pair in the left optical frame. rectifier is
    a StereoRectifier (a CameraModel is wrapped in the pinhole fallback). The
    row tolerance applies to rectified rows and defaults to the rectifier's.
    Pairs are chosen greedily, lowest cost first (row error relative to the
    tolerance plus size mismatch); each detection is used at most once.
    """
    if not isinstance(rectifier, StereoRectifier):
        rectifier = StereoRectifier(rectifier)
    tolerance = rectifier.row_tolerance_px if row_tolerance_px is None else row_tolerance_px
    left_points = rectifier.rectify_left([(item.u, item.v) for item in left])
    right_points = rectifier.rectify_right([(item.u, item.v) for item in right])
    candidates = []
    for i, a in enumerate(left):
        for j, b in enumerate(right):
            if a.label != b.label or a.area <= 0 or b.area <= 0:
                continue
            row_error = abs(left_points[i][1] - right_points[j][1])
            area_ratio = min(a.area, b.area) / max(a.area, b.area)
            if row_error > tolerance or area_ratio < 0.5:
                continue
            point = rectifier.point(left_points[i], right_points[j])
            if point is None or not min_depth_m <= point[2] <= max_depth_m:
                continue
            cost = row_error / max(tolerance, 1e-9) + (1.0 - area_ratio)
            candidates.append((cost, i, j, point))
    used_left, used_right, pairs = set(), set(), []
    for _, i, j, point in sorted(candidates, key=lambda item: item[:3]):
        if i not in used_left and j not in used_right:
            used_left.add(i)
            used_right.add(j)
            pairs.append((i, j, point))
    return sorted(pairs)
