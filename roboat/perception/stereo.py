"""Match detections between the two eyes of a ZED side-by-side frame.

The frames are not rectified, so rows only roughly agree. A row tolerance, a
plausible depth range, and similar blob size stand in for epipolar search.
"""

from roboat.perception.geometry import stereo_depth


def match(left, right, model, *, row_tolerance_px=None, min_depth_m=0.3, max_depth_m=40.0):
    """Return (left_index, right_index, disparity_px) pairs, sorted by left index.

    Pairs are chosen greedily, lowest cost first (row error relative to the
    tolerance plus size mismatch); each detection is used at most once.
    """
    if model.baseline_m is None:
        raise ValueError("Stereo matching needs a camera model with a baseline.")
    tolerance = max(6.0, 0.03 * model.height) if row_tolerance_px is None else row_tolerance_px
    candidates = []
    for i, a in enumerate(left):
        for j, b in enumerate(right):
            if a.label != b.label or a.area <= 0 or b.area <= 0:
                continue
            row_error = abs(a.v - b.v)
            area_ratio = min(a.area, b.area) / max(a.area, b.area)
            if row_error > tolerance or area_ratio < 0.5:
                continue
            disparity = a.u - b.u
            depth = stereo_depth(disparity, model)
            if depth is None or not min_depth_m <= depth <= max_depth_m:
                continue
            cost = row_error / max(tolerance, 1e-9) + (1.0 - area_ratio)
            candidates.append((cost, i, j, disparity))
    used_left, used_right, pairs = set(), set(), []
    for _, i, j, disparity in sorted(candidates):
        if i not in used_left and j not in used_right:
            used_left.add(i)
            used_right.add(j)
            pairs.append((i, j, disparity))
    return sorted(pairs)
