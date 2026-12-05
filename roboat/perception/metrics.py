"""Score detections against labeled frames: detection, color, range, latency.

Boxes are (x, y, w, h) in pixels. Matching ignores labels so that a buoy found
with the wrong color counts as a color error, not as a miss plus a false alarm.
Acceptance checks use the 95th percentile for range error and latency.
Range compares like with like: the predicted range_m (straight-line distance
from the camera's optical center along the pixel ray) against the labeled
range_m (the same distance, measured), never the optical depth z.
"""

import math


def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    overlap_w = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    overlap_h = max(0, min(ay + ah, by + bh) - max(ay, by))
    overlap = overlap_w * overlap_h
    union = aw * ah + bw * bh - overlap
    return overlap / union if union > 0 else 0.0


def parse_yolo(text, names, width, height):
    """Parse YOLO 'class cx cy w h' lines (normalized) into labeled pixel boxes."""
    boxes = []
    for number, line in enumerate(text.splitlines(), 1):
        fields = line.split()
        if not fields:
            continue
        try:
            if len(fields) != 5:
                raise ValueError("expected 5 fields")
            index = int(fields[0])
            cx, cy, w, h = (float(field) for field in fields[1:])
            if not 0 <= index < len(names):
                raise ValueError(f"class {index} is not in the names list")
            if not all(math.isfinite(value) and 0 <= value <= 1 for value in (cx, cy, w, h)) or w <= 0 or h <= 0:
                raise ValueError("coordinates must be between 0 and 1 with a positive size")
        except ValueError as error:
            raise ValueError(f"Invalid YOLO label on line {number}: {error}") from error
        boxes.append({"label": names[index], "bbox": (
            round((cx - w / 2) * width), round((cy - h / 2) * height), round(w * width), round(h * height))})
    return boxes


def match_boxes(predicted, truth, *, iou_min=0.5):
    """Greedy best-IoU matching of box lists → (pairs, unmatched predicted, unmatched truth)."""
    candidates = sorted(
        ((score, i, j) for i, p in enumerate(predicted) for j, t in enumerate(truth)
         if (score := iou(p["bbox"], t["bbox"])) >= iou_min),
        key=lambda item: (-item[0], item[1], item[2]))
    used_predicted, used_truth, pairs = set(), set(), []
    for _, i, j in candidates:
        if i not in used_predicted and j not in used_truth:
            used_predicted.add(i)
            used_truth.add(j)
            pairs.append((i, j))
    return (sorted(pairs),
            [i for i in range(len(predicted)) if i not in used_predicted],
            [j for j in range(len(truth)) if j not in used_truth])


def _ratio(numerator, denominator):
    return numerator / denominator if denominator else None


def _p95(values):
    ordered = sorted(values)
    return ordered[math.ceil(0.95 * len(ordered)) - 1] if ordered else None


def _mean(values):
    return sum(values) / len(values) if values else None


def _at_most(value, limit):
    return None if value is None else value <= limit


def summarize(frames):
    predicted_total = truth_total = matched = color_correct = 0
    classes = {}
    range_errors, latencies = [], []

    def tally(label):
        return classes.setdefault(label, {"tp": 0, "truth": 0, "predicted": 0})

    for frame in frames:
        predicted, truth = frame.get("predicted", []), frame.get("truth", [])
        predicted_total += len(predicted)
        truth_total += len(truth)
        for item in predicted:
            tally(item["label"])["predicted"] += 1
        for item in truth:
            tally(item["label"])["truth"] += 1
        pairs, _, _ = match_boxes(predicted, truth)
        matched += len(pairs)
        for i, j in pairs:
            guess, actual = predicted[i], truth[j]
            if guess["label"] == actual["label"]:
                color_correct += 1
                tally(actual["label"])["tp"] += 1
            predicted_range, true_range = guess.get("range_m"), actual.get("range_m")
            if predicted_range is not None and true_range:
                range_errors.append(abs(predicted_range - true_range) / true_range)
        if frame.get("latency_s") is not None:
            latencies.append(frame["latency_s"])

    color_accuracy = _ratio(color_correct, matched)
    range_p95, latency_p95 = _p95(range_errors), _p95(latencies)
    return {
        "frames": len(frames),
        "detection": {"precision": _ratio(matched, predicted_total), "recall": _ratio(matched, truth_total)},
        "per_class": {
            label: {"precision": _ratio(counts["tp"], counts["predicted"]),
                    "recall": _ratio(counts["tp"], counts["truth"]),
                    "truth": counts["truth"], "predicted": counts["predicted"]}
            for label, counts in sorted(classes.items())
        },
        "color_accuracy": color_accuracy,
        "range": {"count": len(range_errors), "mean_abs_rel_error": _mean(range_errors),
                  "p95_abs_rel_error": range_p95},
        "latency_s": {"mean": _mean(latencies), "p95": latency_p95},
        "acceptance": {
            "color_accuracy_ge_0.98": None if color_accuracy is None else color_accuracy >= 0.98,
            "range_error_le_0.10": _at_most(range_p95, 0.10),
            "latency_le_0.10_s": _at_most(latency_p95, 0.10),
        },
    }
