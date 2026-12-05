import unittest

from roboat.perception.metrics import iou, match_boxes, parse_yolo, summarize


class IouTest(unittest.TestCase):
    def test_iou(self):
        self.assertEqual(iou((0, 0, 10, 10), (0, 0, 10, 10)), 1.0)
        self.assertEqual(iou((0, 0, 10, 10), (20, 20, 5, 5)), 0.0)
        self.assertAlmostEqual(iou((0, 0, 10, 10), (5, 0, 10, 10)), 50 / 150)
        self.assertEqual(iou((0, 0, 0, 0), (0, 0, 0, 0)), 0.0)


class ParseYoloTest(unittest.TestCase):
    def test_parses_normalized_boxes(self):
        boxes = parse_yolo("0 0.5 0.5 0.1 0.2\n\n1 0.25 0.75 0.05 0.1\n", ["red", "green"], 640, 360)
        self.assertEqual(boxes, [{"label": "red", "bbox": (288, 144, 64, 72)},
                                 {"label": "green", "bbox": (144, 252, 32, 36)}])

    def test_rejects_bad_lines(self):
        for line in ("0 0.5 0.5 0.1", "2 0.5 0.5 0.1 0.1", "x 0.5 0.5 0.1 0.1", "0 1.5 0.5 0.1 0.1",
                     "0 0.5 0.5 0 0.1", "0 0.5 0.5 0.1 nan", "-1 0.5 0.5 0.1 0.1"):
            with self.subTest(line), self.assertRaises(ValueError):
                parse_yolo(line, ["red", "green"], 640, 360)


class MatchBoxesTest(unittest.TestCase):
    def test_greedy_label_agnostic_matching(self):
        predicted = [{"label": "red", "bbox": (0, 0, 10, 10)}, {"label": "green", "bbox": (100, 100, 10, 10)},
                     {"label": "red", "bbox": (1, 0, 10, 10)}]
        truth = [{"label": "red", "bbox": (0, 0, 10, 10)}, {"label": "red", "bbox": (101, 100, 10, 10)},
                 {"label": "blue", "bbox": (300, 300, 10, 10)}]
        pairs, extra, missed = match_boxes(predicted, truth)
        self.assertEqual(pairs, [(0, 0), (1, 1)])
        self.assertEqual((extra, missed), ([2], [2]))


class SummarizeTest(unittest.TestCase):
    def test_hand_built_frames(self):
        frames = [
            {"predicted": [{"label": "red", "bbox": (0, 0, 10, 10), "range_m": 5.5, "depth_m": 5.0},
                           {"label": "green", "bbox": (50, 50, 10, 10), "range_m": 9.0}],
             "truth": [{"label": "red", "bbox": (0, 0, 10, 10), "range_m": 5.0},
                       {"label": "red", "bbox": (50, 50, 10, 10), "range_m": 10.0}],
             "latency_s": 0.05},
            {"predicted": [{"label": "green", "bbox": (200, 200, 10, 10)}],
             "truth": [{"label": "green", "bbox": (0, 0, 10, 10), "range_m": 3.0}],
             "latency_s": 0.15},
        ]
        result = summarize(frames)
        self.assertEqual(result["frames"], 2)
        self.assertAlmostEqual(result["detection"]["precision"], 2 / 3)
        self.assertAlmostEqual(result["detection"]["recall"], 2 / 3)
        self.assertEqual(result["per_class"]["red"], {"precision": 1.0, "recall": 0.5, "truth": 2, "predicted": 1})
        self.assertEqual(result["per_class"]["green"], {"precision": 0.0, "recall": 0.0, "truth": 1, "predicted": 2})
        self.assertEqual(result["color_accuracy"], 0.5)
        self.assertEqual(result["range"]["count"], 2)
        self.assertAlmostEqual(result["range"]["mean_abs_rel_error"], 0.1)
        self.assertAlmostEqual(result["range"]["p95_abs_rel_error"], 0.1)
        self.assertAlmostEqual(result["latency_s"]["mean"], 0.1)
        self.assertEqual(result["latency_s"]["p95"], 0.15)
        self.assertEqual(result["acceptance"], {"color_accuracy_ge_0.98": False, "range_error_le_0.10": True,
                                                "latency_le_0.10_s": False})

    def test_no_data_gives_none(self):
        result = summarize([])
        self.assertEqual(result["frames"], 0)
        self.assertEqual(result["detection"], {"precision": None, "recall": None})
        self.assertIsNone(result["color_accuracy"])
        self.assertEqual(result["range"], {"count": 0, "mean_abs_rel_error": None, "p95_abs_rel_error": None})
        self.assertEqual(set(result["acceptance"].values()), {None})


if __name__ == "__main__":
    unittest.main()
