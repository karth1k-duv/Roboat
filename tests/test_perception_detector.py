from collections import Counter
import copy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

from roboat.perception import detector

try:
    import cv2
    import numpy as np
    HAVE_CV = True
except ImportError:
    HAVE_CV = False


ROOT = Path(__file__).resolve().parents[1]
COLORS = ROOT / "config" / "buoy-colors.json"
# Saturated BGR colors inside each class's starting HSV range.
DISC_BGR = {"red": (0, 0, 230), "orange": (0, 140, 255), "yellow": (0, 230, 230),
            "green": (0, 190, 0), "blue": (220, 60, 0), "purple": (200, 0, 160)}


def base_config():
    return json.loads(COLORS.read_text(encoding="utf-8"))


class ConfigTest(unittest.TestCase):
    def test_repository_config_loads(self):
        config = detector.load_config(COLORS)
        self.assertEqual(config.version, 1)
        self.assertEqual([item.name for item in config.classes],
                         ["red", "orange", "yellow", "green", "blue", "purple"])
        red = config.classes[0]
        self.assertEqual(red.kind, "buoy")
        self.assertEqual(red.hsv_ranges, (((0, 100, 70), (8, 255, 255)), ((170, 100, 70), (179, 255, 255))))
        self.assertIsNone(red.height_m)
        self.assertEqual(config.aspect_range, (0.4, 3.0))
        self.assertEqual((config.min_area_px, config.morph_kernel_px, config.max_per_class), (40, 3, 6))

    def assert_invalid(self, change, message):
        data = base_config()
        change(data)
        with self.assertRaisesRegex(ValueError, message):
            detector.parse_config(data)

    def test_rejects_bad_top_level_values(self):
        cases = [
            (lambda d: d.update(extra=1), "Unknown keys: extra"),
            (lambda d: d.update(version=0), "version"),
            (lambda d: d.update(version=True), "version"),
            (lambda d: d.update(min_area_px=2.5), "min_area_px"),
            (lambda d: d.update(min_fill=0), "min_fill"),
            (lambda d: d.update(min_fill=None), "min_fill"),
            (lambda d: d.update(max_area_fraction=1.5), "max_area_fraction"),
            (lambda d: d.update(ignore_above_fraction=1.0), "ignore_above_fraction"),
            (lambda d: d.update(aspect_range=[3.0, 0.4]), "aspect_range"),
            (lambda d: d.update(aspect_range=[0, 1]), "aspect_range"),
            (lambda d: d.update(morph_kernel_px=-1), "morph_kernel_px"),
            (lambda d: d.update(max_per_class=0), "max_per_class"),
            (lambda d: d.update(note=5), "note"),
            (lambda d: d.update(classes=[]), "classes"),
        ]
        for change, message in cases:
            with self.subTest(message=message):
                self.assert_invalid(change, message)

    def test_rejects_bad_classes(self):
        def set_class(**values):
            return lambda d: d["classes"][0].update(values)

        cases = [
            (set_class(name="Red"), "name"),
            (set_class(kind="rock"), "kind must be one of"),
            (set_class(hsv=[]), "hsv must be a nonempty"),
            (set_class(hsv=[[[180, 0, 0], [180, 255, 255]]]), "H must be an integer from 0 to 179"),
            (set_class(hsv=[[[0, 0, 0], [8, 256, 255]]]), "S must be an integer from 0 to 255"),
            (set_class(hsv=[[[10, 0, 0], [5, 255, 255]]]), "low must not exceed high"),
            (set_class(hsv=[[[0, 0], [5, 255, 255]]]), "three integers"),
            (set_class(height_m=0), "height_m"),
            (set_class(height_m="1"), "height_m"),
            (set_class(color="red"), "unknown keys: color"),
            (lambda d: d["classes"][0].pop("height_m"), "needs height_m"),
            (lambda d: d["classes"].append(copy.deepcopy(d["classes"][0])), "Duplicate class names: red"),
            (lambda d: d["classes"].append("blue"), r"classes\[6\] must be an object"),
        ]
        for change, message in cases:
            with self.subTest(message=message):
                self.assert_invalid(change, message)

    def test_known_height_is_kept(self):
        data = base_config()
        data["classes"][3]["height_m"] = 0.9
        self.assertEqual(detector.parse_config(data).classes[3].height_m, 0.9)

    def test_load_config_names_the_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            broken = Path(tmp) / "colors.json"
            broken.write_text("{not json", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "colors.json is not valid JSON"):
                detector.load_config(broken)
            data = base_config()
            data["min_fill"] = 2
            broken.write_text(json.dumps(data), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "colors.json: min_fill"):
                detector.load_config(broken)
            broken.write_text("[]", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "must be a JSON object"):
                detector.load_config(broken)


class BlobFilterTest(unittest.TestCase):
    def setUp(self):
        self.config = detector.load_config(COLORS)

    def test_accepts_a_round_blob(self):
        fill = detector.accept_blob(20, 20, 314, self.config, 640 * 360)
        self.assertAlmostEqual(fill, 314 / 400)
        self.assertAlmostEqual(detector.blob_score(314, fill, 40), fill)

    def test_small_blobs_score_lower(self):
        self.assertAlmostEqual(detector.blob_score(80, 0.8, 40), 0.4)

    def test_rejects_by_shape_and_size(self):
        image_area = 640 * 360
        self.assertIsNone(detector.accept_blob(6, 6, 30, self.config, image_area))      # too small
        self.assertIsNone(detector.accept_blob(40, 40, 400, self.config, image_area))   # too sparse
        self.assertIsNone(detector.accept_blob(100, 10, 900, self.config, image_area))  # too wide
        self.assertIsNone(detector.accept_blob(10, 40, 380, self.config, image_area))   # too tall
        self.assertIsNone(detector.accept_blob(400, 300, 100000, self.config, image_area))  # too large
        self.assertIsNone(detector.accept_blob(0, 10, 50, self.config, image_area))


def gray_image(width=640, height=360):
    return np.full((height, width, 3), 128, np.uint8)


def water_image(width=640, height=360, seed=7):
    """Sky band over teal water: a vertical gradient with a little sensor noise."""
    rows = np.linspace(0.0, 1.0, height)[:, None]
    image = np.empty((height, width, 3), np.float64)
    image[..., 0] = 100 + 40 * rows          # B
    image[..., 1] = 100 + 40 * rows          # G == B keeps the hue at 90 (cyan)
    image[..., 2] = 45 + 15 * rows           # R
    sky = int(0.3 * height)
    image[:sky] = (200, 190, 180)            # pale, unsaturated sky
    noise = np.random.default_rng(seed).integers(-2, 3, size=image.shape)
    return np.clip(image + noise, 0, 255).astype(np.uint8)


@unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
class DetectPixelTest(unittest.TestCase):
    def setUp(self):
        self.config = detector.load_config(COLORS)

    def test_finds_each_colored_disc(self):
        image = gray_image()
        centers = {}
        for index, (name, bgr) in enumerate(DISC_BGR.items()):
            center = (60 + 100 * index, 180)
            centers[name] = center
            cv2.circle(image, center, 14, bgr, -1)
        found = {item.label: item for item in detector.detect(image, self.config)}
        self.assertEqual(set(found), set(DISC_BGR))
        for name, (u, v) in centers.items():
            item = found[name]
            self.assertEqual(item.kind, "buoy")
            self.assertAlmostEqual(item.u, u, delta=1.0)
            self.assertAlmostEqual(item.v, v, delta=1.0)
            self.assertTrue(0.5 < item.score <= 1.0)
            x, y, w, h = item.bbox
            self.assertAlmostEqual(w, 29, delta=2)
            self.assertAlmostEqual(h, 29, delta=2)

    def test_plain_water_has_no_detections(self):
        self.assertEqual(detector.detect(water_image(), self.config), [])

    def test_disc_on_water_is_the_only_detection(self):
        image = water_image()
        cv2.circle(image, (320, 250), 12, DISC_BGR["red"], -1)
        found = detector.detect(image, self.config)
        self.assertEqual([item.label for item in found], ["red"])

    def test_blue_buoy_on_teal_water_is_found(self):
        # Gazebo's VRX water renders teal (BGR 134,110,46, H 98) and the slalom buoy navy (BGR 120,54,18,
        # H 109), measured from a zed_front frame 10 m short of the first slalom buoy on 2026-12-07. A blue
        # range that takes in the water merges the buoy into it, and the slalom search never finds a buoy.
        image = np.full((376, 672, 3), (243, 230, 214), np.uint8)
        image[188:265] = (134, 110, 46)
        image[265:] = (131, 129, 127)
        image[177:201, 330:341] = (120, 54, 18)
        found = detector.detect(image, self.config)
        self.assertEqual([(item.label, round(item.u)) for item in found], [("blue", 335)])

    def test_tiny_blob_and_rows_above_the_cutoff_are_ignored(self):
        image = gray_image()
        cv2.circle(image, (100, 200), 2, DISC_BGR["red"], -1)
        cv2.circle(image, (300, 40), 14, DISC_BGR["green"], -1)
        cv2.circle(image, (500, 250), 14, DISC_BGR["green"], -1)
        config = detector.DetectorConfig(**{**self.config.__dict__, "ignore_above_fraction": 0.3})
        found = detector.detect(image, config)
        self.assertEqual([(item.label, round(item.u)) for item in found], [("green", 500)])

    def test_keeps_at_most_max_per_class(self):
        image = gray_image()
        for index in range(5):
            cv2.circle(image, (60 + 120 * index, 180), 10 + index, DISC_BGR["blue"], -1)
        config = detector.DetectorConfig(**{**self.config.__dict__, "max_per_class": 2})
        found = detector.detect(image, config)
        self.assertEqual(len(found), 2)
        self.assertGreaterEqual(found[0].score, found[1].score)

    def test_boxes_and_centers_are_in_full_image_pixels(self):
        image = gray_image()
        cv2.rectangle(image, (500, 230), (529, 269), DISC_BGR["orange"], -1)
        cv2.rectangle(image, (40, 100), (59, 119), DISC_BGR["orange"], -1)
        found = sorted(detector.detect(image, self.config), key=lambda item: item.u)
        self.assertEqual([item.bbox for item in found], [(40, 100, 20, 20), (500, 230, 30, 40)])
        self.assertEqual([(item.u, item.v) for item in found], [(49.5, 109.5), (514.5, 249.5)])
        self.assertEqual([item.area for item in found], [396, 1196])  # the opening trims each corner pixel

    def test_rejects_non_bgr_input(self):
        with self.assertRaises(ValueError):
            detector.detect(np.zeros((10, 10), np.uint8), self.config)


class BackendSelectionTest(unittest.TestCase):
    def test_cuda_needs_the_module_gpu_mats_and_a_device(self):
        def no_driver():
            raise RuntimeError("no CUDA driver")

        def cv(count=None, *, gpumat=True):
            module = SimpleNamespace(cuda=SimpleNamespace(getCudaEnabledDeviceCount=count))
            if gpumat:
                module.cuda_GpuMat = object
            return module

        self.assertFalse(detector.cuda_usable(SimpleNamespace()))
        self.assertFalse(detector.cuda_usable(cv(lambda: 1, gpumat=False)))
        self.assertFalse(detector.cuda_usable(cv(lambda: 0)))
        self.assertFalse(detector.cuda_usable(cv(no_driver)))
        self.assertTrue(detector.cuda_usable(cv(lambda: 1)))


if HAVE_CV:
    class FakeGpuMat:
        """A GpuMat that keeps its pixels in a numpy array."""

        def __init__(self, array=None):
            self.array = array

        def upload(self, array):
            self.array = np.array(array)

        def download(self):
            return self.array.copy()

    class FakeCuda:
        """cv2.cuda done on the CPU, optionally failing at one call, to test the GPU wiring and fallback."""

        def __init__(self, fail_on=None):
            self.calls = Counter()
            self.fail_on = fail_on

        def _call(self, name):
            self.calls[name] += 1
            if name == self.fail_on:
                raise cv2.error(f"fake CUDA failure in {name}")

        def getCudaEnabledDeviceCount(self):
            return 1

        def cvtColor(self, mat, code):
            self._call("cvtColor")
            return FakeGpuMat(cv2.cvtColor(mat.array, code))

        def inRange(self, mat, low, high):
            self._call("inRange")
            return FakeGpuMat(cv2.inRange(mat.array, np.array(low, np.uint8), np.array(high, np.uint8)))

        def bitwise_or(self, a, b):
            self._call("bitwise_or")
            return FakeGpuMat(cv2.bitwise_or(a.array, b.array))

        def bitwise_and(self, a, b):
            self._call("bitwise_and")
            return FakeGpuMat(cv2.bitwise_and(a.array, b.array))

        def createMorphologyFilter(self, operation, _type, kernel):
            self._call("createMorphologyFilter")
            cuda = self

            class Filter:
                def apply(self, mat):
                    cuda._call("apply")
                    return FakeGpuMat(cv2.morphologyEx(mat.array, operation, kernel))

            return Filter()


@unittest.skipUnless(HAVE_CV, "needs numpy and OpenCV")
class CudaBackendTest(unittest.TestCase):
    def setUp(self):
        detector.reset_backend()
        self.addCleanup(detector.reset_backend)
        config = detector.load_config(COLORS)
        # A cutoff row exercises the GPU keep mask; red has two hue ranges, so masks are OR-ed too.
        self.config = detector.DetectorConfig(**{**config.__dict__, "ignore_above_fraction": 0.2})
        self.image = gray_image()
        for index, (name, bgr) in enumerate(DISC_BGR.items()):
            cv2.circle(self.image, (60 + 100 * index, 180), 14, bgr, -1)
        cv2.circle(self.image, (300, 30), 14, DISC_BGR["green"], -1)  # above the cutoff
        self.cpu = detector.detect(self.image, self.config)
        self.assertEqual(detector.backend(), "cpu" if not detector.cuda_usable(cv2) else "cuda")
        self.assertTrue(cv2.useOptimized())
        detector.reset_backend()

    def use(self, fake):
        self.enterContext(mock.patch.object(cv2, "cuda", fake))
        self.enterContext(mock.patch.object(cv2, "cuda_GpuMat", FakeGpuMat, create=True))

    def test_the_gpu_path_gives_the_cpu_results(self):
        fake = FakeCuda()
        self.use(fake)
        self.assertEqual(detector.backend(), "cuda")
        self.assertEqual(detector.detect(self.image, self.config), self.cpu)
        self.assertEqual(fake.calls["cvtColor"], 1)
        self.assertEqual(fake.calls["bitwise_and"], len(self.config.classes))
        self.assertEqual(fake.calls["apply"], 2 * len(self.config.classes))
        # Morphology filters are built once per thread, not once per frame.
        self.assertEqual(detector.detect(self.image, self.config), self.cpu)
        self.assertEqual(fake.calls["createMorphologyFilter"], 2)
        self.assertEqual(detector.backend(), "cuda")

    def test_any_cuda_error_falls_back_to_the_cpu_for_good(self):
        for failing in ("cvtColor", "inRange", "apply"):
            with self.subTest(failing=failing):
                detector.reset_backend()
                fake = FakeCuda(fail_on=failing)
                with mock.patch.object(cv2, "cuda", fake),                         mock.patch.object(cv2, "cuda_GpuMat", FakeGpuMat, create=True):
                    self.assertEqual(detector.backend(), "cuda")
                    with self.assertLogs("roboat.perception.detector", "WARNING") as logs:
                        self.assertEqual(detector.detect(self.image, self.config), self.cpu)
                        self.assertEqual(detector.detect(self.image, self.config), self.cpu)
                    self.assertEqual(len(logs.records), 1, "the fallback is logged once")
                    self.assertIn("fake CUDA failure", logs.output[0])
                    self.assertEqual(fake.calls[failing], 1, "CUDA is not tried again")
                    self.assertEqual(detector.backend(), "cpu")

    def test_concurrent_detection_matches_sequential(self):
        from concurrent.futures import ThreadPoolExecutor

        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(lambda _: detector.detect(self.image, self.config), range(8)))
        self.assertTrue(all(result == self.cpu for result in results))


if __name__ == "__main__":
    unittest.main()
