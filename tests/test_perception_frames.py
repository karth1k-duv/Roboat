import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest

from roboat.perception import frames
from roboat.perception.frames import MAGIC, decode_frame, encode_frame, read_frame, write_frame

try:
    import numpy as np
    HAVE_NUMPY = True
except ImportError:
    HAVE_NUMPY = False


JPEG = b"\xff\xd8\xff\xe0" + b"\x00" * 32 + b"\xff\xd9"
HEADER = {"camera": "zed_front", "sequence": 12, "capture_seconds": 1733400000.25,
          "width": 2560, "height": 720, "layout": "side_by_side", "mode": "HD720", "source": "zed-1"}


def raw(header_bytes, payload=JPEG, magic=MAGIC):
    return magic + struct.pack(">I", len(header_bytes)) + header_bytes + payload


class FrameRoundTripTest(unittest.TestCase):
    def test_encode_decode_round_trip(self):
        data = encode_frame(HEADER, JPEG)
        self.assertTrue(data.startswith(MAGIC))
        self.assertEqual(decode_frame(data), (HEADER, JPEG))

    def test_optional_fields_are_optional(self):
        header = {key: HEADER[key] for key in ("camera", "sequence", "capture_seconds", "width", "height")}
        header["layout"] = "mono"
        self.assertEqual(decode_frame(encode_frame(header, JPEG))[0], header)

    def test_write_and_read_file_atomically(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "zed_front.rbf"
            write_frame(path, HEADER, JPEG)
            write_frame(path, {**HEADER, "sequence": 13}, JPEG)
            self.assertEqual(read_frame(path)[0]["sequence"], 13)
            self.assertEqual(list(Path(folder).iterdir()), [path])

    def test_failed_write_keeps_previous_frame(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "zed_front.rbf"
            write_frame(path, HEADER, JPEG)
            with self.assertRaises(ValueError):
                write_frame(path, HEADER, b"not a jpeg")
            self.assertEqual(read_frame(path), (HEADER, JPEG))
            self.assertEqual(list(Path(folder).iterdir()), [path])


RAW_HEADER = {**HEADER, "width": 4, "height": 2, "encoding": "bgr24"}
RAW = bytes(range(4 * 2 * 3))


class RawFrameTest(unittest.TestCase):
    def test_encoding_defaults_to_jpeg(self):
        self.assertEqual(frames.encoding(HEADER), "jpeg")
        self.assertEqual(frames.encoding({**HEADER, "encoding": "jpeg"}), "jpeg")
        self.assertEqual(frames.encoding(RAW_HEADER), "bgr24")

    def test_raw_round_trip(self):
        header, payload = decode_frame(encode_frame(RAW_HEADER, RAW))
        self.assertEqual((header, bytes(payload)), (RAW_HEADER, RAW))

    def test_raw_file_is_read_into_one_buffer_without_copies(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "zed_front.rbf"
            write_frame(path, RAW_HEADER, bytearray(RAW))
            header, payload = read_frame(path)
        self.assertEqual(header, RAW_HEADER)
        self.assertIsInstance(payload, memoryview)
        self.assertEqual(payload.tobytes(), RAW)
        # The payload is a slice of the buffer the whole file was read into.
        self.assertEqual(len(payload.obj), len(encode_frame(RAW_HEADER, RAW)))

    def test_raw_size_must_match_width_and_height(self):
        for payload in (RAW[:-1], RAW + b"\x00", b""):
            with self.subTest(size=len(payload)):
                with self.assertRaisesRegex(ValueError, r"width\*height\*3"):
                    encode_frame(RAW_HEADER, payload)
                header = json.dumps(RAW_HEADER).encode()
                with self.assertRaises(ValueError):
                    decode_frame(raw(header, payload))

    def test_unknown_encoding_is_rejected(self):
        for value in ("png", None, 3):
            with self.subTest(encoding=value), self.assertRaisesRegex(ValueError, "encoding"):
                encode_frame({**RAW_HEADER, "encoding": value}, RAW)

    def test_the_limit_fits_raw_hd720_side_by_side_with_margin(self):
        self.assertGreaterEqual(frames.MAX_FRAME_BYTES, 16 * 1024 * 1024)
        self.assertGreater(frames.MAX_FRAME_BYTES, 2 * 2560 * 720 * 3)

    @unittest.skipUnless(HAVE_NUMPY, "needs numpy")
    def test_numpy_frames_are_written_from_their_buffer(self):
        image = np.arange(720 * 2560 * 3, dtype=np.uint64).astype(np.uint8).reshape(720, 2560, 3)
        header = {**HEADER, "encoding": "bgr24"}
        with TemporaryDirectory() as folder:
            path = Path(folder) / "zed_front.rbf"
            write_frame(path, header, image)
            read_header, payload = read_frame(path)
            wrapped = np.frombuffer(payload, np.uint8).reshape(720, 2560, 3)
            self.assertEqual(read_header, header)
            self.assertTrue(np.array_equal(wrapped, image))
            self.assertTrue(wrapped.flags.writeable)
            with self.assertRaisesRegex(ValueError, "C-contiguous"):
                write_frame(path, {**header, "width": 1280}, image[:, ::2])


class FrameRejectionTest(unittest.TestCase):
    def assert_rejected(self, data):
        with self.assertRaises(ValueError):
            decode_frame(data)

    def test_bad_magic(self):
        self.assert_rejected(raw(json.dumps(HEADER).encode(), magic=b"RBF2"))
        self.assert_rejected(b"RB")

    def test_oversize(self):
        self.assert_rejected(raw(json.dumps(HEADER).encode(), JPEG[:-2] + b"\x00" * frames.MAX_FRAME_BYTES + JPEG[-2:]))
        with self.assertRaises(ValueError):
            encode_frame(HEADER, JPEG[:-2] + b"\x00" * frames.MAX_FRAME_BYTES + JPEG[-2:])
        with TemporaryDirectory() as folder:
            path = Path(folder) / "big.rbf"
            path.write_bytes(raw(json.dumps(HEADER).encode(), b"\xff\xd8" + b"\x00" * frames.MAX_FRAME_BYTES + b"\xff\xd9"))
            with self.assertRaises(ValueError):
                read_frame(path)

    def test_header_length_past_end(self):
        encoded = json.dumps(HEADER).encode()
        self.assert_rejected(MAGIC + struct.pack(">I", len(encoded) + len(JPEG) + 1) + encoded + JPEG)

    def test_bad_json(self):
        self.assert_rejected(raw(b"{not json"))
        self.assert_rejected(raw(b"\xff\xfe{}"))
        self.assert_rejected(raw(b"[1, 2]"))

    def test_missing_or_invalid_fields(self):
        cases = [{key: value for key, value in HEADER.items() if key != missing}
                 for missing in ("camera", "sequence", "capture_seconds", "width", "height", "layout")]
        cases += [{**HEADER, "camera": ""}, {**HEADER, "sequence": -1}, {**HEADER, "sequence": True},
                  {**HEADER, "sequence": 1.0}, {**HEADER, "capture_seconds": -1},
                  {**HEADER, "width": 0}, {**HEADER, "height": "720"}, {**HEADER, "layout": "top_bottom"},
                  {**HEADER, "mode": 3}, {**HEADER, "source": None}]
        for header in cases:
            with self.subTest(header=header):
                self.assert_rejected(raw(json.dumps(header).encode()))
                with self.assertRaises(ValueError):
                    encode_frame(header, JPEG)
        self.assert_rejected(raw(json.dumps(HEADER).replace("1733400000.25", "NaN").encode()))

    def test_non_jpeg_payload(self):
        header = json.dumps(HEADER).encode()
        for payload in (b"", b"\xff\xd8", b"\x89PNG\r\n\x1a\n\xff\xd9", JPEG[:-1]):
            with self.subTest(payload=payload):
                self.assert_rejected(raw(header, payload))


if __name__ == "__main__":
    unittest.main()
