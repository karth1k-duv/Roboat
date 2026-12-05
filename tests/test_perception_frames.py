import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest

from roboat.perception import frames
from roboat.perception.frames import MAGIC, decode_frame, encode_frame, read_frame, write_frame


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
