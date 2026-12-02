"""JPEG 校验与本地保存的离线测试（不接触设备）。"""

from __future__ import annotations

import os
import tempfile
import unittest

from vbotkit.errors import Code, VbotError
from vbotkit.imaging import (
    MAX_JPEG_BYTES,
    beijing_stamp,
    save_photo,
    strip_eoi_padding,
    validate_jpeg,
)

FIXTURE = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "..",
        "..",
        "vbot-quickstart",
        "tests",
        "fixtures",
        "sample.jpeg",
    )
)


def synthetic_jpeg(width: int = 800, height: int = 576) -> bytes:
    """最小可解析 JPEG：SOI + APP0 + SOF0(1 分量) + EOI。"""
    app0 = b"\xff\xe0" + (4).to_bytes(2, "big") + b"ab"
    sof = (
        b"\xff\xc0"
        + (11).to_bytes(2, "big")
        + b"\x08"
        + height.to_bytes(2, "big")
        + width.to_bytes(2, "big")
        + b"\x01"  # 分量数
        + b"\x01\x11\x00"  # id, 采样因子, 量化表
    )
    return b"\xff\xd8" + app0 + sof + b"\xff\xd9"


class StripPaddingTests(unittest.TestCase):
    def test_no_padding(self):
        data = b"\xff\xd8abc\xff\xd9"
        self.assertEqual(strip_eoi_padding(data), (data, 0))

    def test_zero_padding(self):
        data = b"\xff\xd8abc\xff\xd9" + b"\x00" * 5
        clean, padding = strip_eoi_padding(data)
        self.assertEqual(clean, b"\xff\xd8abc\xff\xd9")
        self.assertEqual(padding, 5)

    def test_nonzero_padding_kept(self):
        data = b"\xff\xd8abc\xff\xd9\x01"
        clean, padding = strip_eoi_padding(data)
        self.assertEqual(clean, data)
        self.assertEqual(padding, 0)


class ValidateJpegTests(unittest.TestCase):
    def test_synthetic_dimensions(self):
        info = validate_jpeg(synthetic_jpeg(640, 480))
        self.assertEqual(info["width"], 640)
        self.assertEqual(info["height"], 480)
        self.assertEqual(info["sof_marker"], "FFC0")
        self.assertEqual(info["padding_bytes_stripped"], 0)

    def test_zero_padding_allowed(self):
        info = validate_jpeg(synthetic_jpeg() + b"\x00" * 32)
        self.assertEqual(info["width"], 800)
        self.assertEqual(info["padding_bytes_stripped"], 32)

    def test_real_fixture(self):
        with open(FIXTURE, "rb") as handle:
            data = handle.read()
        info = validate_jpeg(data)
        self.assertGreater(info["width"], 0)
        self.assertGreater(info["height"], 0)
        self.assertLessEqual(info["bytes_jpeg"], info["bytes_raw"])
        self.assertEqual(info["padding_bytes_stripped"], 0)

    def test_empty(self):
        with self.assertRaises(VbotError) as ctx:
            validate_jpeg(b"")
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_bad_start(self):
        with self.assertRaises(VbotError) as ctx:
            validate_jpeg(b"GIF89a" + synthetic_jpeg()[6:])
        self.assertIn("SOI", ctx.exception.message)

    def test_truncated(self):
        data = synthetic_jpeg()[:-2]
        with self.assertRaises(VbotError) as ctx:
            validate_jpeg(data)
        self.assertIn("EOI", ctx.exception.message)

    def test_nonzero_tail(self):
        data = synthetic_jpeg() + b"\x01\x02"
        with self.assertRaises(VbotError) as ctx:
            validate_jpeg(data)
        self.assertIn("EOI", ctx.exception.message)

    def test_missing_sof(self):
        data = b"\xff\xd8" + b"\xff\xe0" + (4).to_bytes(2, "big") + b"ab" + b"\xff\xd9"
        with self.assertRaises(VbotError) as ctx:
            validate_jpeg(data)
        self.assertIn("SOF", ctx.exception.message)

    def test_oversize(self):
        data = synthetic_jpeg() + b"\x00" * MAX_JPEG_BYTES
        with self.assertRaises(VbotError) as ctx:
            validate_jpeg(data)
        self.assertIn("上限", ctx.exception.message)

    def test_corrupted_marker_byte(self):
        data = bytearray(synthetic_jpeg())
        data[2] = 0x00  # 破坏 APP0 标记的 0xFF 前导
        with self.assertRaises(VbotError):
            validate_jpeg(bytes(data))


class SavePhotoTests(unittest.TestCase):
    def test_unique_names_no_overwrite(self):
        data = synthetic_jpeg()
        with tempfile.TemporaryDirectory() as tmp:
            first = save_photo(data, tmp, stamp="20260101_000000")
            second = save_photo(data, tmp, stamp="20260101_000000")
            self.assertNotEqual(first, second)
            self.assertTrue(os.path.isfile(first))
            self.assertTrue(os.path.isfile(second))
            self.assertTrue(os.path.basename(second).endswith("_1.jpg"))
            with open(first, "rb") as handle:
                self.assertEqual(handle.read(), data)

    def test_creates_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            outdir = os.path.join(tmp, "a", "b")
            path = save_photo(synthetic_jpeg(), outdir)
            self.assertTrue(os.path.isfile(path))

    def test_path_is_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            outdir = os.path.join(tmp, "existing")
            with open(outdir, "wb") as handle:
                handle.write(b"not a directory")
            with self.assertRaises(VbotError) as ctx:
                save_photo(synthetic_jpeg(), outdir, stamp="x")
            self.assertIs(ctx.exception.code, Code.LOCAL_IO_ERROR)
            self.assertIn("不是目录", ctx.exception.message)

    def test_beijing_stamp_format(self):
        stamp = beijing_stamp()
        self.assertRegex(stamp, r"^\d{8}_\d{6}$")


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
