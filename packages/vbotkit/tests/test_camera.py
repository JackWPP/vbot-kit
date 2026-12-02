"""camera.photo 设备端解析 + 电脑端校验的离线测试。"""

from __future__ import annotations

import base64
import hashlib
import unittest

from vbotkit.camera import describe_photo
from vbotkit.device import features
from vbotkit.errors import Code, VbotError

from test_imaging import synthetic_jpeg


class FakeRos:
    def __init__(self, response):
        self.response = response
        self.calls = []

    def call(self, name, type_str, fields, timeout):
        self.calls.append((name, type_str, fields, timeout))
        if isinstance(self.response, Exception):
            raise self.response
        return self.response


def jpeg_response(data, *, status=0, width=None, height=None):
    info = None
    if data:
        from vbotkit.imaging import validate_jpeg

        info = validate_jpeg(data)
    payload = {
        "status": status,
        "width": info["width"] if width is None and info else width,
        "height": info["height"] if height is None and info else height,
        "data": {
            "bytes_b64": base64.b64encode(data).decode("ascii"),
            "bytes_len": len(data),
        },
    }
    return {"response": [payload]}


class PhotoCapabilityTests(unittest.TestCase):
    def test_ok(self):
        data = synthetic_jpeg(640, 480)
        ros = FakeRos(jpeg_response(data))
        result = features.photo(ros, {"quality": 70})
        photo = result["photo"]
        self.assertEqual(photo["width"], 640)
        self.assertEqual(photo["height"], 480)
        self.assertEqual(photo["bytes"], len(data))
        self.assertEqual(photo["sha256"], hashlib.sha256(data).hexdigest())
        self.assertEqual(photo["request"]["quality"], 70)
        name, type_str, fields, timeout = ros.calls[0]
        self.assertEqual(name, "/get_jpeg_images")
        self.assertEqual(type_str, "camera_msgs/srv/GetJpegImages")
        self.assertEqual(fields["request"][0]["channel_id"], 0)
        self.assertEqual(fields["request"][0]["undistort"], False)
        self.assertAlmostEqual(timeout, 8.0)

    def test_empty_response_array(self):
        ros = FakeRos({"response": []})
        with self.assertRaises(VbotError) as ctx:
            features.photo(ros)
        self.assertIs(ctx.exception.code, Code.CAPABILITY_UNAVAILABLE)

    def test_nonzero_status(self):
        ros = FakeRos(jpeg_response(b"", status=5, width=0, height=0))
        with self.assertRaises(VbotError) as ctx:
            features.photo(ros)
        self.assertIs(ctx.exception.code, Code.SERVICE_REJECTED)

    def test_empty_payload_with_success_status(self):
        ros = FakeRos(jpeg_response(b""))
        with self.assertRaises(VbotError) as ctx:
            features.photo(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_length_only_payload_is_error(self):
        ros = FakeRos({"response": [{"status": 0, "width": 1, "height": 1,
                                     "data": {"bytes_len": 10}}]})
        with self.assertRaises(VbotError) as ctx:
            features.photo(ros)
        self.assertIn("只有长度", ctx.exception.message)

    def test_bad_arguments(self):
        for args in ({"quality": 0}, {"quality": 101}, {"width": 0}, {"timeout_ms": 10},
                     {"channel_id": 300}):
            with self.assertRaises(VbotError):
                features.photo(FakeRos(jpeg_response(synthetic_jpeg())), args)


class DecodePhotoResultTests(unittest.TestCase):
    def setUp(self):
        self.data = synthetic_jpeg(320, 240)
        self.result = features.photo(FakeRos(jpeg_response(self.data)))["photo"]
        self.result = {"photo": self.result}

    def test_ok(self):
        summary = describe_photo(self.result)
        self.assertEqual(summary["width"], 320)
        self.assertEqual(summary["height"], 240)
        self.assertEqual(summary["bytes"], len(self.data))

    def test_sha_mismatch(self):
        bad = dict(self.result["photo"])
        bad["sha256"] = "0" * 64
        with self.assertRaises(VbotError) as ctx:
            describe_photo({"photo": bad})
        self.assertIn("SHA256", ctx.exception.message)

    def test_size_mismatch(self):
        bad = dict(self.result["photo"])
        bad["bytes"] = len(self.data) + 1
        with self.assertRaises(VbotError) as ctx:
            describe_photo({"photo": bad})
        self.assertIn("长度不一致", ctx.exception.message)

    def test_dimension_mismatch_vs_jpeg(self):
        bad = dict(self.result["photo"])
        bad["width"] = 400
        with self.assertRaises(VbotError) as ctx:
            describe_photo({"photo": bad})
        self.assertIn("不一致", ctx.exception.message)

    def test_missing_payload(self):
        with self.assertRaises(VbotError):
            describe_photo({"photo": {"status": 0}})

    def test_bad_base64(self):
        bad = dict(self.result["photo"])
        bad["bytes_b64"] = "!!not-base64!!"
        with self.assertRaises(VbotError):
            describe_photo({"photo": bad})


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
