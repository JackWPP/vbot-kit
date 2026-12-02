"""SDK 门面的离线测试：全部使用内存假 Agent，不连接设备。"""

from __future__ import annotations

import base64
import hashlib
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from support import default_respond, make_session  # noqa: E402

from vbotkit.errors import Code, VbotError  # noqa: E402
from vbotkit.protocol import response_ok  # noqa: E402
from vbotkit import sdk  # noqa: E402
from vbotkit.sdk import Device  # noqa: E402


def synthetic_jpeg(width: int = 64, height: int = 48) -> bytes:
    app0 = b"\xff\xe0" + struct.pack(">H", 4) + b"ab"
    sof0 = b"\xff\xc0" + struct.pack(">H", 11) + b"\x08" + struct.pack(">HH", height, width) + b"\x01\x01\x11\x00"
    return b"\xff\xd8" + app0 + sof0 + b"\xff\xd9"


def photo_respond(width: int = 64, height: int = 48, *, status: int = 0, data: bytes = None):
    payload = synthetic_jpeg(width, height) if data is None else data

    def respond(message):
        if message.get("op") == "call" and message.get("cap") == "camera.photo":
            return [
                response_ok(
                    message.get("id"),
                    {
                        "photo": {
                            "status": status,
                            "width": width,
                            "height": height,
                            "bytes": len(payload),
                            "sha256": hashlib.sha256(payload).hexdigest(),
                            "bytes_b64": base64.b64encode(payload).decode("ascii"),
                        }
                    },
                )
            ]
        return default_respond(message)

    return respond


class DeviceReadOnlyTests(unittest.TestCase):
    def setUp(self):
        self.session, self.transport = make_session()
        self.addCleanup(self.session.close)
        self.device = Device(self.session)

    def test_battery_passthrough(self):
        result = self.device.battery()
        self.assertEqual(result["soc_percent"], 87)
        self.assertIn("_meta", result)

    def test_info_propagates_rclpy_error(self):
        with self.assertRaises(VbotError) as raised:
            self.device.info()
        self.assertEqual(raised.exception.code, Code.RCLPY_UNAVAILABLE)

    def test_hello_exposed(self):
        self.assertIs(self.device.hello, self.session.hello)
        self.assertEqual(self.device.hello.agent, "vbotkit-agent/test")

    def test_follow_mode_name_is_converted_to_enum(self):
        calls = []

        class _Session:
            def call(self, cap, args=None, timeout=None):
                calls.append((cap, args))
                return {"completion": "commanded_only"}

        device = sdk.Device(_Session())
        device.follow.on("following", stop_distance=1.2)
        self.assertEqual(calls[-1][0], "follow.set")
        self.assertEqual(calls[-1][1]["mode"], 1)
        self.assertEqual(calls[-1][1]["stop_distance"], 1.2)

    def test_unknown_follow_capability(self):
        with self.assertRaises(VbotError) as raised:
            self.device.follow()
        # 能力在总表里已定义，但假 Agent 没有注册它：这是"未接线"而不是"未知能力"。
        self.assertEqual(raised.exception.code, Code.CAPABILITY_UNAVAILABLE)


class DevicePhotoTests(unittest.TestCase):
    def _device(self, respond):
        session, _transport = make_session(respond=respond, allow_write=True)
        self.addCleanup(session.close)
        return Device(session)

    def test_photo_metadata_only(self):
        device = self._device(photo_respond())
        result = device.photo(timeout=3.0)
        self.assertEqual(result["photo"]["width"], 64)
        self.assertEqual(result["photo"]["bytes_jpeg"], len(synthetic_jpeg()))
        self.assertNotIn("path", result)

    def test_photo_saves_and_verifies(self):
        device = self._device(photo_respond())
        with tempfile.TemporaryDirectory() as tmp:
            result = device.photo(save_to=tmp, stamp="20261201_030000")
            path = Path(result["path"])
            self.assertEqual(path.name, "photo_20261201_030000.jpg")
            self.assertTrue(path.is_file())
            self.assertEqual(path.read_bytes(), synthetic_jpeg())

    def test_photo_rejects_bad_status(self):
        device = self._device(photo_respond(status=2))
        with self.assertRaises(VbotError) as raised:
            device.photo()
        self.assertEqual(raised.exception.code, Code.SERVICE_REJECTED)

    def test_photo_rejects_dimension_mismatch(self):
        payload = synthetic_jpeg(64, 48)
        device = self._device(lambda message: photo_respond(128, 96, data=payload)(message))
        with self.assertRaises(VbotError) as raised:
            device.photo()
        self.assertEqual(raised.exception.code, Code.PROTOCOL_ERROR)


class DeviceAuthorizationTests(unittest.TestCase):
    def test_motion_requires_confirmation(self):
        session, _transport = make_session()
        self.addCleanup(session.close)
        device = Device(session)
        with self.assertRaises(VbotError) as raised:
            device.stand()
        self.assertEqual(raised.exception.code, Code.AUTHORIZATION_REQUIRED)
        self.assertEqual(raised.exception.stage.value, "authorization")

    def test_motion_authorized_when_flags_set(self):
        session, _transport = make_session(allow_write=True, confirm_motion=True)
        self.addCleanup(session.close)
        device = Device(session)
        with self.assertRaises(VbotError) as raised:
            device.stand()
        # 假 Agent 对该能力返回 CAPABILITY_UNKNOWN：说明已越过授权门，进入实际调用。
        self.assertEqual(raised.exception.code, Code.CAPABILITY_UNKNOWN)


if __name__ == "__main__":
    unittest.main()


class NamespaceTests(unittest.TestCase):
    """命名空间视图（status/camera/audio/motion/perception/slam/follow/peripherals/rcp）。"""

    def setUp(self):
        self.session, self.transport = make_session(allow_write=True, confirm_motion=True)
        self.addCleanup(self.session.close)
        self.device = Device(self.session)

    def test_status_namespace_is_callable_and_has_helpers(self):
        snapshot = self.device.status()
        self.assertIn("status", snapshot)
        self.assertIn("soc_percent", self.device.status.battery())
        with self.assertRaises(VbotError) as raised:
            self.device.status.info()
        self.assertEqual(raised.exception.code, Code.RCLPY_UNAVAILABLE)

    def test_camera_namespace_photo(self):
        session, _transport = make_session(
            allow_write=True, confirm_motion=True, respond=photo_respond()
        )
        self.addCleanup(session.close)
        device = Device(session)

        result = device.camera.photo(width=64, height=48, timeout=1.0)
        self.assertEqual(result["photo"]["width"], 64)

    def test_unknown_capabilities_stay_unavailable(self):
        for call in (
            lambda: self.device.motion.precheck(),
            lambda: self.device.motion.stand(),
            lambda: self.device.perception.detections(),
            lambda: self.device.perception("poses"),
            lambda: self.device.slam.status(),
            lambda: self.device.slam.map_tile(),
            lambda: self.device.follow.precheck(),
            lambda: self.device.follow.off(),
            lambda: self.device.follow.on(),
            lambda: self.device.audio.speak("hi"),
            lambda: self.device.audio.set_volume(50),
            lambda: self.device.peripherals.emotion(1),
            lambda: self.device.peripherals.ear_light(0),
            lambda: self.device.peripherals.supported_emotions(),
            lambda: self.device.peripherals.light_gradient([(0, 0, 0)]),
            lambda: self.device.peripherals.display_images([]),
            lambda: self.device.peripherals.display_status(),
            lambda: self.device.peripherals.light_status(),
            lambda: self.device.rcp.run_preset("actions/WAVE.json"),
        ):
            with self.assertRaises(VbotError) as raised:
                call()
            self.assertIn(
                raised.exception.code,
                (Code.CAPABILITY_UNAVAILABLE, Code.CAPABILITY_UNKNOWN),
                raised.exception,
            )
