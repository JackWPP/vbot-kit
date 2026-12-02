"""device.audio 的离线测试：假 ros，不碰真实语音服务。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG_ROOT / "src"))

from vbotkit.device import audio  # noqa: E402
from vbotkit.errors import Code, VbotError  # noqa: E402


class FakeRos:
    def __init__(self, sample=None, age_ms=30, error=None):
        self.sample = sample
        self.age_ms = age_ms
        self.error = error
        self.calls = []

    def wait_sample(self, name, type_name, qos, timeout_s):
        self.calls.append((name, type_name, qos, timeout_s))
        if self.error:
            raise self.error
        return {"sample": self.sample, "age_ms": self.age_ms}


class AsrResultTests(unittest.TestCase):
    def test_returns_text_and_provider(self):
        ros = FakeRos({"text": "打开巡检模式", "provider": 2, "aorta_header": {"stamp": {"sec": 10, "nanosec": 500}}})
        result = audio.asr_result(ros, {"timeout_ms": 1000})
        asr = result["asr"]
        self.assertEqual(asr["text"], "打开巡检模式")
        self.assertEqual(asr["provider"], 2)
        self.assertEqual(asr["provider_name"], "TAG")
        self.assertEqual(asr["header_stamp_ns"], 10_000_000_500)
        self.assertEqual(asr["age_ms"], 30)
        name, type_name, qos, timeout_s = ros.calls[0]
        self.assertEqual(name, "/speech/asr_result")
        self.assertEqual(type_name, "aorta_msgs/msg/AsrResult")
        self.assertEqual(qos["reliability"], "reliable")
        self.assertEqual(qos["depth"], 10)
        self.assertEqual(timeout_s, 1.0)

    def test_unknown_provider_is_labelled(self):
        ros = FakeRos({"text": "hi", "provider": 9})
        self.assertEqual(audio.asr_result(ros)["asr"]["provider_name"], "UNKNOWN")

    def test_empty_text_is_protocol_error(self):
        ros = FakeRos({"text": "  ", "provider": 1})
        with self.assertRaises(VbotError) as caught:
            audio.asr_result(ros)
        self.assertEqual(caught.exception.code, Code.PROTOCOL_ERROR)

    def test_non_string_text_is_protocol_error(self):
        ros = FakeRos({"text": None})
        with self.assertRaises(VbotError):
            audio.asr_result(ros)

    def test_missing_sample_raises(self):
        ros = FakeRos({})
        with self.assertRaises(VbotError):
            audio.asr_result(ros)

    def test_invalid_timeout(self):
        for bad in (0, 99, 60001, True, "1s"):
            with self.subTest(bad=bad):
                with self.assertRaises(VbotError) as caught:
                    audio.asr_result(FakeRos({"text": "x"}), {"timeout_ms": bad})
                self.assertEqual(caught.exception.code, Code.BAD_REQUEST)

    def test_none_ros_reports_rclpy_unavailable(self):
        with self.assertRaises(VbotError) as caught:
            audio.asr_result(None)
        self.assertEqual(caught.exception.code, Code.RCLPY_UNAVAILABLE)

    def test_header_missing_gives_none_stamp(self):
        ros = FakeRos({"text": "x", "provider": 1})
        self.assertIsNone(audio.asr_result(ros)["asr"]["header_stamp_ns"])


class VoiceEventTests(unittest.TestCase):
    def test_maps_payload_type(self):
        ros = FakeRos({"payload_type": 1, "provider_id": 3, "session_id": 7, "generation": 2})
        event = audio.voice_event(ros)["event"]
        self.assertEqual(event["type_name"], "WAKE_UP")
        self.assertEqual(event["provider_id"], 3)
        self.assertEqual(event["session_id"], 7)
        self.assertEqual(event["generation"], 2)
        self.assertEqual(ros.calls[0][0], "/voice/event")

    def test_unknown_payload_type(self):
        event = audio.voice_event(FakeRos({"payload_type": 200}))["event"]
        self.assertEqual(event["payload_type"], 200)
        self.assertEqual(event["type_name"], "UNKNOWN")

    def test_missing_payload_type(self):
        event = audio.voice_event(FakeRos({}))["event"]
        self.assertIsNone(event["payload_type"])

    def test_all_documented_types_mapped(self):
        for value in range(20):
            self.assertIn(value, audio.VOICE_EVENT_TYPES)


if __name__ == "__main__":
    unittest.main()
