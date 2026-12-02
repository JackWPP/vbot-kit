"""协议帧与 hello 解析的离线测试。"""

from __future__ import annotations

import unittest

import support  # noqa: F401  (把 src 加进 sys.path)

from vbotkit import protocol
from vbotkit.errors import Code, Stage, VbotError
from vbotkit.version import PROTOCOL_VERSION


class EncodeDecodeTests(unittest.TestCase):
    def test_roundtrip_keeps_fields(self):
        message = {"v": PROTOCOL_VERSION, "id": "r-1", "op": "call", "cap": "ping", "args": {"x": 1}}
        encoded = protocol.encode(message)
        self.assertTrue(encoded.endswith(b"\n"))
        self.assertEqual(protocol.decode(encoded), message)

    def test_decode_rejects_bad_json(self):
        with self.assertRaises(VbotError) as ctx:
            protocol.decode(b"{not json")
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIs(ctx.exception.stage, Stage.PROTOCOL)

    def test_decode_rejects_non_object(self):
        with self.assertRaises(VbotError):
            protocol.decode(b"[1,2,3]")

    def test_decode_rejects_version_mismatch(self):
        with self.assertRaises(VbotError) as ctx:
            protocol.decode(b'{"v":999,"id":"r-1"}')
        self.assertIs(ctx.exception.code, Code.UNSUPPORTED_PROTOCOL_VERSION)

    def test_encode_rejects_oversize(self):
        huge = {"v": PROTOCOL_VERSION, "data": "x" * (protocol.MAX_FRAME_BYTES + 1)}
        with self.assertRaises(VbotError) as ctx:
            protocol.encode(huge)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)


class BuilderTests(unittest.TestCase):
    def test_call_request_defaults(self):
        msg = protocol.call_request("r-1", "battery.read")
        self.assertEqual(msg["op"], protocol.OP_CALL)
        self.assertEqual(msg["cap"], "battery.read")
        self.assertEqual(msg["args"], {})
        self.assertNotIn("timeout_ms", msg)

    def test_call_request_timeout_is_int(self):
        msg = protocol.call_request("r-1", "ping", {"a": 1}, timeout_ms=4999.7)
        self.assertEqual(msg["timeout_ms"], 4999)

    def test_stream_start_and_stop(self):
        start = protocol.stream_start_request("r-2", "s-1", "stream.echo", {"count": 3})
        self.assertEqual(start["op"], protocol.OP_STREAM_START)
        self.assertEqual(start["stream"], "s-1")
        stop = protocol.stream_stop_request("r-3", "s-1")
        self.assertEqual(stop["op"], protocol.OP_STREAM_STOP)
        self.assertEqual(stop["stream"], "s-1")
        self.assertNotIn("cap", stop)

    def test_response_ok_and_error(self):
        ok = protocol.response_ok("r-1", {"soc_percent": 87}, {"elapsed_ms": 5})
        self.assertTrue(ok["ok"])
        self.assertEqual(ok["result"]["soc_percent"], 87)
        self.assertEqual(ok["meta"]["elapsed_ms"], 5)

        err = protocol.response_error("r-1", VbotError(Code.SERVICE_BUSY, "忙", stage=Stage.SERVICE_CALL))
        self.assertFalse(err["ok"])
        self.assertEqual(err["error"]["code"], "SERVICE_BUSY")
        self.assertEqual(err["error"]["stage"], "service_call")

    def test_stream_event_omits_empty_fields(self):
        event = protocol.stream_event("s-1", 4, "text")
        self.assertEqual(event["event"], "stream")
        self.assertNotIn("data_b64", event)
        self.assertNotIn("meta", event)

    def test_log_event_extra_fields(self):
        event = protocol.log_event("warn", "慢", capability="camera.photo")
        self.assertEqual(event["event"], "log")
        self.assertEqual(event["capability"], "camera.photo")


class HelloTests(unittest.TestCase):
    def test_parse_caps_and_limits(self):
        raw = protocol.hello_message(
            "vbotkit-agent/0.1.0",
            {"hostname": "vbot", "rclpy": True},
            [{"name": "ping", "level": "L0", "implemented": True}],
            {"max_streams": 8},
        )
        hello = protocol.Hello.from_message(raw)
        self.assertEqual(hello.agent, "vbotkit-agent/0.1.0")
        self.assertTrue(hello.has("ping"))
        self.assertFalse(hello.has("camera.photo"))
        self.assertEqual(hello.limits["max_streams"], 8)

    def test_rejects_non_hello(self):
        with self.assertRaises(VbotError) as ctx:
            protocol.Hello.from_message({"v": PROTOCOL_VERSION, "id": "r-1"})
        self.assertIs(ctx.exception.code, Code.HANDSHAKE_REJECTED)

    def test_rejects_protocol_mismatch(self):
        with self.assertRaises(VbotError) as ctx:
            protocol.Hello.from_message({"v": 1, "hello": True, "proto": 9, "agent": "x"})
        self.assertIs(ctx.exception.code, Code.UNSUPPORTED_PROTOCOL_VERSION)

    def test_rejected_caps_reported(self):
        raw = protocol.hello_message(
            "agent",
            {},
            [{"name": "ping"}, {"name": "camera.photo", "error": "rclpy 不可用"}],
        )
        self.assertEqual(protocol.Hello.from_message(raw).rejected(), ["camera.photo"])


if __name__ == "__main__":
    unittest.main()
