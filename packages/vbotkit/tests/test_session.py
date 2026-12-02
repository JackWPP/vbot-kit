"""会话层测试：握手、授权、超时、错误透传、流通道。"""

from __future__ import annotations

import unittest

import support

from vbotkit.errors import Code, Stage, VbotError
from vbotkit.protocol import response_ok


def _no_response(_message):
    return []


def _stream_ok_only(message):
    """流只接受、不发事件，用于测试关闭语义。"""
    op = message.get("op")
    if op == "stream.start":
        return [response_ok(message["id"], {"accepted": True})]
    if op in ("stream.stop", "cancel", "ping", "shutdown"):
        return [response_ok(message.get("id"), {})]
    return support.default_respond(message)


class HandshakeTests(unittest.TestCase):
    def test_start_returns_hello(self):
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        hello = session.hello
        self.assertIsNotNone(hello)
        self.assertTrue(hello.has("ping"))
        self.assertEqual(hello.device["hostname"], "fake")

    def test_missing_hello_times_out(self):
        with self.assertRaises(VbotError) as ctx:
            support.make_session(send_hello=False, handshake_timeout=0.2)
        self.assertIs(ctx.exception.code, Code.HANDSHAKE_TIMEOUT)
        self.assertIs(ctx.exception.stage, Stage.HANDSHAKE)

    def test_eof_before_hello_reports_disconnect(self):
        with self.assertRaises(VbotError) as ctx:
            support.make_session(eof_immediately=True, handshake_timeout=0.5)
        self.assertIs(ctx.exception.code, Code.AGENT_DISCONNECTED)


class CapabilityTests(unittest.TestCase):
    def test_unknown_capability(self):
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        with self.assertRaises(VbotError) as ctx:
            session.ensure_capability("no.such.capability")
        self.assertIs(ctx.exception.code, Code.CAPABILITY_UNKNOWN)

    def test_capability_not_provided_by_agent(self):
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        with self.assertRaises(VbotError) as ctx:
            session.ensure_capability("imu.read")
        self.assertIs(ctx.exception.code, Code.CAPABILITY_UNAVAILABLE)

    def test_call_success_carries_meta(self):
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        result = session.call("battery.read")
        self.assertEqual(result["soc_percent"], 87)
        self.assertEqual(result["_meta"]["capability"], "battery.read")
        self.assertEqual(result["_meta"]["access_level"], "L1")

    def test_agent_error_is_passed_through(self):
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        with self.assertRaises(VbotError) as ctx:
            session.call("device.info")
        self.assertIs(ctx.exception.code, Code.RCLPY_UNAVAILABLE)
        self.assertIs(ctx.exception.stage, Stage.DEVICE_ENV)


class AuthorizationTests(unittest.TestCase):
    def test_l2_requires_allow_write(self):
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        with self.assertRaises(VbotError) as ctx:
            session.call("camera.photo")
        self.assertIs(ctx.exception.code, Code.AUTHORIZATION_REQUIRED)
        self.assertIs(ctx.exception.stage, Stage.AUTHORIZATION)

    def test_l2_allowed_with_allow_write(self):
        session, _transport = support.make_session(allow_write=True)
        self.addCleanup(session.close)
        result = session.call("camera.photo")
        self.assertEqual(result["_meta"]["access_level"], "L2")

    def test_l3_requires_confirm_motion(self):
        spec = __import__("vbotkit.capabilities", fromlist=["get"]).get("motion.stand")
        session, _transport = support.make_session(allow_write=True)
        self.addCleanup(session.close)
        with self.assertRaises(VbotError) as ctx:
            session.authorize(spec)
        self.assertIs(ctx.exception.code, Code.AUTHORIZATION_REQUIRED)
        self.assertIn("--confirm-motion", ctx.exception.message)

    def test_l3_allowed_with_both_flags(self):
        spec = __import__("vbotkit.capabilities", fromlist=["get"]).get("motion.stand")
        session, _transport = support.make_session(allow_write=True, confirm_motion=True)
        self.addCleanup(session.close)
        session.authorize(spec)  # 不抛异常

    def test_l1_never_needs_flags(self):
        spec = __import__("vbotkit.capabilities", fromlist=["get"]).get("battery.read")
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        session.authorize(spec)


class TimeoutTests(unittest.TestCase):
    def test_call_timeout_says_result_unknown(self):
        session, _transport = support.make_session(respond=_no_response, call_timeout=0.2)
        self.addCleanup(session.close)
        with self.assertRaises(VbotError) as ctx:
            session.call("battery.read")
        self.assertIs(ctx.exception.code, Code.AGENT_TIMEOUT)
        self.assertIs(ctx.exception.stage, Stage.SERVICE_CALL)
        self.assertIn("结果未知", ctx.exception.message)


class StreamTests(unittest.TestCase):
    def test_receives_events_and_counts_gaps(self):
        session, _transport = support.make_session()
        self.addCleanup(session.close)
        stream = session.stream("stream.echo", {"count": 2})
        first = stream.next_event(timeout=2.0)
        second = stream.next_event(timeout=2.0)
        self.assertEqual((first.seq, second.seq), (1, 3))
        self.assertEqual(first.data(), b"a")
        self.assertEqual(second.meta["index"], 2)
        self.assertEqual(stream.stats["gaps"], 1)
        with self.assertRaises(VbotError) as ctx:
            stream.next_event(timeout=0.1)
        self.assertIs(ctx.exception.code, Code.AGENT_TIMEOUT)

    def test_close_sends_stop_and_fails_stream(self):
        session, transport = support.make_session(respond=_stream_ok_only)
        self.addCleanup(session.close)
        stream = session.stream("stream.echo")
        stream.close()
        self.assertTrue(any(msg.get("op") == "stream.stop" for msg in transport.written))
        with self.assertRaises(VbotError) as ctx:
            stream.next_event(timeout=0.2)
        self.assertIs(ctx.exception.code, Code.AGENT_DISCONNECTED)

    def test_context_manager_closes(self):
        session, _transport = support.make_session(respond=_stream_ok_only)
        self.addCleanup(session.close)
        with session.stream("stream.echo") as stream:
            pass
        with self.assertRaises(VbotError):
            stream.next_event(timeout=0.2)


class LifecycleTests(unittest.TestCase):
    def test_close_sends_shutdown_and_is_idempotent(self):
        session, transport = support.make_session()
        session.close()
        session.close()
        self.assertTrue(any(msg.get("op") == "shutdown" for msg in transport.written))
        self.assertTrue(transport.closed)

    def test_call_after_close_fails(self):
        session, _transport = support.make_session()
        session.close()
        with self.assertRaises(VbotError) as ctx:
            session.call("battery.read")
        self.assertIs(ctx.exception.code, Code.AGENT_DISCONNECTED)


if __name__ == "__main__":
    unittest.main()
