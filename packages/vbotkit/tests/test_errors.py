"""错误模型与退出码测试。"""

from __future__ import annotations

import unittest

import support  # noqa: F401

from vbotkit.errors import EXIT_CODES, Code, Stage, VbotError, exit_code_for


class ErrorRoundTripTests(unittest.TestCase):
    def test_to_dict_and_back(self):
        original = VbotError(
            Code.SERVICE_TIMEOUT,
            "跟随服务 5 秒内未受理",
            stage=Stage.SERVICE_CALL,
            hint="确认设备空闲且没有其他控制方",
            retryable=True,
            detail={"req_id": "r-9"},
        )
        restored = VbotError.from_message(original.to_dict())
        self.assertIs(restored.code, Code.SERVICE_TIMEOUT)
        self.assertIs(restored.stage, Stage.SERVICE_CALL)
        self.assertEqual(restored.message, original.message)
        self.assertTrue(restored.retryable)
        self.assertEqual(restored.detail, {"req_id": "r-9"})

    def test_unknown_code_falls_back_to_internal(self):
        restored = VbotError.from_message({"code": "NOT_A_REAL_CODE", "message": "x"})
        self.assertIs(restored.code, Code.INTERNAL)
        self.assertIs(restored.stage, Stage.SERVICE_CALL)

    def test_str_contains_stage_code_and_hint(self):
        text = str(
            VbotError(
                Code.AUTHORIZATION_REQUIRED,
                "需要授权",
                stage=Stage.AUTHORIZATION,
                hint="加 --allow-write",
            )
        )
        self.assertIn("authorization", text)
        self.assertIn("AUTHORIZATION_REQUIRED", text)
        self.assertIn("--allow-write", text)

    def test_empty_message_gets_default(self):
        restored = VbotError.from_message({})
        self.assertTrue(restored.message)

    def test_non_dict_detail_is_dropped(self):
        restored = VbotError.from_message({"code": "INTERNAL", "detail": "oops"})
        self.assertEqual(restored.detail, {})


class ExitCodeTests(unittest.TestCase):
    def test_every_mapped_code(self):
        for code, expected in EXIT_CODES.items():
            err = VbotError(code, "x")
            self.assertEqual(exit_code_for(err), expected, code)
        self.assertEqual(EXIT_CODES[Code.AGENT_TIMEOUT], 124)

    def test_success_cases_round_trip_through_dict(self):
        for code, expected in EXIT_CODES.items():
            err = VbotError(code, "x", stage=Stage.SERVICE_CALL)
            self.assertEqual(exit_code_for(VbotError.from_message(err.to_dict())), expected, code)

    def test_plain_exception_is_1(self):
        self.assertEqual(exit_code_for(RuntimeError("boom")), 1)

    def test_unmapped_code_is_1(self):
        class FakeCode(str):
            pass

        err = VbotError(Code.INTERNAL, "x")
        err.code = FakeCode("SOMETHING_NEW")
        self.assertEqual(exit_code_for(err), 1)


if __name__ == "__main__":
    unittest.main()
