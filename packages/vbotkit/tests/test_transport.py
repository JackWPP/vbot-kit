"""传输层测试：ssh 参数、远程命令、有界行读写。"""

from __future__ import annotations

import os
import shlex
import sys
import unittest
from unittest import mock

import support  # noqa: F401

from vbotkit.errors import Code, VbotError
from vbotkit.transport import (
    DEVICE_ENV_BLOCK,
    MAX_ARG_CHARS,
    ProcessTransport,
    chunk_text,
    local_python_argv,
    payload_fits,
    remote_agent_command,
    ssh_argv,
)


class SshArgvTests(unittest.TestCase):
    def test_default_is_key_based_and_verifies_host_key(self):
        argv = ssh_argv("vbot@192.0.2.10", "echo hi")
        self.assertEqual(argv[0], "ssh")
        joined = " ".join(argv)
        self.assertIn("StrictHostKeyChecking=yes", joined)
        self.assertIn("BatchMode=yes", joined)
        self.assertIn("ConnectTimeout=10", joined)
        self.assertEqual(argv[-2:], ["vbot@192.0.2.10", "echo hi"])

    def test_never_offers_to_disable_host_key_check(self):
        joined = " ".join(ssh_argv("vbot@host", "cmd"))
        self.assertNotIn("StrictHostKeyChecking=no", joined)

    def test_allow_password_drops_batch_mode(self):
        argv = ssh_argv("vbot@host", "cmd", allow_password=True)
        self.assertNotIn("BatchMode=yes", argv)

    def test_identity_file(self):
        argv = ssh_argv("vbot@host", "cmd", identity_file="/tmp/id_ed25519")
        joined = " ".join(argv)
        self.assertIn("IdentitiesOnly=yes", joined)
        self.assertIn("/tmp/id_ed25519", argv)

    def test_extra_options_cannot_relax_host_key_check(self):
        argv = ssh_argv("vbot@host", "cmd", extra_options=["-o", "StrictHostKeyChecking=no"])
        # ssh 对多数 -o 取第一个值；我们的选项必须排在调用方之前。
        self.assertLess(
            argv.index("StrictHostKeyChecking=yes"),
            argv.index("StrictHostKeyChecking=no"),
        )

    def test_password_env_without_sshpass(self):
        env = {"VBOT_SSH_PASSWORD": "secret"}
        with mock.patch.dict(os.environ, env, clear=False), mock.patch("shutil.which", return_value=None):
            with self.assertRaises(VbotError) as ctx:
                ssh_argv("vbot@host", "cmd")
        self.assertIs(ctx.exception.code, Code.SSH_AUTH_FAILED)
        self.assertIn("sshpass", ctx.exception.hint)

    def test_password_env_with_sshpass(self):
        env = {"VBOT_SSH_PASSWORD": "secret"}
        with mock.patch.dict(os.environ, env, clear=False), mock.patch(
            "shutil.which", return_value="/opt/homebrew/bin/sshpass"
        ):
            argv = ssh_argv("vbot@host", "cmd")
        self.assertEqual(argv[0], "/opt/homebrew/bin/sshpass")
        self.assertIn("-e", argv)
        self.assertIn("PreferredAuthentications=password", argv)
        self.assertEqual(argv[-2:], ["vbot@host", "cmd"])
        self.assertNotIn("secret", " ".join(argv), "密码不能出现在 argv 里")


class RemoteCommandTests(unittest.TestCase):
    def test_env_block_order(self):
        block = DEVICE_ENV_BLOCK
        self.assertIn("ZENOH_SESSION_CONFIG_URI", block)
        self.assertLess(block.index("humble/setup.bash"), block.index("local_setup.bash"))
        self.assertLess(block.index("local_setup.bash"), block.index("RMW_IMPLEMENTATION"))
        self.assertIn("ROS_LOCALHOST_ONLY=1", block)
        self.assertIn("ROS_DOMAIN_ID=178", block)

    def test_command_has_set_plus_u_and_exec(self):
        cmd = remote_agent_command("QUJD")
        lines = [line for line in cmd.splitlines() if line.strip()]
        self.assertTrue(lines[0].startswith("set +u"))
        self.assertIn("exec python3 -c ", cmd)
        self.assertNotIn("set -u", cmd)

    def test_env_exports_are_quoted(self):
        cmd = remote_agent_command("QUJD", env={"VBOT_TEST_FLAG": "a b"})
        self.assertIn("export VBOT_TEST_FLAG='a b'", cmd)

    def test_large_payload_is_chunked_into_multiple_argv(self):
        payload = "A" * (MAX_ARG_CHARS + 25)
        cmd = remote_agent_command(payload)
        exec_part = cmd.split("exec ", 1)[1]
        tokens = shlex.split(exec_part)
        self.assertEqual(tokens[:3], ["python3", "-c", tokens[2]])
        self.assertEqual(len(tokens), 3 + 2, "载荷应被拆成两个 argv 分片")
        self.assertEqual(tokens[3], "A" * MAX_ARG_CHARS)
        self.assertEqual(tokens[4], "A" * 25)

    def test_chunk_text(self):
        self.assertEqual(chunk_text("abcdef", 4), ["abcd", "ef"])
        self.assertEqual(chunk_text("", 4), [""])
        with self.assertRaises(ValueError):
            chunk_text("abc", 0)

    def test_payload_fits(self):
        self.assertTrue(payload_fits("QUJD"))
        self.assertFalse(payload_fits("A" * 130000))

    def test_local_python_argv(self):
        argv = local_python_argv("vbotkit.device.agent")
        self.assertEqual(argv[0], sys.executable)
        self.assertEqual(argv[1:], ["-u", "-m", "vbotkit.device.agent"])


class ProcessTransportTests(unittest.TestCase):
    def _echo_argv(self):
        program = (
            "import sys\n"
            "for line in sys.stdin:\n"
            "    sys.stdout.write(line.upper())\n"
        )
        return [sys.executable, "-u", "-c", program]

    def test_read_write_roundtrip(self):
        transport = ProcessTransport(self._echo_argv(), name="echo")
        transport.start()
        try:
            transport.write_line(b"hello vbotkit\n")
            self.assertEqual(transport.read_line(timeout=5.0), b"HELLO VBOTKIT\n")
        finally:
            transport.close(grace=1.0)
        self.assertEqual(transport.stderr_tail(), [])

    def test_read_timeout_is_bounded(self):
        transport = ProcessTransport(self._echo_argv(), name="echo")
        transport.start()
        try:
            with self.assertRaises(VbotError) as ctx:
                transport.read_line(timeout=0.05)
            self.assertIs(ctx.exception.code, Code.AGENT_TIMEOUT)
        finally:
            transport.close(grace=1.0)

    def test_eof_returns_none(self):
        transport = ProcessTransport([sys.executable, "-u", "-c", "pass"], name="exit")
        transport.start()
        try:
            self.assertIsNone(transport.read_line(timeout=5.0))
        finally:
            transport.close(grace=1.0)

    def test_missing_executable(self):
        transport = ProcessTransport(["/nonexistent/binary"], name="missing")
        with self.assertRaises(VbotError) as ctx:
            transport.start()
        self.assertIs(ctx.exception.code, Code.SSH_UNREACHABLE)


if __name__ == "__main__":
    unittest.main()
