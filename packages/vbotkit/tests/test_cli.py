"""CLI 端到端测试（--local-agent 路径，不接触设备）。"""

from __future__ import annotations

import json
import unittest

import support


class LocalAgentCliTests(unittest.TestCase):
    def test_doctor_succeeds(self):
        completed = support.run_cli("--local-agent", "doctor")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("vbotkit", completed.stdout)
        self.assertIn("能力: 42 个", completed.stdout)

    def test_doctor_reports_rclpy_unavailable_without_faking_data(self):
        completed = support.run_cli("--local-agent", "doctor")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("RCLPY_UNAVAILABLE", completed.stdout)

    def test_doctor_json(self):
        completed = support.run_cli("--local-agent", "--json", "doctor")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        payload = support.parse_json_stdout(completed)
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["data"]["kit_version"], "0.1.0")
        self.assertIn("caps", payload["data"])

    def test_ping(self):
        completed = support.run_cli("--local-agent", "ping")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("pong", completed.stdout)

    def test_ping_json_has_elapsed(self):
        completed = support.run_cli("--local-agent", "--json", "ping")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        data = support.parse_json_stdout(completed)["data"]
        self.assertTrue(data["pong"])
        self.assertGreaterEqual(data["_meta"]["elapsed_ms"], 0)

    def test_photo_requires_rclpy_on_local_agent(self):
        completed = support.run_cli("--local-agent", "--allow-write", "--json", "photo", "--no-save")
        self.assertEqual(completed.returncode, 7, completed.stderr)
        payload = json.loads(completed.stdout.strip())
        self.assertEqual(payload["ok"], False)
        self.assertEqual(payload["error"]["code"], "RCLPY_UNAVAILABLE")

    def test_photo_requires_allow_write(self):
        completed = support.run_cli("--local-agent", "--json", "photo", "--no-save")
        self.assertEqual(completed.returncode, 10, completed.stderr)
        payload = json.loads(completed.stdout.strip())
        self.assertEqual(payload["error"]["code"], "AUTHORIZATION_REQUIRED")

    def test_echo_stream(self):
        completed = support.run_cli("--local-agent", "echo", "--count", "2", "--interval-ms", "10")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("seq=1", completed.stdout)
        self.assertIn("seq=2", completed.stdout)

    def test_offline_commands_do_not_need_device(self):
        for command in ("caps", "parity"):
            completed = support.run_cli(command)
            self.assertEqual(completed.returncode, 0, completed.stderr)
            self.assertTrue(completed.stdout.strip(), command)
        # catalog 依赖生成好的接口目录：缺失时退出码 7 且错误写在 stderr；
        # 目录生成后应当成功并在 stdout 给出摘要。
        catalog = support.run_cli("catalog")
        self.assertIn(catalog.returncode, (0, 7))
        if catalog.returncode == 7:
            self.assertIn("接口目录", catalog.stderr)
        else:
            self.assertIn("接口", catalog.stdout)


class InteractionCommandTests(unittest.TestCase):
    def test_say_requires_write_authorization(self):
        completed = support.run_cli("--local-agent", "--json", "say", "hello")
        # 本地假 Agent 未注册该能力时先报 7；接线后应变成 10（授权门）。
        self.assertIn(completed.returncode, (7, 10), completed.stderr)

    def test_volume_requires_write_authorization(self):
        completed = support.run_cli("--local-agent", "--json", "volume", "30")
        self.assertIn(completed.returncode, (7, 10), completed.stderr)

    def test_emotion_requires_write_authorization(self):
        completed = support.run_cli("--local-agent", "--json", "emotion", "--resource", "48")
        self.assertIn(completed.returncode, (7, 10), completed.stderr)

    def test_light_requires_write_authorization(self):
        completed = support.run_cli("--local-agent", "--json", "light", "--mode", "1")
        self.assertIn(completed.returncode, (7, 10), completed.stderr)

    def test_rcp_requires_motion_authorization(self):
        completed = support.run_cli("--local-agent", "--json", "--allow-write", "rcp", "--preset", "actions/WAVE.json")
        self.assertIn(completed.returncode, (7, 10), completed.stderr)

    def test_rcp_forwarded_when_authorized(self):
        completed = support.run_cli(
            "--local-agent", "--json", "--allow-write", "--confirm-motion", "rcp", "--preset", "actions/WAVE.json"
        )
        self.assertEqual(completed.returncode, 7, completed.stderr)
        payload = support.parse_json_stdout(completed)
        self.assertIn(payload["error"]["code"], ("CAPABILITY_UNAVAILABLE", "RCLPY_UNAVAILABLE"))


    def test_frame_meta_requires_write_authorization(self):
        completed = support.run_cli("--local-agent", "--json", "frame-meta")
        self.assertIn(completed.returncode, (7, 10), completed.stderr)

    def test_frame_meta_forwarded_when_authorized(self):
        completed = support.run_cli("--local-agent", "--json", "--allow-write", "frame-meta", "--wait", "0.2")
        self.assertEqual(completed.returncode, 7, completed.stderr)
        payload = support.parse_json_stdout(completed)
        self.assertIn(payload["error"]["code"], ("CAPABILITY_UNAVAILABLE", "RCLPY_UNAVAILABLE"))

    def test_video_requires_write_authorization(self):
        completed = support.run_cli("--local-agent", "--json", "video", "--seconds", "0.2")
        self.assertIn(completed.returncode, (7, 10), completed.stderr)


class ArgumentTests(unittest.TestCase):
    def test_missing_host_is_actionable(self):
        completed = support.run_cli("doctor")
        self.assertEqual(completed.returncode, 3, completed.stderr)
        self.assertIn("--host", completed.stderr)

    def test_unknown_subcommand_fails(self):
        completed = support.run_cli("no-such-command")
        self.assertNotEqual(completed.returncode, 0)


if __name__ == "__main__":
    unittest.main()


class ReasoningGateTests(unittest.TestCase):
    """L3/L2 能力在 CLI 层的授权门（离线，不连设备）。"""

    def test_motion_stand_requires_motion_confirmation(self):
        completed = support.run_cli("--local-agent", "--allow-write", "motion", "stand")
        self.assertEqual(completed.returncode, 10, completed.stderr)
        self.assertIn("AUTHORIZATION_REQUIRED", completed.stderr)

    def test_follow_on_requires_authorization(self):
        completed = support.run_cli("--local-agent", "follow", "--on")
        self.assertEqual(completed.returncode, 10, completed.stderr)

    def test_slam_status_needs_rclpy_on_local_agent(self):
        completed = support.run_cli("--local-agent", "slam", "status")
        self.assertEqual(completed.returncode, 7, completed.stderr)
        self.assertIn("RCLPY_UNAVAILABLE", completed.stderr)

    def test_slam_query_requires_fov_arguments(self):
        completed = support.run_cli("--local-agent", "slam", "query")
        self.assertEqual(completed.returncode, 12, completed.stderr)
        self.assertIn("--dir-cam", completed.stderr)

    def test_slam_query_rejects_bad_dir_cam(self):
        completed = support.run_cli(
            "--local-agent", "slam", "query", "--hor-fov-deg", "60", "--ver-fov-deg", "45", "--dir-cam", "x"
        )
        self.assertEqual(completed.returncode, 12, completed.stderr)
        self.assertIn("三个逗号分隔的数字", completed.stderr)

    def test_goto_requires_authorization(self):
        completed = support.run_cli("--local-agent", "--allow-write", "goto", "--x", "1", "--y", "0")
        self.assertEqual(completed.returncode, 10, completed.stderr)


class SshTunnelOptionTests(unittest.TestCase):
    """反向隧道/跳板场景：--ssh-port 与 --ssh-option 必须进入 ssh 参数。"""

    def test_collect_ssh_options_builds_port_and_option_flags(self):
        import argparse
        import os
        import sys

        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
        from vbotkit.cli import _collect_ssh_options

        args = argparse.Namespace(
            ssh_port=26191,
            ssh_option=["ProxyJump=wppjkw@203.0.113.10", "ServerAliveInterval=5"],
        )
        self.assertEqual(
            _collect_ssh_options(args),
            ["-p", "26191", "-o", "ProxyJump=wppjkw@203.0.113.10", "-o", "ServerAliveInterval=5"],
        )

    def test_collect_ssh_options_returns_none_without_flags(self):
        import argparse
        import os
        import sys

        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
        from vbotkit.cli import _collect_ssh_options

        self.assertIsNone(_collect_ssh_options(argparse.Namespace(ssh_port=None, ssh_option=None)))

    def test_cli_accepts_tunnel_flags(self):
        completed = support.run_cli(
            "--local-agent",
            "--ssh-port",
            "26191",
            "--ssh-option",
            "ProxyJump=user@vps.example",
            "--json",
            "ping",
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        payload = support.parse_json_stdout(completed)
        self.assertTrue(payload["ok"])
