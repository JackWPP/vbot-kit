"""实机集成测试：默认跳过，只有显式提供设备地址时才运行。

运行方式（L1 只读，必须先确认目标设备身份与版本）::

    export VBOT_INTEGRATION_HOST='vbot@192.168.126.2'
    cd packages/vbotkit && python3 -m unittest discover -s tests -p 'test_l1_smoke.py' -v

这些测试**不会**做任何写入或运动。不要把它们接进 CI。
"""

from __future__ import annotations

import os
import sys
import unittest
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from vbotkit import connect
from vbotkit.errors import VbotError

HOST = os.environ.get("VBOT_INTEGRATION_HOST", "").strip()
SKIP_REASON = "未设置 VBOT_INTEGRATION_HOST；实机测试默认跳过"


@unittest.skipUnless(HOST, SKIP_REASON)
class L1SmokeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.session = connect(HOST, handshake_timeout=40.0, call_timeout=15.0)
        cls.addClassCleanup(cls.session.close)

    def test_agent_handshake(self):
        hello = self.session.hello
        self.assertTrue(hello.agent)
        self.assertEqual(hello.proto, 1)

    def test_device_info_reports_application_version(self):
        result = self.session.call("device.info", timeout=30.0)
        raw = result.get("application_version_raw")
        self.assertTrue(raw, "设备没有返回 /ota_version，先确认真实目标")
        self.assertIn("application_version_supported", result)
        print("\n应用版本: {}（受支持={}）".format(raw, result.get("application_version_supported")))

    def test_battery_read(self):
        result = self.session.call("battery.read")
        soc = result["battery"]["soc_percent"]
        self.assertGreaterEqual(soc, 0)
        self.assertLessEqual(soc, 100)

    def test_status_snapshot(self):
        result = self.session.call("status.subscribe")
        self.assertIn("posture_name", result["status"])

    def test_capability_mismatch_is_explicit(self):
        caps = {item["name"] for item in self.session.hello.caps.values()}
        self.assertIn("ping", caps)

    def test_motion_requires_authorization(self):
        if any(c in self.session.hello.caps for c in ("motion.stand",)):
            with self.assertRaises(VbotError):
                self.session.call("motion.stand")


if __name__ == "__main__":
    unittest.main()
