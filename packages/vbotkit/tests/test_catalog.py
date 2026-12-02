"""接口目录读取与覆盖校验的离线测试（目录由 build_catalog.py 生成）。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import support  # noqa: F401,E402  (确保 src 在 sys.path)

from vbotkit.catalog import Catalog  # noqa: E402


class CatalogLoadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog.load()

    def test_catalog_exists_and_has_versions(self):
        self.assertIsNotNone(self.catalog, "接口目录缺失：先运行 tools/vbotkit/build_catalog.py")
        meta = self.catalog.meta
        self.assertEqual(meta["reference"]["branch"], "release/V1.6.0")
        self.assertEqual(meta["target_robot"]["robot_type"], "foot_quadruped")
        self.assertIn("V1.6.0-17", meta["target_robot"]["supported_application_versions"])

    def test_counts_match_routes(self):
        summary = self.catalog.summary()
        self.assertEqual(summary["routes"], 74)
        self.assertEqual(summary["by_kind"], {"topic": 48, "service": 25, "action": 1})
        self.assertEqual(self.catalog.limits["max_service_in_flight"], 8)

    def test_lookup_by_aorta_key_and_ros_name(self):
        by_key = self.catalog.get("/bms_state")
        by_ros = self.catalog.binding("/bms_state")
        self.assertIsNotNone(by_key)
        self.assertEqual(by_key["access_level"], "L1")
        binding = by_ros["binding"]
        self.assertEqual(binding["ros"]["type"], "lowlevel_msg/msg/BmsState")
        self.assertEqual(binding["qos"]["durability"], "transient_local")
        self.assertEqual(binding["qos"]["depth"], 1)

    def test_lookup_by_derived_ros_binding(self):
        route = self.catalog.get("/vel_cmd")
        self.assertIsNotNone(route, "ROS 派生绑定 /vel_cmd 应能反查到 Aorta 路由")
        self.assertEqual(route["aorta_key"], "/locomotion/velocity_command")

    def test_enum_registry_has_follow_mode(self):
        values = self.catalog.enum_values("aorta.follow.common.FollowMode")
        self.assertEqual(values["FOLLOWING"], 1)
        self.assertEqual(values["NAV_TO_POINT"], 3)
        self.assertEqual(values["ACCOMPANY"], 8)

    def test_service_qos_limits_present(self):
        entry = self.catalog.binding("/firmware_version/motor")
        binding = entry["binding"]
        limits = binding.get("limits") or {}
        self.assertEqual(limits.get("max_request_bytes"), 1048576)
        self.assertEqual(limits.get("service_timeout_ms"), 5000)


class CapabilityCoverageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog.load()
        if cls.catalog is None:
            raise unittest.SkipTest("接口目录未生成")

    def test_every_capability_route_exists(self):
        problems = self.catalog.capabilities_check()
        self.assertEqual(problems, [], "能力引用了目录里不存在的接口")

    def test_capability_levels_match_catalog(self):
        self.assertEqual(self.catalog.level_mismatches(), [])

    def test_catalog_cli_offline(self):
        completed = support.run_cli("catalog")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("74 条", completed.stdout)
        self.assertIn("能力覆盖检查: 通过", completed.stdout)


if __name__ == "__main__":
    unittest.main()
