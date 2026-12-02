"""能力注册表测试：名称是公共契约，级别决定授权。"""

from __future__ import annotations

import unittest

import support  # noqa: F401

from vbotkit import capabilities as caps
from vbotkit.parity import PARITY, STATUS_LABELS, summary


class CapabilityRegistryTests(unittest.TestCase):
    def test_names_unique(self):
        names = [item.name for item in caps.CAPABILITIES]
        self.assertEqual(len(names), len(set(names)))

    def test_levels_are_valid(self):
        for item in caps.CAPABILITIES:
            self.assertIn(item.level, ("L0", "L1", "L2", "L3"), item.name)

    def test_implemented_only_self_check(self):
        implemented = sorted(item.name for item in caps.implemented())
        self.assertEqual(
            implemented,
            [
                "agent.info",
                "audio.asr",
                "audio.events",
                "audio.speak",
                "audio.volume",
                "battery.read",
                "camera.frame_meta",
                "camera.photo",
                "camera.stream",
                "caps.list",
                "device.info",
                "follow.precheck",
                "follow.set",
                "motion.head",
                "motion.lie_down",
                "motion.precheck",
                "motion.safe_stop",
                "motion.stand",
                "motion.velocity",
                "motion.wake",
                "nav.go_to",
                "perception.detections",
                "perception.poses",
                "ping",
                "rcp.run",
                "slam.load_map",
                "slam.map_tile",
                "slam.query_map",
                "slam.save_map",
                "slam.set_mode",
                "slam.status",
                "status.subscribe",
                "stream.echo",
                "system.display_images",
                "system.display_status",
                "system.emotion",
                "system.emotions",
                "system.light",
                "system.light_gradient",
                "system.light_status",
                "uwb.ranging",
                "uwb.state",
            ],
        )
        # L0 自检能力不依赖 rclpy；其余已实现能力依赖 rclpy；
        # L3 已实现能力必须带 safety 元数据（decisions.md B7），且 completion 必填。
        for item in caps.implemented():
            if item.level == "L0":
                self.assertFalse(item.requires_rclpy, item.name)
            else:
                self.assertTrue(item.requires_rclpy, item.name)
            if item.level == "L3":
                self.assertIsNotNone(item.safety, item.name)
                self.assertIn("completion", item.safety, item.name)
                self.assertIn(
                    item.safety["completion"],
                    ("observation_only", "commanded_only", "action_continues", "completed_signal"),
                    item.name,
                )

    def test_ros_capabilities_require_rclpy(self):
        for name in ("camera.photo", "motion.stand", "follow.set", "slam.set_mode"):
            spec = caps.get(name)
            self.assertIsNotNone(spec, name)
            self.assertTrue(spec.requires_rclpy, name)

    def test_motion_capabilities_are_l3(self):
        for name in ("motion.stand", "motion.velocity", "follow.set", "rcp.run", "nav.go_to"):
            self.assertEqual(caps.level_of(name), "L3", name)
            self.assertTrue(caps.get(name).needs_authorization, name)

    def test_l2_requires_authorization_but_not_motion(self):
        spec = caps.get("camera.photo")
        self.assertEqual(spec.level, "L2")
        self.assertTrue(spec.needs_authorization)
        self.assertFalse(spec.is_motion)

    def test_at_most_filters_levels(self):
        names = {item.name for item in caps.at_most("L1")}
        self.assertIn("battery.read", names)
        self.assertNotIn("camera.photo", names)
        self.assertNotIn("motion.stand", names)

    def test_unknown_lookup(self):
        self.assertIsNone(caps.get("not.a.capability"))
        self.assertIsNone(caps.level_of("not.a.capability"))

    def test_routes_declared_for_device_capabilities(self):
        for item in caps.CAPABILITIES:
            if item.requires_rclpy:
                self.assertTrue(item.routes, item.name)
                for route in item.routes:
                    self.assertTrue(route.startswith("/"), (item.name, route))


class ParityTableTests(unittest.TestCase):
    def test_statuses_are_known(self):
        for item in PARITY:
            self.assertIn(item["status"], STATUS_LABELS, item["id"])

    def test_ids_unique(self):
        ids = [item["id"] for item in PARITY]
        self.assertEqual(len(ids), len(set(ids)))

    def test_capability_names_exist(self):
        for item in PARITY:
            if item["capability"]:
                self.assertIsNotNone(caps.get(item["capability"]), (item["id"], item["capability"]))

    def test_app_only_has_no_capability(self):
        for item in PARITY:
            if item["status"] == "app_only":
                self.assertIsNone(item["capability"], item["id"])

    def test_summary_covers_all(self):
        counts = summary()
        self.assertEqual(sum(counts.values()), len(PARITY))
        self.assertGreater(counts.get("implemented", 0), 0)


if __name__ == "__main__":
    unittest.main()


class SafetyDriftTests(unittest.TestCase):
    """能力元数据里的安全约束必须与设备端实现常量一致（防止两处漂移）。"""

    def test_velocity_safety_matches_motion_module(self):
        from vbotkit.device import motion

        safety = caps.get("motion.velocity").safety
        self.assertEqual(safety["deadman_ms"], motion.SAFETY["deadman_ms"])
        self.assertEqual(safety["heartbeat_ms"], motion.SAFETY["heartbeat_ms"])
        self.assertTrue(safety["zero_on_exit"])
        self.assertEqual(safety["limits"]["linear_x"], motion.MAX_LINEAR_MPS)
        self.assertEqual(safety["limits"]["linear_y"], motion.MAX_LINEAR_MPS)
        self.assertEqual(safety["limits"]["angular_z"], motion.MAX_ANGULAR_RPS)
        self.assertEqual(safety["limits"]["rate_hz"], 20)
