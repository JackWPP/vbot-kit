"""demo 脚本的离线冒烟测试：只跑不连设备的路径。"""

from __future__ import annotations

import json
import subprocess
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
FOLLOW = REPO_ROOT / "apps" / "follow-demo" / "follow_demo.py"
PATROL = REPO_ROOT / "apps" / "patrol-demo" / "patrol_demo.py"
ROUTE = REPO_ROOT / "apps" / "patrol-demo" / "route.example.json"
MAPPING = REPO_ROOT / "apps" / "mapping-demo" / "mapping_demo.py"


def run(script: Path, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(script), *args],
        capture_output=True,
        text=True,
        timeout=60,
    )


class FollowDemoTests(unittest.TestCase):
    def test_simulate_mode_is_labelled_and_exits_zero(self):
        completed = run(FOLLOW, "--simulate")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("SIMULATION", completed.stdout)
        payload = json.loads(completed.stdout[completed.stdout.index("{"):])
        self.assertTrue(payload["simulation"])
        self.assertTrue(payload["trace"])

    def test_live_mode_requires_motion_authorization(self):
        completed = run(FOLLOW, "--host", "vbot@192.0.2.1")
        self.assertEqual(completed.returncode, 10, completed.stderr)
        self.assertIn("L3", completed.stderr)

    def test_requires_host_or_simulate(self):
        completed = run(FOLLOW)
        self.assertEqual(completed.returncode, 2)

    def test_simulate_detour_stays_offline_and_passes(self):
        completed = run(FOLLOW, "--simulate-detour", "--host", "vbot@192.0.2.1")
        self.assertEqual(completed.returncode, 0, completed.stderr + completed.stdout)
        self.assertIn("SIMULATION", completed.stdout)
        payload = json.loads(completed.stdout[completed.stdout.index("{"):])
        self.assertTrue(payload["simulation"])
        self.assertTrue(payload["not_a_device_reading"])
        self.assertTrue(payload["ok"], payload.get("failures"))
        by_label = {item["label"]: item for item in payload["episodes"]}
        self.assertGreater(
            by_label["pallet_no_detour"]["final_tag_distance"],
            by_label["pallet_detour"]["final_tag_distance"],
        )
        self.assertFalse(by_label["pallet_detour"]["entered_obstacle"])
        self.assertGreater(by_label["pallet_detour"]["detour_commands"], 0)
        self.assertEqual(by_label["corridor_t0"]["detour_commands"], 0)
        self.assertEqual(by_label["pallet_detour"]["velocity_commands"], 0)

    def test_simulate_detour_does_not_replace_motion_gate(self):
        completed = run(FOLLOW, "--host", "vbot@192.0.2.1")
        self.assertEqual(completed.returncode, 10, completed.stderr)
        self.assertIn("L3", completed.stderr)


class MappingDemoTests(unittest.TestCase):
    def test_status_requires_host(self):
        completed = run(MAPPING, "status")
        self.assertEqual(completed.returncode, 2)

    def test_mode_change_requires_allow_write(self):
        completed = run(MAPPING, "--host", "vbot@192.0.2.1", "save", "--map-name", "factory_a")
        self.assertEqual(completed.returncode, 10)

    def test_bad_map_name_rejected_before_device(self):
        completed = run(MAPPING, "--host", "vbot@192.0.2.1", "--allow-write", "save", "--map-name", "bad name")
        self.assertEqual(completed.returncode, 12)

    def test_load_requires_map_name(self):
        completed = run(MAPPING, "--host", "vbot@192.0.2.1", "--allow-write", "load")
        self.assertNotEqual(completed.returncode, 0)


class MappingDescribeTests(unittest.TestCase):
    """设备端 slam.status 的枚举是 {"value","name"}，describe 不能直接拿 dict 做 key。"""

    def test_describe_accepts_device_enum_views(self):
        import importlib.util

        spec = importlib.util.spec_from_file_location("mapping_demo", MAPPING)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        snapshot = {
            "status": {
                "operation_mode": {"value": 2, "name": "MAPPING"},
                "odom_status": {"value": 2, "name": "TRACKING"},
                "map_status": {"value": 1, "name": "MAPPING"},
                "loc_status": {"value": 0, "name": "UNKNOWN"},
                "current_map_name": "",
                "num_keyframes": 12,
            },
            "localization_ready": False,
            "age_ms": 3,
            "warnings": [],
        }
        described = module.describe(snapshot)
        self.assertEqual(described["operation_mode"], "MAPPING")
        self.assertEqual(described["map_status"], "MAPPING")
        self.assertEqual(described["loc_status"], "UNKNOWN")
        self.assertEqual(described["num_keyframes"], 12)
        self.assertFalse(described["localization_ready"])

    def test_describe_tolerates_plain_ints(self):
        import importlib.util

        spec = importlib.util.spec_from_file_location("mapping_demo", MAPPING)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        described = module.describe({"status": {"operation_mode": 3}, "localization_ready": True})
        self.assertEqual(described["operation_mode"], "LOCALIZATION")
        self.assertTrue(described["localization_ready"])


class PatrolDemoTests(unittest.TestCase):
    def test_check_route_offline(self):
        completed = run(PATROL, "--check-route", str(ROUTE))
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("路线校验通过", completed.stdout)

    def test_invalid_route_rejected(self):
        completed = run(PATROL, "--check-route", str(REPO_ROOT / "AGENTS.md"))
        self.assertEqual(completed.returncode, 12, completed.stderr)

    def test_live_mode_requires_authorization(self):
        completed = run(PATROL, "--host", "vbot@192.0.2.1", "--route", str(ROUTE))
        self.assertEqual(completed.returncode, 10, completed.stderr)


if __name__ == "__main__":
    unittest.main()
