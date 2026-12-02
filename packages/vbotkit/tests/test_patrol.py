"""巡检执行器的离线测试：假 device 只记录调用，不伪造传感器数据。"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from vbotkit.errors import Code, Stage, VbotError  # noqa: E402
from vbotkit.patrol import (  # noqa: E402
    PatrolRunner,
    RouteError,
    load_route,
    validate_route,
)


class FakeCamera:
    def __init__(self, fail: bool = False):
        self.calls = []
        self.fail = fail

    def photo(self, **kwargs):
        self.calls.append(kwargs)
        if self.fail:
            raise VbotError(Code.RCLPY_UNAVAILABLE, "设备端 rclpy 不可用", stage=Stage.DEVICE_ENV)
        return {"photo": {"width": 64, "height": 48}, "path": str(Path(kwargs["save_to"]) / "photo_x.jpg")}


class FakeDevice:
    def __init__(self, *, fail_at=(), camera=None):
        self.calls = []
        self.fail_at = set(fail_at)
        self.camera = camera or FakeCamera()

    def go_to(self, x, y, **kwargs):
        self.calls.append((x, y, kwargs))
        if len(self.calls) in self.fail_at:
            raise VbotError(Code.SERVICE_REJECTED, "导航未受理", stage=Stage.SERVICE_CALL)
        return {"follow": {"accepted": True}, "completion": "action_continues"}


def route(*waypoints, map_name="factory_a"):
    return {
        "name": "factory-a-patrol",
        "map_name": map_name,
        "waypoints": list(waypoints),
    }


class RouteValidationTests(unittest.TestCase):
    def test_valid_route(self):
        parsed = validate_route(
            route(
                {"name": "gate", "x": 1.0, "y": 2.0, "yaw": 0.5, "photo": True},
                {"name": "dock", "x": -1.0, "y": 0.0},
            )
        )
        self.assertEqual(parsed.map_name, "factory_a")
        self.assertEqual([wp.name for wp in parsed.waypoints], ["gate", "dock"])
        self.assertEqual(parsed.waypoints[0].yaw, 0.5)

    def test_missing_map_name_rejected(self):
        with self.assertRaises(RouteError) as raised:
            validate_route({"waypoints": [{"name": "a", "x": 1, "y": 2}]})
        self.assertIn("map_name", str(raised.exception))

    def test_duplicate_names_rejected(self):
        with self.assertRaises(RouteError) as raised:
            validate_route(route({"name": "a", "x": 1, "y": 2}, {"name": "a", "x": 3, "y": 4}))
        self.assertIn("重复", str(raised.exception))

    def test_non_numeric_and_nonfinite_rejected(self):
        for bad in ("1.0", None, float("nan"), float("inf")):
            with self.assertRaises(RouteError):
                validate_route(route({"name": "a", "x": bad, "y": 2}))

    def test_photo_type_and_negative_dwell_rejected(self):
        with self.assertRaises(RouteError):
            validate_route(route({"name": "a", "x": 1, "y": 2, "photo": "yes"}))
        with self.assertRaises(RouteError):
            validate_route(route({"name": "a", "x": 1, "y": 2, "dwell_s": -1}))

    def test_load_route_from_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "route.json"
            path.write_text(json.dumps(route({"name": "a", "x": 1, "y": 2})), encoding="utf-8")
            parsed = load_route(str(path))
            self.assertEqual(len(parsed.waypoints), 1)

    def test_load_missing_file(self):
        with self.assertRaises(RouteError):
            load_route("/nonexistent/route.json")


class PatrolRunnerTests(unittest.TestCase):
    def _runner(self, device, parsed, **kwargs):
        return PatrolRunner(device, parsed, sleep=lambda _s: None, clock=lambda: 100.0, **kwargs)

    def test_commanded_status_never_claims_arrival(self):
        device = FakeDevice()
        parsed = validate_route(route({"name": "gate", "x": 1, "y": 2, "yaw": 0.5}))
        result = self._runner(device, parsed).run()

        record = result.waypoints[0]
        self.assertEqual(record["status"], "commanded")
        self.assertEqual(record["completion"], "commanded_only")
        self.assertIn("没有到达终态", record["note"])
        self.assertEqual(device.calls, [(1.0, 2.0, {"yaw": 0.5})])
        self.assertEqual(result.summary()["commanded"], 1)

    def test_failure_is_recorded_and_two_consecutive_abort(self):
        device = FakeDevice(fail_at=(1, 2))
        parsed = validate_route(
            route(
                {"name": "a", "x": 1, "y": 0},
                {"name": "b", "x": 2, "y": 0},
                {"name": "c", "x": 3, "y": 0},
            )
        )
        result = self._runner(device, parsed).run()

        self.assertEqual([item["status"] for item in result.waypoints], ["failed", "failed"])
        self.assertIn("连续 2 个点位失败", result.aborted_reason or "")
        self.assertEqual(result.summary()["total"], 3)

    def test_success_resets_consecutive_failure_counter(self):
        device = FakeDevice(fail_at=(1,))
        parsed = validate_route(
            route(
                {"name": "a", "x": 1, "y": 0},
                {"name": "b", "x": 2, "y": 0},
                {"name": "c", "x": 3, "y": 0},
            )
        )
        result = self._runner(device, parsed).run()
        self.assertEqual([item["status"] for item in result.waypoints], ["failed", "commanded", "commanded"])
        self.assertIsNone(result.aborted_reason)

    def test_photo_captured_and_failure_does_not_hide(self):
        camera = FakeCamera()
        device = FakeDevice(camera=camera)
        parsed = validate_route(route({"name": "gate", "x": 1, "y": 2, "photo": True}))
        result = self._runner(device, parsed, outdir="/tmp/patrol-test").run()
        self.assertIsNotNone(result.waypoints[0]["photo_path"])
        self.assertEqual(camera.calls[0]["save_to"], "/tmp/patrol-test/gate")

        failing = FakeDevice(camera=FakeCamera(fail=True))
        result = self._runner(failing, parsed, outdir="/tmp/patrol-test").run()
        self.assertIsNone(result.waypoints[0]["photo_path"])
        self.assertEqual(result.waypoints[0]["photo_error"]["stage"], Stage.DEVICE_ENV)

    def test_report_json_is_written(self):
        device = FakeDevice()
        parsed = validate_route(route({"name": "gate", "x": 1, "y": 2}))
        with tempfile.TemporaryDirectory() as tmp:
            result = self._runner(device, parsed).run()
            path = result.write(str(Path(tmp) / "reports" / "patrol.json"))
            payload = json.loads(Path(path).read_text(encoding="utf-8"))
        self.assertEqual(payload["summary"]["commanded"], 1)
        self.assertEqual(payload["route"]["map_name"], "factory_a")


if __name__ == "__main__":
    unittest.main()
