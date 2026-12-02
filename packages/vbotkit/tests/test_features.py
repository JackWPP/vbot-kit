"""Agent 只读能力（``vbotkit.device.features``）的离线测试。

用假 ROS 后端返回构造好的样本，验证：
- 字段解析与单位换算；
- 缺失 / 非数值 / NaN 一律报错，不用默认值顶替；
- 版本比较以 ``~`` 之前的应用标识为准；
- 单项失败不伪造成功项。
"""

from __future__ import annotations

import math
import unittest

from vbotkit.device import agent as agent_mod
from vbotkit.device import features
from vbotkit.errors import Code, VbotError


class FakeRos:
    """实现 RosSession 的两个方法，记录调用。"""

    def __init__(self, samples=None, responses=None, errors=None):
        self.samples = samples or {}
        self.responses = responses or {}
        self.errors = errors or {}
        self.sample_calls = []
        self.service_calls = []

    def wait_sample(self, topic, type_str, qos, timeout):
        self.sample_calls.append((topic, type_str, qos, timeout))
        if topic in self.errors:
            raise self.errors[topic]
        payload, age_ms = self.samples[topic]
        return {"sample": payload, "age_ms": age_ms}

    def call(self, name, type_str, fields, timeout):
        self.service_calls.append((name, type_str, fields, timeout))
        if name in self.errors:
            raise self.errors[name]
        return self.responses[name]


def _bms(**overrides):
    sample = {
        "soc_percent": 42.0,
        "voltage_mv": 23800,
        "current_ma": -1200,
        "soh_percent": 99.0,
        "charge_state": 2,
        "is_charger_connected": True,
        "temperatures_c": [31.5, 32.0] + [0.0] * 14,
    }
    sample.update(overrides)
    return sample


def _locomotion(**overrides):
    sample = {
        "header": {"stamp": {"sec": 1764550000, "nanosec": 500}},
        "posture": 1,
        "motion": 0,
        "current_action": "FIXED_STAND",
        "source": "fsm",
        "stamp_ns": 1764550000500,
    }
    sample.update(overrides)
    return sample


def _firmware(versions):
    return {"success": True, "message": "", "versions": versions}


class BatteryReadTests(unittest.TestCase):
    def test_ok(self):
        ros = FakeRos(samples={"/bms_state": (_bms(), 120)})
        result = features.battery_read(ros, {"timeout_ms": 1500})
        self.assertEqual(result["age_ms"], 120)
        battery = result["battery"]
        self.assertEqual(battery["soc_percent"], 42.0)
        self.assertEqual(battery["voltage_v"], 23.8)
        self.assertEqual(battery["current_ma"], -1200)
        self.assertEqual(battery["charge_state_name"], "CHARGING")
        self.assertTrue(battery["is_charger_connected"])
        topic, type_str, qos, timeout = ros.sample_calls[0]
        self.assertEqual(topic, "/bms_state")
        self.assertEqual(type_str, "lowlevel_msg/msg/BmsState")
        self.assertEqual(qos["durability"], "transient_local")
        self.assertAlmostEqual(timeout, 1.5)

    def test_zero_percent_is_valid(self):
        ros = FakeRos(samples={"/bms_state": (_bms(soc_percent=0.0), 0)})
        result = features.battery_read(ros)
        self.assertEqual(result["battery"]["soc_percent"], 0.0)

    def test_missing_field_is_error(self):
        sample = _bms()
        del sample["voltage_mv"]
        ros = FakeRos(samples={"/bms_state": (sample, 0)})
        with self.assertRaises(VbotError) as ctx:
            features.battery_read(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("voltage_mv", ctx.exception.message)

    def test_nan_is_error(self):
        ros = FakeRos(samples={"/bms_state": (_bms(soc_percent=float("nan")), 0)})
        with self.assertRaises(VbotError):
            features.battery_read(ros)

    def test_out_of_range_soc_is_error(self):
        ros = FakeRos(samples={"/bms_state": (_bms(soc_percent=101.5), 0)})
        with self.assertRaises(VbotError) as ctx:
            features.battery_read(ros)
        self.assertIn("超出", ctx.exception.message)

    def test_missing_sample_raises_original_error(self):
        ros = FakeRos(errors={"/bms_state": VbotError(Code.AGENT_TIMEOUT, "超时", stage="call")})
        with self.assertRaises(VbotError):
            features.battery_read(ros)


class StatusSnapshotTests(unittest.TestCase):
    def test_ok(self):
        ros = FakeRos(samples={"/locomotion/status": (_locomotion(), 42)})
        result = features.status_snapshot(ros)
        status = result["status"]
        self.assertEqual(status["posture_name"], "STANDING")
        self.assertEqual(status["motion_name"], "IDLE")
        self.assertEqual(status["current_action"], "FIXED_STAND")
        self.assertEqual(status["stamp_ns"], 1764550000500)
        self.assertEqual(status["header_stamp_ns"], 1764550000 * 1_000_000_000 + 500)
        self.assertEqual(result["age_ms"], 42)

    def test_unknown_enum_stays_none(self):
        sample = _locomotion(posture=9, motion=None)
        sample["header"] = {}
        ros = FakeRos(samples={"/locomotion/status": (sample, 0)})
        result = features.status_snapshot(ros)
        self.assertIsNone(result["status"]["posture_name"])
        self.assertIsNone(result["status"]["motion_name"])
        self.assertIsNone(result["status"]["header_stamp_ns"])


class DeviceInfoTests(unittest.TestCase):
    def _ros(self, version="V1.6.0-17~2026-11-01T00:00:00", firmware_ok=True):
        responses = {}
        for key, route in features.FIRMWARE_ROUTES.items():
            if firmware_ok:
                responses[route["name"]] = _firmware(
                    [{"name": key, "sw_version": "1.0.{}".format(route["device_type"])}]
                )
            else:
                responses[route["name"]] = {"success": False, "message": "没有设备", "versions": []}
        return FakeRos(
            samples={"/ota_version": ({"data": version}, 30)},
            responses=responses,
        )

    def test_supported_version(self):
        ros = self._ros()
        result = features.device_info(ros, {"timeout_ms": 1000}, read_text=lambda path: "1.6.0-image")
        self.assertEqual(result["application_version"], "V1.6.0-17")
        self.assertEqual(result["application_version_raw"], "V1.6.0-17~2026-11-01T00:00:00")
        self.assertTrue(result["application_version_supported"])
        self.assertEqual(result["system_image"], "1.6.0-image")
        self.assertEqual(len(ros.service_calls), 4)
        self.assertEqual(ros.service_calls[0][2], {"target_device_type": 0})
        self.assertEqual(result["errors"], {})

    def test_unsupported_version_is_reported_not_raised(self):
        ros = self._ros(version="V1.5.9-3")
        result = features.device_info(ros, {}, read_text=lambda path: None)
        self.assertFalse(result["application_version_supported"])
        self.assertIn("system_image", result["errors"])

    def test_skips_firmware_when_disabled(self):
        ros = self._ros()
        result = features.device_info(ros, {"firmware": False}, read_text=lambda path: "x")
        self.assertEqual(ros.service_calls, [])
        self.assertEqual(result["firmware"], {})

    def test_firmware_failures_are_collected(self):
        ros = self._ros(firmware_ok=False)
        result = features.device_info(ros, {}, read_text=lambda path: "x")
        self.assertEqual(result["application_version"], "V1.6.0-17")
        self.assertEqual(sorted(result["errors"]), sorted(
            "firmware.{}".format(key) for key in features.FIRMWARE_ROUTES
        ))

    def test_total_failure_raises(self):
        ros = FakeRos(
            errors={
                "/ota_version": VbotError(Code.AGENT_TIMEOUT, "没有样本", stage="call"),
                "/firmware_version/motor": VbotError(Code.AGENT_TIMEOUT, "服务不可达", stage="call"),
                "/firmware_version/servo": VbotError(Code.AGENT_TIMEOUT, "服务不可达", stage="call"),
                "/firmware_version/lidar": VbotError(Code.AGENT_TIMEOUT, "服务不可达", stage="call"),
                "/firmware_version/uwb": VbotError(Code.AGENT_TIMEOUT, "服务不可达", stage="call"),
            }
        )
        with self.assertRaises(VbotError) as ctx:
            features.device_info(ros, {}, read_text=lambda path: None)
        self.assertIs(ctx.exception.code, Code.CAPABILITY_UNAVAILABLE)
        self.assertIn("errors", ctx.exception.detail)


class VersionParsingTests(unittest.TestCase):
    def test_split(self):
        self.assertEqual(
            features.split_application_version("V1.6.0-17~2026-11-01"), "V1.6.0-17"
        )
        self.assertEqual(features.split_application_version("V1.6.0-15"), "V1.6.0-15")
        self.assertIsNone(features.split_application_version(""))
        self.assertIsNone(features.split_application_version(None))


class AgentWiringTests(unittest.TestCase):
    def test_registers_readonly_capabilities(self):
        runtime = agent_mod.build_runtime(ros=FakeRos())
        names = {row["name"] for row in runtime.registered()}
        for name in ("battery.read", "status.subscribe", "device.info", "ping", "stream.echo"):
            self.assertIn(name, names)

    def test_caps_list_count(self):
        runtime = agent_mod.build_runtime(ros=FakeRos())
        self.assertEqual(len(runtime.registered()), 42)


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
