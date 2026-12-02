"""``vbotkit.device.ros`` 的纯离线测试。

不导入 rclpy：只测与设备无关的转换、QoS 规整与请求构造。
"""

from __future__ import annotations

import math
import unittest

from vbotkit.device import ros as ros_mod
from vbotkit.errors import Code, VbotError


class FakeMessage:
    """模拟 rosidl 消息：字段在实例属性上，并提供自省方法。"""

    def __init__(self, **fields):
        for key, value in fields.items():
            object.__setattr__(self, key, value)

    def get_fields_and_field_types(self):
        return {name: "unknown" for name in vars(self)}


class FakeRequest:
    def __init__(self):
        self.target_device_type = 0
        self.ids = []


class SplitTypeTests(unittest.TestCase):
    def test_msg_and_srv(self):
        self.assertEqual(
            ros_mod.split_type("lowlevel_msg/msg/BmsState"),
            ("lowlevel_msg", "msg", "BmsState"),
        )
        self.assertEqual(
            ros_mod.split_type("firmware_version_msgs/srv/GetFirmwareVersion"),
            ("firmware_version_msgs", "srv", "GetFirmwareVersion"),
        )

    def test_rejects_malformed(self):
        for bad in ("", "BmsState", "a/b", "a/topic/B", "a/msg/B/c"):
            with self.assertRaises(VbotError) as ctx:
                ros_mod.split_type(bad)
            self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)


class NormaliseQosTests(unittest.TestCase):
    def test_defaults(self):
        self.assertEqual(
            ros_mod.normalise_qos(None),
            {
                "reliability": "reliable",
                "durability": "volatile",
                "history": "keep_last",
                "depth": 10,
            },
        )

    def test_routes_fragment(self):
        self.assertEqual(
            ros_mod.normalise_qos(
                {
                    "reliability": "best_effort",
                    "durability": "transient_local",
                    "history": "keep_all",
                    "depth": 1,
                }
            ),
            {
                "reliability": "best_effort",
                "durability": "transient_local",
                "history": "keep_all",
                "depth": 1,
            },
        )

    def test_rejects_unknown_values(self):
        for spec in (
            {"reliability": "sometimes"},
            {"durability": "persistent"},
            {"history": "keep_some"},
            {"depth": 0},
            {"depth": "3"},
        ):
            with self.assertRaises(VbotError) as ctx:
                ros_mod.normalise_qos(spec)
            self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)


class ToJsonableTests(unittest.TestCase):
    def test_scalars_and_strings(self):
        self.assertEqual(ros_mod.to_jsonable(True), True)
        self.assertEqual(ros_mod.to_jsonable(7), 7)
        self.assertEqual(ros_mod.to_jsonable(1.5), 1.5)
        self.assertEqual(ros_mod.to_jsonable("ok"), "ok")
        self.assertIsNone(ros_mod.to_jsonable(None))

    def test_nan_and_inf_are_marked_not_cleaned(self):
        self.assertEqual(ros_mod.to_jsonable(float("nan")), {"nonfinite": "nan"})
        self.assertEqual(ros_mod.to_jsonable(math.inf), {"nonfinite": "inf"})

    def test_bytes_become_length_summary(self):
        self.assertEqual(ros_mod.to_jsonable(b"\xff\xd8abc"), {"bytes_len": 5})

    def test_nested_message(self):
        message = FakeMessage(header={"stamp": 1}, posture=1, name="stand")
        self.assertEqual(
            ros_mod.to_jsonable(message),
            {"header": {"stamp": 1}, "posture": 1, "name": "stand"},
        )

    def test_arrays_are_truncated_with_marker(self):
        values = list(range(ros_mod.MAX_ARRAY_ITEMS + 5))
        converted = ros_mod.to_jsonable(values)
        self.assertEqual(len(converted), ros_mod.MAX_ARRAY_ITEMS + 1)
        self.assertEqual(converted[-1], {"truncated": 5})
        self.assertEqual(converted[0], 0)

    def test_depth_guard(self):
        deep = FakeMessage(level=1)
        current = deep
        for _ in range(ros_mod.MAX_DEPTH + 2):
            child = FakeMessage(level=1)
            current.child = child
            current = child
        converted = ros_mod.to_jsonable(deep)
        text = repr(converted)
        self.assertIn("max-depth", text)


class BuildRequestTests(unittest.TestCase):
    def test_sets_known_fields(self):
        request = ros_mod.build_request(FakeRequest, {"target_device_type": 2})
        self.assertEqual(request.target_device_type, 2)

    def test_unknown_field_is_error(self):
        with self.assertRaises(VbotError) as ctx:
            ros_mod.build_request(FakeRequest, {"target": 2})
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_empty_fields(self):
        request = ros_mod.build_request(FakeRequest, None)
        self.assertEqual(request.target_device_type, 0)


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
