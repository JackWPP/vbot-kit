"""跟随 / 导航 / UWB 能力（``vbotkit.device.follow``）的离线测试。

用假 ROS 后端返回构造好的样本与响应，验证：

- 话题名 / 消息类型 / QoS 与 ``schemas/ros2/routes.json`` 一致
  （``/uwb/ranging`` 的 ROS 话题名是 ``/uwb/data``）；
- 字段缺失、非数值、NaN/Inf、未知枚举不填默认值、不用 0 冒充测量；
- 服务响应里的 status/message/error_code/warning 原样暴露，
  ``error_code`` 非 0 即 ``SERVICE_REJECTED`` 且不重试；
- 完成度语义（decisions.md B6）：只读 ``observation_only``、停止 ``commanded_only``、
  持续执行 ``action_continues``；
- 只读预检不调用任何服务；导航严格先取路径再下发 NAV_TO_POINT 全局坐标。

全部测试不连接设备、不 import rclpy。
"""

from __future__ import annotations

import unittest

import support  # noqa: F401  # 把 packages/vbotkit/src 放进 sys.path

from vbotkit.device import follow
from vbotkit.errors import Code, Stage, VbotError


class FakeRos:
    """最小 ros 后端：只实现 ``wait_sample`` / ``call`` 两个方法。"""

    def __init__(self, samples=None, responses=None, errors=None):
        #: topic -> 样本；也接受 ``(样本, age_ms)`` 元组来伪造年龄
        self.samples = dict(samples or {})
        #: 服务名 -> 响应 dict
        self.responses = dict(responses or {})
        #: topic 或服务名 -> 要抛出的 VbotError
        self.errors = dict(errors or {})
        self.sample_calls = []
        self.service_calls = []
        #: 顺序日志，用于验证"先取路径、再下发导航"
        self.calls = []

    def wait_sample(self, topic, type_str, qos, timeout):
        self.sample_calls.append((topic, type_str, qos, timeout))
        self.calls.append(("sample", topic))
        if topic in self.errors:
            raise self.errors[topic]
        if topic not in self.samples:
            raise AssertionError("测试没有为 {!r} 准备样本".format(topic))
        payload = self.samples[topic]
        if isinstance(payload, tuple) and len(payload) == 2:
            sample, age_ms = payload
        else:
            sample, age_ms = payload, 0
        return {"sample": sample, "age_ms": age_ms}

    def call(self, name, type_str, fields=None, timeout=5.0):
        self.service_calls.append((name, type_str, dict(fields or {}), timeout))
        self.calls.append(("service", name))
        if name in self.errors:
            raise self.errors[name]
        if name not in self.responses:
            raise AssertionError("测试没有为服务 {!r} 准备响应".format(name))
        return self.responses[name]


# ---------------------------------------------------------------------------
# 夹具（字段与 schemas/ros2 的 msg/srv 一致）
# ---------------------------------------------------------------------------


def uwb_state_sample(state=2, mode=0, battery=87):
    return {
        "state": state,
        "mode": mode,
        "battery_percentage": battery,
        "preamble_code": 9,
        "tag_mac_addr": [0xE2, 0x22, 0xF2, 0x80, 0x18, 0x40],
        "rssi_dbm": -61,
        "angle_offset": 1.5,
        "is_charging": False,
    }


def uwb_ranging_sample(stamp_sec=12, stamp_nanosec=345_000_000):
    return {
        "header": {
            "stamp": {"sec": stamp_sec, "nanosec": stamp_nanosec},
            "frame_id": "uwb_tag",
        },
        "rssi_len": 2,
        "pitch": -3.5,
        "angle": 27.25,
        "distance": 2.4,
        "rssi": [-58, -61],
        "angle_filtered": 26.75,
        "distance_filtered": 2.35,
        "pos_confidence": 92,
        "has_living_body": True,
        "has_head_touch": False,
    }


def status_sample(posture=1, motion=0):
    return {"posture": posture, "motion": motion}


def path_response(points=None, success=True, message=""):
    if points is None:
        points = [
            {"x": 0.0, "y": 0.0, "z": 0.0},
            {"x": 1.5, "y": 0.0, "z": 0.0},
            {"x": 3.0, "y": 0.5, "z": 0.0},
        ]
    return {
        "success": success,
        "message": message,
        "header": {"stamp": {"sec": 100, "nanosec": 0}, "frame_id": "head"},
        "path_points": points,
    }


def follow_accepted(**extra):
    response = {"success": True, "message": "", "error_code": 0}
    response.update(extra)
    return response


FOLLOW = follow.ROUTE_CONTROL_FOLLOWING["name"]
PATH_SERVICE = follow.ROUTE_GET_PATH_TO_TARGET["name"]


class UwbStateTests(unittest.TestCase):
    def test_route_and_fields(self):
        ros = FakeRos(samples={"/uwb/state": (uwb_state_sample(), 12)})
        result = follow.uwb_state(ros)
        topic, type_str, qos, timeout = ros.sample_calls[0]
        self.assertEqual(topic, "/uwb/state")
        self.assertEqual(type_str, "uwb_msgs/msg/Status")
        self.assertEqual(qos["reliability"], "reliable")
        self.assertEqual(qos["durability"], "transient_local")
        self.assertEqual(qos["depth"], 1)
        self.assertEqual(timeout, 5.0)
        state = result["uwb_state"]
        self.assertEqual(state["state"], 2)
        self.assertEqual(state["state_name"], "RANGING")
        self.assertEqual(state["mode"], 0)
        self.assertEqual(state["mode_name"], "BLE")
        self.assertEqual(state["battery_percentage"], 87)
        self.assertFalse(state["is_charging"])
        self.assertEqual(state["tag_mac"], "e2:22:f2:80:18:40")
        self.assertEqual(result["age_ms"], 12)
        self.assertEqual(result["completion"], "observation_only")
        self.assertFalse(result["source_time_known"])

    def test_missing_field_is_error_not_default(self):
        sample = uwb_state_sample()
        del sample["rssi_dbm"]
        ros = FakeRos(samples={"/uwb/state": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_state(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("rssi_dbm", ctx.exception.message)

    def test_battery_out_of_range(self):
        ros = FakeRos(samples={"/uwb/state": uwb_state_sample(battery=120)})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_state(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("battery_percentage", ctx.exception.message)

    def test_nonfinite_angle_offset(self):
        sample = uwb_state_sample()
        sample["angle_offset"] = {"nonfinite": "nan"}
        ros = FakeRos(samples={"/uwb/state": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_state(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("nan", ctx.exception.message)

    def test_unknown_state_value_keeps_raw_and_no_name(self):
        ros = FakeRos(samples={"/uwb/state": uwb_state_sample(state=7)})
        state = follow.uwb_state(ros)["uwb_state"]
        self.assertEqual(state["state"], 7)
        self.assertIsNone(state["state_name"])

    def test_tag_mac_wrong_length(self):
        sample = uwb_state_sample()
        sample["tag_mac_addr"] = [1, 2, 3]
        ros = FakeRos(samples={"/uwb/state": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_state(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("tag_mac_addr", ctx.exception.message)

    def test_bool_is_not_int(self):
        sample = uwb_state_sample()
        sample["state"] = True
        ros = FakeRos(samples={"/uwb/state": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_state(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_charging_must_be_bool(self):
        sample = uwb_state_sample()
        sample["is_charging"] = 1
        ros = FakeRos(samples={"/uwb/state": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_state(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("is_charging", ctx.exception.message)

    def test_timeout_argument_is_used(self):
        ros = FakeRos(samples={"/uwb/state": uwb_state_sample()})
        follow.uwb_state(ros, {"timeout_ms": 1200})
        self.assertEqual(ros.sample_calls[0][3], 1.2)

    def test_timeout_out_of_range(self):
        ros = FakeRos(samples={"/uwb/state": uwb_state_sample()})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_state(ros, {"timeout_ms": 50})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)


class UwbRangingTests(unittest.TestCase):
    def test_ros_topic_is_uwb_data(self):
        ros = FakeRos(samples={"/uwb/data": (uwb_ranging_sample(), 40)})
        result = follow.uwb_ranging(ros)
        topic, type_str, qos, _timeout = ros.sample_calls[0]
        # routes.json:1327/1334：Aorta 键 /uwb/ranging，ROS 话题是 /uwb/data。
        self.assertEqual(topic, "/uwb/data")
        self.assertEqual(type_str, "uwb_location/msg/UWB")
        self.assertEqual(qos["reliability"], "best_effort")
        self.assertEqual(qos["durability"], "volatile")
        self.assertEqual(qos["depth"], 5)
        ranging = result["uwb_ranging"]
        self.assertEqual(ranging["distance_m"], 2.4)
        self.assertEqual(ranging["distance_filtered_m"], 2.35)
        self.assertEqual(ranging["angle_deg"], 27.25)
        self.assertEqual(ranging["angle_filtered_deg"], 26.75)
        self.assertEqual(ranging["pitch_deg"], -3.5)
        self.assertEqual(ranging["rssi"], [-58, -61])
        self.assertEqual(ranging["rssi_len"], 2)
        self.assertEqual(ranging["pos_confidence"], 92)
        self.assertTrue(ranging["has_living_body"])
        self.assertFalse(ranging["has_head_touch"])
        self.assertEqual(ranging["header_stamp_ns"], 12 * 10**9 + 345_000_000)
        self.assertTrue(ranging["source_time_known"])
        self.assertEqual(result["age_ms"], 40)
        self.assertEqual(result["completion"], "observation_only")

    def test_zero_stamp_means_source_time_unknown(self):
        ros = FakeRos(samples={"/uwb/data": uwb_ranging_sample(0, 0)})
        result = follow.uwb_ranging(ros)
        self.assertEqual(result["uwb_ranging"]["header_stamp_ns"], 0)
        self.assertFalse(result["uwb_ranging"]["source_time_known"])
        self.assertFalse(result["source_time_known"])

    def test_missing_header(self):
        sample = uwb_ranging_sample()
        del sample["header"]
        ros = FakeRos(samples={"/uwb/data": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_ranging(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("header", ctx.exception.message)

    def test_nonfinite_distance(self):
        sample = uwb_ranging_sample()
        sample["distance"] = {"nonfinite": "inf"}
        ros = FakeRos(samples={"/uwb/data": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_ranging(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_missing_distance_is_error(self):
        sample = uwb_ranging_sample()
        del sample["distance"]
        ros = FakeRos(samples={"/uwb/data": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_ranging(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("distance", ctx.exception.message)

    def test_pos_confidence_out_of_range(self):
        sample = uwb_ranging_sample()
        sample["pos_confidence"] = 101
        ros = FakeRos(samples={"/uwb/data": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_ranging(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_rssi_out_of_int8(self):
        sample = uwb_ranging_sample()
        sample["rssi"] = [-58, -200]
        ros = FakeRos(samples={"/uwb/data": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_ranging(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("rssi", ctx.exception.message)

    def test_living_body_flag_required(self):
        sample = uwb_ranging_sample()
        del sample["has_living_body"]
        ros = FakeRos(samples={"/uwb/data": sample})
        with self.assertRaises(VbotError) as ctx:
            follow.uwb_ranging(ros)
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_truncated_rssi_marker_stops_without_error(self):
        sample = uwb_ranging_sample()
        sample["rssi"] = [-58, {"truncated": 40}]
        ros = FakeRos(samples={"/uwb/data": sample})
        self.assertEqual(follow.uwb_ranging(ros)["uwb_ranging"]["rssi"], [-58])


class FollowPrecheckTests(unittest.TestCase):
    def _ros(self, status_age=100, uwb_age=200, status=None, uwb=None, extra=None, errors=None):
        samples = {
            "/locomotion/status": (status or status_sample(), status_age),
            "/uwb/state": (uwb or uwb_state_sample(), uwb_age),
        }
        samples.update(extra or {})
        return FakeRos(samples=samples, errors=errors)

    def test_ready_when_status_fresh_and_tag_connected(self):
        ros = self._ros(uwb=uwb_state_sample(state=1))
        result = follow.follow_precheck(ros)
        precheck = result["precheck"]
        self.assertTrue(precheck["ready"], precheck)
        self.assertTrue(precheck["checks"]["status_fresh"]["ok"])
        self.assertTrue(precheck["checks"]["posture_standing"]["ok"])
        self.assertTrue(precheck["checks"]["motion_idle"]["ok"])
        self.assertTrue(precheck["checks"]["tag_connected"]["ok"])
        self.assertEqual(result["status"]["posture_name"], "STANDING")
        self.assertEqual(result["status"]["motion_name"], "IDLE")
        self.assertEqual(result["uwb_state"]["state_name"], "CONNECTED")
        self.assertEqual(result["completion"], "observation_only")
        # 只读预检：一个服务都不能调。
        self.assertEqual(ros.service_calls, [])

    def test_connected_is_not_blocking_but_advisory(self):
        ros = self._ros(uwb=uwb_state_sample(state=1))
        precheck = follow.follow_precheck(ros)["precheck"]
        self.assertTrue(precheck["ready"])
        self.assertTrue(
            any("CONNECTED" in item for item in precheck["advisories"]),
            precheck["advisories"],
        )

    def test_not_ready_when_lying(self):
        ros = self._ros(status=status_sample(posture=2))
        precheck = follow.follow_precheck(ros)["precheck"]
        self.assertFalse(precheck["ready"])
        self.assertFalse(precheck["checks"]["posture_standing"]["ok"])
        self.assertTrue(precheck["checks"]["status_fresh"]["ok"])

    def test_not_ready_when_status_stale(self):
        ros = self._ros(status_age=4000)
        precheck = follow.follow_precheck(ros)["precheck"]
        self.assertFalse(precheck["ready"])
        self.assertFalse(precheck["checks"]["status_fresh"]["ok"])
        self.assertIn("4000", precheck["checks"]["status_fresh"]["detail"])

    def test_not_ready_when_tag_idle(self):
        ros = self._ros(uwb=uwb_state_sample(state=0))
        precheck = follow.follow_precheck(ros)["precheck"]
        self.assertFalse(precheck["ready"])
        self.assertFalse(precheck["checks"]["tag_connected"]["ok"])

    def test_missing_status_sample_is_recorded_not_faked(self):
        ros = self._ros(
            errors={
                "/locomotion/status": VbotError(
                    Code.AGENT_TIMEOUT, "在 5.0s 内未收到 /locomotion/status 的样本"
                )
            }
        )
        result = follow.follow_precheck(ros)
        precheck = result["precheck"]
        self.assertFalse(precheck["ready"])
        self.assertIn("status", precheck["errors"])
        self.assertFalse(precheck["checks"]["posture_standing"]["ok"])
        self.assertFalse(precheck["checks"]["motion_idle"]["ok"])
        self.assertIsNone(result["status"])

    def test_status_backend_error_is_recorded(self):
        ros = FakeRos(
            samples={"/uwb/state": (uwb_state_sample(), 100)},
            errors={
                "/locomotion/status": VbotError(
                    Code.AGENT_TIMEOUT, "在 5.0s 内未收到 /locomotion/status 的样本"
                )
            },
        )
        result = follow.follow_precheck(ros)
        self.assertFalse(result["precheck"]["ready"])
        self.assertIn("AGENT_TIMEOUT", result["precheck"]["errors"]["status"])
        self.assertIsNone(result["status"])

    def test_missing_posture_field_recorded(self):
        ros = self._ros(status={"motion": 0})
        precheck = follow.follow_precheck(ros)["precheck"]
        self.assertIn("posture", precheck["errors"])
        self.assertFalse(precheck["checks"]["posture_standing"]["ok"])
        self.assertFalse(precheck["ready"])

    def test_ranging_optional_and_fresh(self):
        ros = self._ros(extra={"/uwb/data": (uwb_ranging_sample(), 100)})
        precheck = follow.follow_precheck(ros, {"ranging": True})["precheck"]
        self.assertIn("ranging_stream_fresh", precheck["checks"])
        self.assertTrue(precheck["checks"]["ranging_stream_fresh"]["ok"])
        self.assertEqual(precheck["thresholds_ms"]["uwb_ranging_age_ms"], 1000)
        self.assertEqual(ros.sample_calls[-1][0], "/uwb/data")

    def test_ranging_stale_or_stamp_zero(self):
        ros = self._ros(extra={"/uwb/data": (uwb_ranging_sample(), 1500)})
        precheck = follow.follow_precheck(ros, {"ranging": True})["precheck"]
        self.assertFalse(precheck["checks"]["ranging_stream_fresh"]["ok"])

        ros_zero = self._ros(extra={"/uwb/data": (uwb_ranging_sample(0, 0), 100)})
        precheck_zero = follow.follow_precheck(ros_zero, {"ranging": True})["precheck"]
        self.assertFalse(precheck_zero["checks"]["ranging_stream_fresh"]["ok"])
        self.assertTrue(
            any("header.stamp" in item for item in precheck_zero["advisories"])
        )

    def test_threshold_override(self):
        ros = self._ros(status_age=100)
        precheck = follow.follow_precheck(ros, {"status_max_age_ms": 200})["precheck"]
        self.assertTrue(precheck["checks"]["status_fresh"]["ok"])
        self.assertEqual(precheck["thresholds_ms"]["status_age_ms"], 200)

    def test_threshold_out_of_range(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_precheck(ros, {"status_max_age_ms": 50})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)

    def test_ranging_defaults_off(self):
        ros = self._ros()
        follow.follow_precheck(ros)
        topics = [call[0] for call in ros.sample_calls]
        self.assertNotIn("/uwb/data", topics)


class FollowSetTests(unittest.TestCase):
    def _ros(self, response=None, errors=None):
        return FakeRos(
            responses={FOLLOW: response if response is not None else follow_accepted()},
            errors=errors,
        )

    def test_on_following_request_shape(self):
        ros = self._ros()
        result = follow.follow_set(ros, {"target_state": 1})
        name, type_str, fields, timeout = ros.service_calls[0]
        self.assertEqual(name, "/function/following")
        self.assertEqual(type_str, "function_msgs/srv/ControlFollowing")
        self.assertEqual(timeout, 8.0)  # bridge 5000 ms + 余量
        self.assertEqual(
            sorted(fields),
            sorted(
                [
                    "target_state",
                    "mode",
                    "req_id",
                    "pre_check",
                    "x",
                    "y",
                    "yaw",
                    "goal_frame",
                    "stop_distance",
                    "max_xvel",
                    "prompt",
                ]
            ),
        )
        self.assertEqual(fields["target_state"], 1)
        self.assertEqual(fields["mode"], 1)  # quickstart 实机路径：ON 用 FOLLOWING
        self.assertEqual(fields["pre_check"], False)
        self.assertEqual(fields["x"], 0.0)
        self.assertEqual(fields["y"], 0.0)
        self.assertEqual(fields["yaw"], 0.0)
        self.assertEqual(fields["goal_frame"], "")
        self.assertEqual(fields["stop_distance"], 0.0)
        self.assertEqual(fields["max_xvel"], 0.0)
        self.assertEqual(fields["prompt"], "")
        self.assertTrue(fields["req_id"].startswith("vbotkit-follow-on-"))

        self.assertEqual(result["follow"]["request"], fields)
        self.assertTrue(result["follow"]["accepted"])
        self.assertEqual(result["follow"]["mode_name"], "FOLLOWING")
        self.assertEqual(result["follow"]["target_state_name"], "ON")
        response = result["follow"]["response"]
        self.assertTrue(response["success"])
        self.assertEqual(response["status"], 0)
        self.assertEqual(response["status_name"], "SUCCESS")
        self.assertEqual(response["status_source"], "derived_from_success")
        self.assertEqual(response["error_code"], 0)
        self.assertIsNone(response["warning"])
        self.assertFalse(response["warning_supported"])
        self.assertEqual(result["completion"], "action_continues")
        self.assertIn("不表示", result["completion_note"])

    def test_req_id_passthrough(self):
        ros = self._ros()
        result = follow.follow_set(ros, {"target_state": 1, "req_id": "ui-42"})
        self.assertEqual(ros.service_calls[0][2]["req_id"], "ui-42")
        self.assertEqual(result["follow"]["req_id"], "ui-42")

    def test_off_is_commanded_only(self):
        ros = self._ros()
        result = follow.follow_set(ros, {"target_state": 0})
        fields = ros.service_calls[0][2]
        self.assertEqual(fields["target_state"], 0)
        self.assertTrue(fields["req_id"].startswith("vbotkit-follow-off-"))
        self.assertEqual(result["completion"], "commanded_only")
        self.assertIn("现场确认", result["completion_note"])
        self.assertTrue(any("OFF" in item for item in result["notes"]))

    def test_off_rejects_stop_distance(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 0, "stop_distance": 0.5})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        self.assertEqual(ros.service_calls, [])

    def test_explicit_stop_mode(self):
        ros = self._ros()
        result = follow.follow_set(ros, {"target_state": 0, "mode": 0})
        self.assertEqual(ros.service_calls[0][2]["mode"], 0)
        self.assertEqual(result["follow"]["mode_name"], "STOP")
        self.assertEqual(result["completion"], "commanded_only")

    def test_on_with_stop_mode_is_rejected(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1, "mode": 0})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        self.assertEqual(ros.service_calls, [])

    def test_precheck_is_observation_only(self):
        ros = self._ros()
        result = follow.follow_set(ros, {"target_state": 1, "pre_check": True})
        self.assertTrue(ros.service_calls[0][2]["pre_check"])
        self.assertEqual(result["completion"], "observation_only")
        self.assertIn("准备/检查", result["completion_note"])

    def test_precheck_with_off_is_rejected(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 0, "pre_check": True})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        self.assertEqual(ros.service_calls, [])

    def test_error_code_nonzero_is_service_rejected(self):
        ros = self._ros(response={"success": True, "message": "not ready", "error_code": 7})
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1})
        exc = ctx.exception
        self.assertIs(exc.code, Code.SERVICE_REJECTED)
        self.assertIs(exc.stage, Stage.SERVICE_CALL)
        self.assertFalse(exc.retryable)
        self.assertIn("error_code=7", exc.message)
        self.assertIn("not ready", exc.message)
        self.assertEqual(exc.detail["response"]["error_code"], 7)
        self.assertEqual(exc.detail["request"]["target_state"], 1)
        # 不重试：只发过一次请求。
        self.assertEqual(len(ros.service_calls), 1)

    def test_success_false_is_service_rejected(self):
        ros = self._ros(response={"success": False, "message": "safety", "error_code": 0})
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1})
        self.assertIs(ctx.exception.code, Code.SERVICE_REJECTED)

    def test_aorta_status_nonzero_is_service_rejected(self):
        ros = self._ros(
            response={"success": True, "message": "", "error_code": 0, "status": 5}
        )
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1})
        self.assertIs(ctx.exception.code, Code.SERVICE_REJECTED)
        self.assertEqual(ctx.exception.detail["response"]["status_name"], "REJECTED")

    def test_aorta_partial_success_is_not_accepted(self):
        ros = self._ros(
            response={"success": True, "message": "", "error_code": 0, "status": 6}
        )
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1})
        self.assertIs(ctx.exception.code, Code.SERVICE_REJECTED)

    def test_aorta_warning_is_exposed_verbatim(self):
        warning = {"kind": "owner_conflict", "peer": "app"}
        ros = self._ros(response=follow_accepted(status=0, warning=warning))
        result = follow.follow_set(ros, {"target_state": 1})
        response = result["follow"]["response"]
        self.assertEqual(response["warning"], warning)
        self.assertTrue(response["warning_supported"])
        self.assertEqual(response["status"], 0)
        self.assertEqual(response["status_source"], "reported")
        self.assertTrue(any("warning" in item for item in result["notes"]))

    def test_missing_success_field(self):
        ros = self._ros(response={"message": "", "error_code": 0})
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1})
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertIn("success", ctx.exception.message)

    def test_error_code_must_be_integer(self):
        ros = self._ros(response={"success": True, "message": "", "error_code": "0"})
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1})
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)

    def test_target_state_required_and_bounded(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        with self.assertRaises(VbotError) as ctx2:
            follow.follow_set(ros, {"target_state": 2})
        self.assertIs(ctx2.exception.code, Code.BAD_REQUEST)
        with self.assertRaises(VbotError) as ctx3:
            follow.follow_set(ros, {"target_state": "1"})
        self.assertIs(ctx3.exception.code, Code.BAD_REQUEST)
        self.assertEqual(ros.service_calls, [])

    def test_stop_distance_bounds(self):
        ros = FakeRos(responses={FOLLOW: follow_accepted()})
        for bad in (0.25, 5.5, -1.0):
            with self.assertRaises(VbotError) as ctx:
                follow.follow_set(ros, {"target_state": 1, "stop_distance": bad})
            self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        follow.follow_set(ros, {"target_state": 1, "stop_distance": 0.5})
        self.assertEqual(ros.service_calls[-1][2]["stop_distance"], 0.5)
        follow.follow_set(ros, {"target_state": 1, "stop_distance": 5.0})
        self.assertEqual(ros.service_calls[-1][2]["stop_distance"], 5.0)

    def test_max_xvel_bounds_and_mode_scope(self):
        ros = FakeRos(
            responses={FOLLOW: follow_accepted()},
        )
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1, "max_xvel": 0.6})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        with self.assertRaises(VbotError) as ctx2:
            follow.follow_set(ros, {"target_state": 1, "max_xvel": 0.3})
        self.assertIs(ctx2.exception.code, Code.BAD_REQUEST)  # 只有 NAV_TO_POINT 能用
        turn = follow.follow_set(
            ros, {"target_state": 1, "mode": 3, "x": 1.0, "y": 2.0, "max_xvel": 0.3}
        )
        self.assertEqual(turn["follow"]["request"]["max_xvel"], 0.3)

    def test_nav_mode_requires_coordinates(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1, "mode": 3})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        self.assertIn("x", ctx.exception.message)
        self.assertEqual(ros.service_calls, [])

    def test_nav_mode_goal_frame(self):
        ros = self._ros()
        result = follow.follow_set(
            ros, {"target_state": 1, "mode": 3, "x": 1.5, "y": -2.0, "yaw": 1.57}
        )
        fields = ros.service_calls[0][2]
        self.assertEqual(fields["goal_frame"], "")
        self.assertEqual(fields["x"], 1.5)
        self.assertEqual(fields["y"], -2.0)
        self.assertEqual(fields["yaw"], 1.57)
        # 默认局部帧要在结果里提示，不能让调用方误以为发了全局坐标。
        self.assertTrue(any("goal_frame" in item for item in result["notes"]))

        result_global = follow.follow_set(
            ros,
            {
                "target_state": 1,
                "mode": 3,
                "x": 1.0,
                "y": 2.0,
                "goal_frame": "global",
            },
        )
        self.assertEqual(
            result_global["follow"]["request"]["goal_frame"], "global"
        )
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(
                ros, {"target_state": 1, "mode": 3, "x": 1.0, "y": 2.0, "goal_frame": "map"}
            )
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)

    def test_xyz_only_for_nav_mode(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1, "x": 1.0})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        with self.assertRaises(VbotError) as ctx2:
            follow.follow_set(ros, {"target_state": 1, "goal_frame": "global"})
        self.assertIs(ctx2.exception.code, Code.BAD_REQUEST)
        self.assertEqual(ros.service_calls, [])

    def test_semantic_nav_modes_require_prompt(self):
        ros = FakeRos(responses={FOLLOW: follow_accepted()})
        for mode in (6, 7):
            with self.assertRaises(VbotError) as ctx:
                follow.follow_set(ros, {"target_state": 1, "mode": mode})
            self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        result = follow.follow_set(
            ros, {"target_state": 1, "mode": 6, "prompt": " 去门口 "}
        )
        self.assertEqual(result["follow"]["request"]["prompt"], "去门口")
        self.assertEqual(result["follow"]["mode_name"], "SYNC_SEMANTIC_NAV")
        with self.assertRaises(VbotError) as ctx2:
            follow.follow_set(ros, {"target_state": 1, "mode": 1, "prompt": "去门口"})
        self.assertIs(ctx2.exception.code, Code.BAD_REQUEST)

    def test_civic_nav_notes_missing_ros_fields(self):
        ros = self._ros()
        result = follow.follow_set(
            ros, {"target_state": 1, "mode": 9, "prompt": "去前台"}
        )
        self.assertEqual(result["follow"]["mode_name"], "CIVIC_NAV")
        self.assertTrue(any("未确认" in item for item in result["notes"]))

    def test_req_id_length_guard(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1, "req_id": "x" * 200})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        self.assertEqual(ros.service_calls, [])

    def test_timeout_propagates_without_retry(self):
        timeout = VbotError(
            Code.AGENT_TIMEOUT,
            "服务 /function/following 在 8.0s 内没有响应；结果未知",
            stage=Stage.SERVICE_CALL,
        )
        ros = FakeRos(responses={FOLLOW: follow_accepted()}, errors={FOLLOW: timeout})
        with self.assertRaises(VbotError) as ctx:
            follow.follow_set(ros, {"target_state": 1})
        self.assertIs(ctx.exception.code, Code.AGENT_TIMEOUT)
        self.assertEqual(len(ros.service_calls), 1)
        self.assertEqual(ros.service_calls[0][3], 8.0)


class NavGoToTests(unittest.TestCase):
    def _ros(self, follow_response=None, path=None, errors=None):
        return FakeRos(
            responses={
                PATH_SERVICE: path if path is not None else path_response(),
                FOLLOW: follow_response if follow_response is not None else follow_accepted(),
            },
            errors=errors,
        )

    def test_path_first_then_nav_global(self):
        ros = self._ros()
        result = follow.nav_go_to(
            ros, {"x": 3.0, "y": 0.5, "yaw": 0.2, "target_name": "kitchen"}
        )
        self.assertEqual(
            ros.calls,
            [
                ("service", "/slam/get_path_to_target"),
                ("service", "/function/following"),
            ],
        )
        path_name, path_type, path_fields, _ = ros.service_calls[0]
        self.assertEqual(path_name, "/slam/get_path_to_target")
        self.assertEqual(path_type, "slam_msgs/srv/GetPathToTarget")
        self.assertEqual(path_fields, {"target_name": "kitchen"})

        nav_fields = ros.service_calls[1][2]
        self.assertEqual(nav_fields["target_state"], 1)
        self.assertEqual(nav_fields["mode"], 3)
        self.assertEqual(nav_fields["goal_frame"], "global")
        self.assertEqual(nav_fields["x"], 3.0)
        self.assertEqual(nav_fields["y"], 0.5)
        self.assertEqual(nav_fields["yaw"], 0.2)

        query = result["path_query"]
        self.assertTrue(query["performed"])
        self.assertEqual(query["point_count"], 3)
        self.assertEqual(query["first_point"], {"x": 0.0, "y": 0.0, "z": 0.0})
        self.assertEqual(query["last_point"], {"x": 3.0, "y": 0.5, "z": 0.0})
        self.assertEqual(query["frame_id"], "head")
        self.assertIn("head 帧", query["note"])
        self.assertEqual(result["navigation"]["target"]["goal_frame"], "global")
        self.assertEqual(result["completion"], "action_continues")
        self.assertTrue(any("现场监护" in item for item in result["notes"]))

    def test_missing_coordinates_is_bad_request_and_sends_nothing(self):
        ros = self._ros()
        with self.assertRaises(VbotError) as ctx:
            follow.nav_go_to(ros, {"target_name": "kitchen"})
        self.assertIs(ctx.exception.code, Code.BAD_REQUEST)
        self.assertIn("x", ctx.exception.message)
        self.assertEqual(ros.service_calls, [])

        with self.assertRaises(VbotError) as ctx2:
            follow.nav_go_to(ros, {"x": float("nan"), "y": 1.0})
        self.assertIs(ctx2.exception.code, Code.BAD_REQUEST)
        self.assertEqual(ros.service_calls, [])

    def test_without_target_name_path_query_is_skipped_and_explained(self):
        ros = self._ros()
        result = follow.nav_go_to(ros, {"x": 1.0, "y": 2.0})
        self.assertEqual(len(ros.service_calls), 1)
        self.assertEqual(ros.service_calls[0][0], FOLLOW)
        query = result["path_query"]
        self.assertFalse(query["performed"])
        self.assertIn("target_name", query["reason"])
        self.assertTrue(any("path_query.performed=false" in item for item in result["notes"]))

    def test_path_failure_blocks_navigation(self):
        ros = self._ros(
            path=path_response(points=[], success=False, message="no localization")
        )
        with self.assertRaises(VbotError) as ctx:
            follow.nav_go_to(ros, {"x": 1.0, "y": 2.0, "target_name": "kitchen"})
        self.assertIs(ctx.exception.code, Code.SERVICE_REJECTED)
        self.assertFalse(ctx.exception.retryable)
        self.assertIn("no localization", ctx.exception.message)
        self.assertEqual([call[0] for call in ros.calls], ["service"])
        self.assertEqual(ros.service_calls[0][0], PATH_SERVICE)

    def test_path_missing_success_field(self):
        ros = self._ros(path={"message": "", "header": {"stamp": {"sec": 0, "nanosec": 0}}, "path_points": []})
        with self.assertRaises(VbotError) as ctx:
            follow.nav_go_to(ros, {"x": 1.0, "y": 2.0, "target_name": "kitchen"})
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertEqual(len(ros.service_calls), 1)

    def test_path_point_validation(self):
        ros = self._ros(
            path=path_response(points=[{"x": 0.0, "y": 0.0, "z": {"nonfinite": "nan"}}])
        )
        with self.assertRaises(VbotError) as ctx:
            follow.nav_go_to(ros, {"x": 1.0, "y": 2.0, "target_name": "kitchen"})
        self.assertIs(ctx.exception.code, Code.PROTOCOL_ERROR)
        self.assertEqual(len(ros.service_calls), 1)

    def test_empty_path_is_carried_with_caveat(self):
        ros = self._ros(path=path_response(points=[]))
        result = follow.nav_go_to(ros, {"x": 1.0, "y": 2.0, "target_name": "kitchen"})
        query = result["path_query"]
        self.assertEqual(query["point_count"], 0)
        self.assertIsNone(query["first_point"])
        self.assertIn("为空", query["note"])
        self.assertEqual(len(ros.service_calls), 2)

    def test_nav_rejection_propagates(self):
        ros = self._ros(follow_response={"success": False, "message": "busy", "error_code": 3})
        with self.assertRaises(VbotError) as ctx:
            follow.nav_go_to(ros, {"x": 1.0, "y": 2.0, "target_name": "kitchen"})
        self.assertIs(ctx.exception.code, Code.SERVICE_REJECTED)
        self.assertIn("busy", ctx.exception.message)

    def test_path_timeout_does_not_send_nav(self):
        timeout = VbotError(
            Code.AGENT_TIMEOUT,
            "服务 /slam/get_path_to_target 在 8.0s 内没有响应；结果未知",
            stage=Stage.SERVICE_CALL,
        )
        ros = self._ros(errors={PATH_SERVICE: timeout})
        with self.assertRaises(VbotError) as ctx:
            follow.nav_go_to(ros, {"x": 1.0, "y": 2.0, "target_name": "kitchen"})
        self.assertIs(ctx.exception.code, Code.AGENT_TIMEOUT)
        self.assertEqual([call[0] for call in ros.calls], ["service"])
        self.assertEqual(ros.service_calls[0][0], PATH_SERVICE)

    def test_overrides_are_passed_through(self):
        ros = self._ros()
        follow.nav_go_to(
            ros,
            {
                "x": 1.0,
                "y": 2.0,
                "target_name": "kitchen",
                "stop_distance": 0.6,
                "max_xvel": 0.4,
                "req_id": "nav-1",
                "timeout_ms": 9000,
            },
        )
        fields = ros.service_calls[1][2]
        self.assertEqual(fields["stop_distance"], 0.6)
        self.assertEqual(fields["max_xvel"], 0.4)
        self.assertEqual(fields["req_id"], "nav-1")
        self.assertEqual(ros.service_calls[1][3], 9.0)


class ConstantsTests(unittest.TestCase):
    def test_routes_match_schema(self):
        self.assertEqual(follow.ROUTE_UWB_STATE["topic"], "/uwb/state")
        self.assertEqual(follow.ROUTE_UWB_STATE["type"], "uwb_msgs/msg/Status")
        self.assertEqual(follow.ROUTE_UWB_RANGING["topic"], "/uwb/data")
        self.assertEqual(follow.ROUTE_UWB_RANGING["type"], "uwb_location/msg/UWB")
        self.assertEqual(follow.ROUTE_CONTROL_FOLLOWING["name"], "/function/following")
        self.assertEqual(
            follow.ROUTE_CONTROL_FOLLOWING["type"], "function_msgs/srv/ControlFollowing"
        )
        self.assertEqual(
            follow.ROUTE_GET_PATH_TO_TARGET["type"], "slam_msgs/srv/GetPathToTarget"
        )
        self.assertEqual(follow.ROUTE_GET_PATH_TO_TARGET["timeout_ms"], 5000)

    def test_enums_match_schema(self):
        self.assertEqual(follow.UWB_STATE_NAMES, {0: "IDLE", 1: "CONNECTED", 2: "RANGING"})
        self.assertEqual(follow.UWB_MODE_NAMES, {0: "BLE", 1: "ANCHOR"})
        self.assertEqual(sorted(follow.FOLLOW_MODE_NAMES), list(range(10)))
        self.assertEqual(follow.FOLLOW_MODE_NAMES[3], "NAV_TO_POINT")
        self.assertEqual(follow.FOLLOW_MODE_NAMES[9], "CIVIC_NAV")
        self.assertEqual(sorted(follow.SERVICE_STATUS_NAMES), list(range(8)))
        self.assertEqual(follow.SERVICE_STATUS_NAMES[0], "SUCCESS")
        self.assertEqual(follow.GOAL_FRAMES, ("", "local", "global"))

    def test_freshness_defaults(self):
        self.assertEqual(follow.UWB_STATE_MAX_AGE_MS, 3000)
        self.assertEqual(follow.UWB_BATTERY_MAX_AGE_MS, 5000)
        self.assertEqual(follow.UWB_RANGING_MAX_AGE_MS, 1000)
        self.assertEqual(follow.STATUS_MAX_AGE_MS, 3000)
        self.assertEqual(follow.DEFAULT_SERVICE_TIMEOUT_MS, 8000)
        self.assertEqual(follow.DEFAULT_SAMPLE_TIMEOUT_MS, 5000)


if __name__ == "__main__":
    unittest.main()
