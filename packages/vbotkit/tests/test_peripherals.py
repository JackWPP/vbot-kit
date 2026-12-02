"""``vbotkit.device.peripherals`` 的离线测试：自带 FakeRos，不连接任何设备。

运行（lead 给的验收命令，无需安装包）::

    cd packages/vbotkit && python3 -m unittest discover -s tests -p 'test_peripherals.py'

测试只校验"字段/路由/类型/超时/错误码/返回形状"和文档里写死的语义，不去证明实机行为：
服务受理、屏幕真的显示、灯真的亮都必须在目标设备上另证（本文件不连设备）。
"""

from __future__ import annotations

import base64
import hashlib
import sys
import unittest
from pathlib import Path

try:  # pragma: no cover - src 布局未安装时让 lead 的裸命令也能跑
    import vbotkit  # noqa: F401
except ModuleNotFoundError:  # pragma: no cover
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from vbotkit.device import peripherals  # noqa: E402
from vbotkit.errors import Code, Stage, VbotError  # noqa: E402

#: 结构上像 JPEG 的离线载荷（SOI + 内容 + EOI），仅用于字段/字节校验，不是真实照片。
JPEG = b"\xff\xd8\xff\xe0" + b"\x00" * 24 + b"\xff\xd9"
JPEG_B64 = base64.b64encode(JPEG).decode("ascii")

#: 各路由在 FakeRos 里的"正常受理"响应。字段名严格对应上游 .srv/.msg。
DEFAULT_RESPONSES = {
    "/set_speak": {"success": True, "error_code": 0, "message": "ok"},
    "/volume_control": {"success": True, "message": "ok"},
    "/display_node/play_emotion": {"success": True, "error_code": 0, "message": "ok"},
    "/display_node/get_supported_emotions": {
        "success": True,
        "message": "ok",
        "supported_emotions": ["000_blink_once", "048_say_hi"],
    },
    "/light_node/control": {"success": True, "error_code": 0, "message": "ok"},
    "/light_node/gradient": {"success": True, "message": "ok"},
    "/display_node/display_imgs": {"success": True, "message": "ok"},
    "/light_node/status": {
        "success": True,
        "message": "ok",
        "is_enabled": True,
        "current_mode": 2,
        "current_red": 0,
        "current_green": 128,
        "current_blue": 255,
        "current_brightness": 200,
        "current_speed": 1.5,
    },
}

DISPLAY_SAMPLE = {
    "sample": {
        "data": '{"screen":"idle"}',
        "has_aorta_header": True,
        "aorta_header": {"timestamp_ns": 1},
    },
    "age_ms": 42,
}


class FakeRos:
    """最小 ROS 会话替身：记录调用、按路由回放响应、按话题回放样本。"""

    def __init__(self, responses=None, samples=None, errors=None):
        self.calls = []
        self.waits = []
        self._responses = dict(responses or {})
        self._samples = dict(samples or {})
        self.errors = dict(errors or {})

    def call(self, name, type_str, fields, timeout):
        self.calls.append(
            {"name": name, "type": type_str, "fields": fields, "timeout": timeout}
        )
        error = self.errors.get(name)
        if error is not None:
            raise error
        if name in self._responses:
            return self._responses[name]
        if name not in DEFAULT_RESPONSES:
            raise AssertionError("未预期的路由：%r" % (name,))
        response = dict(DEFAULT_RESPONSES[name])
        if name == "/volume_control":
            # 设备回读：默认让 FakeRos 把请求值原样回报，便于校验 readback 逻辑。
            response["current_volume"] = fields["volume"]
        return response

    def wait_sample(self, topic, type_str, qos, timeout):
        self.waits.append(
            {"topic": topic, "type": type_str, "qos": qos, "timeout": timeout}
        )
        error = self.errors.get(topic)
        if error is not None:
            raise error
        if topic not in self._samples:
            raise AssertionError("未预期的等待话题：%r" % (topic,))
        return self._samples[topic]


def _error(test: unittest.TestCase, func, *args, **kwargs) -> VbotError:
    """断言调用抛出 VbotError，并返回它（便于继续检查 code/stage/message）。"""
    with test.assertRaises(VbotError) as ctx:
        func(*args, **kwargs)
    return ctx.exception


class SpeakTests(unittest.TestCase):
    def test_human_voice_sends_ros_name_fields_and_timeout(self):
        ros = FakeRos()
        result = peripherals.speak(ros, {"text": "你好", "req_id": "fixed"})
        self.assertEqual(len(ros.calls), 1)
        call = ros.calls[0]
        # routes.json L1627-1628：ROS 侧是 /set_speak + function_msgs/srv/SetSpeak。
        self.assertEqual(call["name"], "/set_speak")
        self.assertEqual(call["type"], "function_msgs/srv/SetSpeak")
        self.assertEqual(call["timeout"], 5.0)  # routes.json L1637
        self.assertEqual(
            call["fields"],
            {
                "target_state": 1,
                "mode": 1,
                "req_id": "fixed",
                "pre_check": False,
                "machine_language_name": "",
                "human_language_text": "你好",
            },
        )
        self.assertEqual(result["completion"], "commanded_only")
        self.assertEqual(result["mode_name"], "HUMAN_VOICE")
        self.assertEqual(result["text_chars"], 2)
        self.assertEqual(result["payload_bytes"], 6)  # UTF-8
        self.assertEqual(result["text_preview"], "你好")

    def test_aorta_key_is_documented_but_not_used_for_ros_call(self):
        self.assertEqual(peripherals.ROUTE_SET_SPEAK["aorta_key"], "/speech/set_speak")
        self.assertEqual(peripherals.ROUTE_SET_SPEAK["name"], "/set_speak")

    def test_default_timeout_cites_routes_json_line(self):
        ros = FakeRos()
        result = peripherals.speak(ros, {"text": "hi"})
        self.assertEqual(result["timeout_ms"], 5000)
        self.assertIn("routes.json L1637", result["timeout_source"])

    def test_wave_mode_inferred_from_wave_argument(self):
        ros = FakeRos()
        result = peripherals.speak(ros, {"wave": "alarm.wav"})
        fields = ros.calls[0]["fields"]
        self.assertEqual(fields["mode"], 0)
        self.assertEqual(fields["machine_language_name"], "alarm.wav")
        self.assertEqual(fields["human_language_text"], "")
        self.assertEqual(result["mode_name"], "MACHINE_LANGUAGE")

    def test_mode_name_string_is_accepted(self):
        ros = FakeRos()
        result = peripherals.speak(ros, {"text": "hi", "mode": "HUMAN_VOICE"})
        self.assertEqual(ros.calls[0]["fields"]["mode"], 1)
        self.assertEqual(result["mode"], 1)

    def test_stop_sends_target_state_zero_and_keeps_mode_field(self):
        ros = FakeRos()
        result = peripherals.speak(ros, {"target_state": 0})
        fields = ros.calls[0]["fields"]
        self.assertEqual(fields["target_state"], 0)
        self.assertEqual(fields["mode"], 0)
        self.assertEqual(fields["human_language_text"], "")
        self.assertIn("停止播放", result["note"])

    def test_human_voice_without_text_is_rejected(self):
        error = _error(self, peripherals.speak, FakeRos(), {"mode": 1})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertEqual(error.stage, Stage.CAPABILITY)

    def test_machine_language_without_wave_is_rejected(self):
        error = _error(self, peripherals.speak, FakeRos(), {"mode": 0})
        self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_ambiguous_text_and_wave_without_mode_is_rejected(self):
        error = _error(
            self, peripherals.speak, FakeRos(), {"text": "hi", "wave": "alarm.wav"}
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("无法从 text/wave 推断", error.message)

    def test_conflicting_aliases_are_rejected(self):
        error = _error(
            self,
            peripherals.speak,
            FakeRos(),
            {"text": "a", "human_language_text": "b"},
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("别名", error.hint)

    def test_unknown_argument_is_rejected(self):
        error = _error(self, peripherals.speak, FakeRos(), {"text": "hi", "texts": "hi"})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("未知参数", error.message)

    def test_service_rejection_maps_to_service_rejected(self):
        ros = FakeRos(
            responses={
                "/set_speak": {"success": False, "error_code": 7, "message": "busy"}
            }
        )
        error = _error(self, peripherals.speak, ros, {"text": "hi"})
        self.assertEqual(error.code, Code.SERVICE_REJECTED)
        self.assertEqual(error.stage, Stage.SERVICE_CALL)
        self.assertFalse(error.retryable)

    def test_nonzero_error_code_with_success_true_is_rejected(self):
        ros = FakeRos(
            responses={
                "/set_speak": {"success": True, "error_code": 3, "message": "partial"}
            }
        )
        error = _error(self, peripherals.speak, ros, {"text": "hi"})
        self.assertEqual(error.code, Code.SERVICE_REJECTED)
        self.assertIn("error_code=3", error.message)

    def test_no_response_timeout_keeps_result_unknown_semantics(self):
        ros = FakeRos(
            errors={
                "/set_speak": VbotError(
                    Code.AGENT_TIMEOUT,
                    "服务 /set_speak 在 5.0s 内没有响应",
                    stage=Stage.SERVICE_CALL,
                )
            }
        )
        error = _error(self, peripherals.speak, ros, {"text": "hi"})
        self.assertEqual(error.code, Code.AGENT_TIMEOUT)
        self.assertIn("结果未知", error.message)

    def test_unreachable_service_is_not_marked_result_unknown(self):
        ros = FakeRos(
            errors={
                "/set_speak": VbotError(
                    Code.AGENT_TIMEOUT, "服务 /set_speak 在 5.0s 内不可达"
                )
            }
        )
        error = _error(self, peripherals.speak, ros, {"text": "hi"})
        self.assertNotIn("结果未知", error.message)

    def test_custom_service_timeout_is_used_and_labelled(self):
        ros = FakeRos()
        result = peripherals.speak(ros, {"text": "hi", "service_timeout_ms": 8000})
        self.assertEqual(ros.calls[0]["timeout"], 8.0)
        self.assertEqual(result["timeout_ms"], 8000)
        self.assertEqual(result["timeout_source"], "args.service_timeout_ms")

    def test_timeout_must_be_multiple_of_thousand(self):
        error = _error(
            self, peripherals.speak, FakeRos(), {"text": "hi", "service_timeout_ms": 1500}
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("1000 的整数倍", error.message)

    def test_oversized_text_is_rejected_before_calling(self):
        ros = FakeRos()
        error = _error(self, peripherals.speak, ros, {"text": "a" * 20001})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertEqual(ros.calls, [])


class VolumeTests(unittest.TestCase):
    def test_sends_fields_and_reports_readback(self):
        ros = FakeRos()
        result = peripherals.set_volume(ros, {"volume": 60})
        call = ros.calls[0]
        self.assertEqual(call["name"], "/volume_control")
        self.assertEqual(call["type"], "speech_msgs/srv/VolumeControl")
        self.assertEqual(call["timeout"], 5.0)  # routes.json L1732
        self.assertEqual(call["fields"], {"app_name": "vbotkit", "volume": 60})
        self.assertEqual(result["current_volume"], 60)
        self.assertEqual(result["current_volume_source"], "response.current_volume")
        self.assertTrue(result["readback_matches"])
        self.assertEqual(result["completion"], "completed_signal")

    def test_volume_is_required(self):
        error = _error(self, peripherals.set_volume, FakeRos(), {"app_name": "x"})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("volume", error.message)

    def test_volume_range_and_zero(self):
        self.assertEqual(
            peripherals.set_volume(FakeRos(), {"volume": 0})["volume_requested"], 0
        )
        for bad in (101, -1):
            error = _error(self, peripherals.set_volume, FakeRos(), {"volume": bad})
            self.assertEqual(error.code, Code.BAD_REQUEST)
            self.assertIn("超出范围", error.message)

    def test_missing_current_volume_is_labelled_fallback_not_fake(self):
        ros = FakeRos(responses={"/volume_control": {"success": True, "message": "ok"}})
        result = peripherals.set_volume(ros, {"volume": 42})
        self.assertEqual(result["current_volume"], 42)
        self.assertEqual(result["current_volume_source"], "requested_value_fallback")
        self.assertEqual(result["completion"], "commanded_only")
        self.assertTrue(any("请求值回填" in item for item in result["warnings"]))

    def test_out_of_documented_range_readback_is_passed_through_with_warning(self):
        ros = FakeRos(
            responses={
                "/volume_control": {
                    "success": True,
                    "message": "ok",
                    "current_volume": 150,
                }
            }
        )
        result = peripherals.set_volume(ros, {"volume": 50})
        self.assertEqual(result["current_volume"], 150)  # 原样透传，不修正
        self.assertTrue(any("0-100" in item for item in result["warnings"]))
        self.assertFalse(result["readback_matches"])

    def test_readback_mismatch_keeps_commanded_only(self):
        ros = FakeRos(
            responses={
                "/volume_control": {"success": True, "message": "ok", "current_volume": 30}
            }
        )
        result = peripherals.set_volume(ros, {"volume": 80})
        self.assertFalse(result["readback_matches"])
        self.assertEqual(result["completion"], "commanded_only")
        self.assertTrue(any("不一致" in item for item in result["warnings"]))

    def test_non_integer_readback_is_protocol_error(self):
        ros = FakeRos(
            responses={
                "/volume_control": {"success": True, "message": "ok", "current_volume": "50"}
            }
        )
        error = _error(self, peripherals.set_volume, ros, {"volume": 50})
        self.assertEqual(error.code, Code.PROTOCOL_ERROR)


class EmotionTests(unittest.TestCase):
    def test_sends_resource_id_and_default_duration(self):
        ros = FakeRos()
        result = peripherals.play_emotion(ros, {"mode": 48})
        call = ros.calls[0]
        self.assertEqual(call["name"], "/display_node/play_emotion")
        self.assertEqual(call["type"], "peripheral_msgs/srv/PlayEmotion")
        self.assertEqual(call["timeout"], 5.0)  # routes.json L195
        self.assertEqual(
            call["fields"],
            {
                "target_state": 1,
                "req_id": call["fields"]["req_id"],
                "pre_check": False,
                "mode": 48,
                "duration_ms": -1,
            },
        )
        self.assertEqual(result["mode"], 48)
        self.assertEqual(result["completion"], "commanded_only")
        self.assertIn("资源 ID", result["note"])

    def test_mode_32_is_not_remapped_to_resource_48(self):
        ros = FakeRos()
        peripherals.play_emotion(ros, {"mode": 32})
        # EmotionMethod 的 SAY_HI=32 与资源 48 是两套编号；本模块不做映射。
        self.assertEqual(ros.calls[0]["fields"]["mode"], 32)

    def test_mode_required_when_target_on(self):
        error = _error(self, peripherals.play_emotion, FakeRos(), {})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("mode", error.message)

    def test_off_allows_missing_mode_and_fills_zero(self):
        ros = FakeRos()
        result = peripherals.play_emotion(ros, {"target_state": 0})
        self.assertEqual(ros.calls[0]["fields"]["mode"], 0)
        self.assertEqual(result["target_state"], 0)
        self.assertIn("OFF", result["note"])

    def test_duration_below_minus_one_is_rejected(self):
        error = _error(self, peripherals.play_emotion, FakeRos(), {"mode": 48, "duration_ms": -5})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("-1", error.message)

    def test_mode_out_of_uint8_is_rejected(self):
        error = _error(self, peripherals.play_emotion, FakeRos(), {"mode": 300})
        self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_rejection_is_not_retryable(self):
        ros = FakeRos(
            responses={
                "/display_node/play_emotion": {
                    "success": False,
                    "error_code": 1,
                    "message": "unknown resource",
                }
            }
        )
        error = _error(self, peripherals.play_emotion, ros, {"mode": 200})
        self.assertEqual(error.code, Code.SERVICE_REJECTED)
        self.assertFalse(error.retryable)


class SupportedEmotionsTests(unittest.TestCase):
    def test_returns_device_list_in_order(self):
        ros = FakeRos()
        result = peripherals.get_supported_emotions(ros)
        call = ros.calls[0]
        self.assertEqual(call["name"], "/display_node/get_supported_emotions")
        self.assertEqual(call["type"], "peripheral_msgs/srv/GetSupportedEmotions")
        self.assertEqual(call["fields"], {})
        self.assertEqual(result["count"], 2)
        self.assertEqual(result["emotions"], ["000_blink_once", "048_say_hi"])
        self.assertEqual(result["completion"], "observation_only")

    def test_missing_list_is_protocol_error(self):
        ros = FakeRos(
            responses={
                "/display_node/get_supported_emotions": {"success": True, "message": "ok"}
            }
        )
        error = _error(self, peripherals.get_supported_emotions, ros)
        self.assertEqual(error.code, Code.PROTOCOL_ERROR)

    def test_non_string_element_is_protocol_error(self):
        ros = FakeRos(
            responses={
                "/display_node/get_supported_emotions": {
                    "success": True,
                    "message": "ok",
                    "supported_emotions": ["ok", 48],
                }
            }
        )
        error = _error(self, peripherals.get_supported_emotions, ros)
        self.assertEqual(error.code, Code.PROTOCOL_ERROR)

    def test_empty_list_is_a_real_answer(self):
        ros = FakeRos(
            responses={
                "/display_node/get_supported_emotions": {
                    "success": True,
                    "message": "ok",
                    "supported_emotions": [],
                }
            }
        )
        result = peripherals.get_supported_emotions(ros)
        self.assertEqual(result["count"], 0)
        self.assertEqual(result["emotions"], [])


class LightControlTests(unittest.TestCase):
    def test_fixed_color_defaults_and_warning(self):
        ros = FakeRos()
        result = peripherals.set_ear_light(ros, {})
        call = ros.calls[0]
        self.assertEqual(call["name"], "/light_node/control")
        self.assertEqual(call["type"], "peripheral_msgs/srv/LightControl")
        self.assertEqual(call["timeout"], 5.0)  # routes.json L254
        self.assertEqual(call["fields"]["mode"], 0)
        self.assertEqual(call["fields"]["red"], 0)
        self.assertEqual(call["fields"]["green"], 0)
        self.assertEqual(call["fields"]["blue"], 0)
        self.assertEqual(call["fields"]["brightness"], 255)  # 不是 srv 默认的 0
        self.assertEqual(call["fields"]["speed"], 1.0)
        self.assertEqual(call["fields"]["duration_ms"], 0)
        self.assertEqual(call["fields"]["target_state"], 1)
        self.assertTrue(any("0 下发" in item for item in result["warnings"]))

    def test_partial_rgb_is_rejected(self):
        error = _error(self, peripherals.set_ear_light, FakeRos(), {"red": 10})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("同时提供", error.message)

    def test_mode_name_and_custom_range(self):
        ros = FakeRos()
        result = peripherals.set_ear_light(
            ros, {"mode": "BREATHING", "red": 0, "green": 0, "blue": 255}
        )
        self.assertEqual(ros.calls[0]["fields"]["mode"], 2)
        self.assertEqual(result["mode_name"], "BREATHING")

        ros2 = FakeRos()
        custom = peripherals.set_ear_light(ros2, {"mode": 47, "red": 1, "green": 2, "blue": 3})
        self.assertEqual(ros2.calls[0]["fields"]["mode"], 47)
        self.assertEqual(custom["mode_name"], "CUSTOM")
        self.assertIn("未确认", custom["note"])

    def test_rgb_bounds_and_types(self):
        for bad in ({"red": 256, "green": 0, "blue": 0}, {"red": -1, "green": 0, "blue": 0}):
            error = _error(
                self, peripherals.set_ear_light, FakeRos(), bad
            )
            self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_brightness_and_speed_bounds(self):
        error = _error(self, peripherals.set_ear_light, FakeRos(), {"brightness": 256})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        error = _error(
            self,
            peripherals.set_ear_light,
            FakeRos(),
            {"red": 0, "green": 0, "blue": 0, "speed": 11},
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_duration_ms_uint16_bound(self):
        error = _error(self, peripherals.set_ear_light, FakeRos(), {"duration_ms": 70000})
        self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_charging_progress_mode_accepts_percentage(self):
        ros = FakeRos()
        result = peripherals.set_ear_light(ros, {"mode": 249, "speed": 55.5})
        self.assertEqual(ros.calls[0]["fields"]["speed"], 55.5)
        self.assertIn("百分比", result["note"])

    def test_progress_mode_requires_explicit_speed(self):
        error = _error(self, peripherals.set_ear_light, FakeRos(), {"mode": 249})
        self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_ota_progress_mode_is_marked_unconfirmed(self):
        ros = FakeRos()
        result = peripherals.set_ear_light(ros, {"mode": 248, "speed": 50})
        self.assertIn("未确认", result["note"])
        self.assertTrue(any("248" in item for item in result["warnings"]))

    def test_rejection_surfaces_error_code(self):
        ros = FakeRos(
            responses={
                "/light_node/control": {"success": False, "error_code": 2, "message": "off"}
            }
        )
        error = _error(self, peripherals.set_ear_light, ros, {})
        self.assertEqual(error.code, Code.SERVICE_REJECTED)
        self.assertIn("error_code=2", error.message)


class LightGradientTests(unittest.TestCase):
    def test_nested_colors_are_flattened_for_uint8_array(self):
        ros = FakeRos()
        result = peripherals.set_light_gradient(
            ros, {"colors": [[255, 0, 0], [0, 0, 255]], "transition_time": 0.5}
        )
        call = ros.calls[0]
        self.assertEqual(call["name"], "/light_node/gradient")
        self.assertEqual(call["type"], "peripheral_msgs/srv/LightGradient")
        self.assertEqual(call["timeout"], 5.0)  # routes.json L368
        self.assertEqual(call["fields"]["colors"], [255, 0, 0, 0, 0, 255])
        self.assertEqual(call["fields"]["brightness"], 255)
        self.assertEqual(call["fields"]["transition_time"], 0.5)
        self.assertFalse(call["fields"]["loop"])
        self.assertEqual(call["fields"]["duration_ms"], 0)
        self.assertEqual(result["colors"], [[255, 0, 0], [0, 0, 255]])
        self.assertEqual(result["color_count"], 2)

    def test_flat_colors_are_accepted(self):
        ros = FakeRos()
        result = peripherals.set_light_gradient(
            ros, {"colors": [1, 2, 3], "transition_time": 1}
        )
        self.assertEqual(ros.calls[0]["fields"]["colors"], [1, 2, 3])
        self.assertEqual(result["colors"], [[1, 2, 3]])

    def test_transition_time_is_required(self):
        error = _error(
            self, peripherals.set_light_gradient, FakeRos(), {"colors": [1, 2, 3]}
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("transition_time", error.message)

    def test_malformed_colors_are_rejected(self):
        for colors in ([1, 2], [1, 2, 3, 4], ["red", 0, 0], [[1, 2]], 5):
            error = _error(
                self,
                peripherals.set_light_gradient,
                FakeRos(),
                {"colors": colors, "transition_time": 1},
            )
            self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_component_out_of_uint8_is_rejected(self):
        error = _error(
            self,
            peripherals.set_light_gradient,
            FakeRos(),
            {"colors": [0, 0, 256], "transition_time": 1},
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_response_without_error_code_is_accepted(self):
        # LightGradient.srv 的响应只有 success/message，没有 error_code。
        ros = FakeRos(responses={"/light_node/gradient": {"success": True, "message": "ok"}})
        result = peripherals.set_light_gradient(
            ros, {"colors": [0, 0, 0], "transition_time": 2}
        )
        self.assertEqual(result["completion"], "commanded_only")
        self.assertIsNone(result["service"]["error_code"])
        self.assertIn("无法撤销", result["note"])

    def test_rgb_mapping_form_is_accepted(self):
        ros = FakeRos()
        peripherals.set_light_gradient(
            ros,
            {"colors": [{"red": 9, "green": 8, "blue": 7}], "transition_time": 1},
        )
        self.assertEqual(ros.calls[0]["fields"]["colors"], [9, 8, 7])


class DisplayImagesTests(unittest.TestCase):
    def test_single_image_fields_and_timeout(self):
        ros = FakeRos()
        result = peripherals.display_images(
            ros, {"images": [{"width": 480, "height": 854, "data": JPEG}]}
        )
        call = ros.calls[0]
        self.assertEqual(call["name"], "/display_node/display_imgs")
        self.assertEqual(call["type"], "peripheral_msgs/srv/DisplayImgs")
        self.assertEqual(call["timeout"], 8.0)  # routes.json L123
        self.assertEqual(set(call["fields"]), {"images", "duration_ms"})
        image = call["fields"]["images"][0]
        # 严格对应 peripheral_msgs/msg/ShowImg.msg：width/height/data/encoding。
        self.assertEqual(set(image), {"width", "height", "data", "encoding"})
        self.assertEqual(image["width"], 480)
        self.assertEqual(image["height"], 854)
        self.assertEqual(image["data"], JPEG)
        self.assertEqual(image["encoding"], "jpeg")
        self.assertEqual(call["fields"]["duration_ms"], [])  # 未提供时不虚构时长
        self.assertEqual(result["count"], 1)
        self.assertEqual(result["total_bytes"], len(JPEG))
        self.assertEqual(result["warnings"], [])
        self.assertEqual(result["images"][0]["sha256"], hashlib.sha256(JPEG).hexdigest())

    def test_base64_and_data_uri_payloads(self):
        for payload in (
            JPEG_B64,
            "data:image/jpeg;base64," + JPEG_B64,
            {"bytes_b64": JPEG_B64},
        ):
            ros = FakeRos()
            peripherals.display_images(
                ros, {"images": [{"width": 480, "height": 854, "data": payload}]}
            )
            self.assertEqual(ros.calls[0]["fields"]["images"][0]["data"], JPEG)

    def test_non_hint_size_and_non_jpeg_only_warn(self):
        ros = FakeRos()
        result = peripherals.display_images(
            ros,
            {"images": [{"width": 100, "height": 100, "data": b"not-a-jpeg"}]},
        )
        self.assertTrue(any("480x854" in item for item in result["warnings"]))
        self.assertTrue(any("FFD8" in item for item in result["warnings"]))

    def test_durations_must_match_images(self):
        error = _error(
            self,
            peripherals.display_images,
            FakeRos(),
            {
                "images": [
                    {"width": 480, "height": 854, "data": JPEG},
                    {"width": 480, "height": 854, "data": JPEG},
                ],
                "duration_ms": [1000],
            },
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("不一致", error.message)

    def test_multiple_images_and_durations_are_sent(self):
        ros = FakeRos()
        result = peripherals.display_images(
            ros,
            {
                "images": [
                    {"width": 480, "height": 854, "data": JPEG},
                    {"width": 480, "height": 854, "data": JPEG},
                ],
                "duration_ms": [1000, 2000],
            },
        )
        self.assertEqual(ros.calls[0]["fields"]["duration_ms"], [1000, 2000])
        self.assertEqual(result["count"], 2)

    def test_zero_duration_is_marked_unconfirmed(self):
        ros = FakeRos()
        result = peripherals.display_images(
            ros,
            {"images": [{"width": 480, "height": 854, "data": JPEG}], "duration_ms": [0]},
        )
        self.assertTrue(any("0 的含义" in item for item in result["warnings"]))

    def test_empty_or_invalid_payload_is_rejected(self):
        for payload in (b"", "AAAAA", 12345, {"bytes_b64": 5}):
            error = _error(
                self,
                peripherals.display_images,
                FakeRos(),
                {"images": [{"width": 480, "height": 854, "data": payload}]},
            )
            self.assertEqual(error.code, Code.BAD_REQUEST)

    def test_missing_images_and_missing_data_are_rejected(self):
        error = _error(self, peripherals.display_images, FakeRos(), {})
        self.assertEqual(error.code, Code.BAD_REQUEST)
        error = _error(
            self,
            peripherals.display_images,
            FakeRos(),
            {"images": [{"width": 480, "height": 854}]},
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("data", error.message)

    def test_payload_over_request_budget_is_rejected_locally(self):
        big = b"\xff\xd8" + b"\x00" * (8 * 1024 * 1024 + 1)
        ros = FakeRos()
        error = _error(
            self,
            peripherals.display_images,
            ros,
            {"images": [{"width": 480, "height": 854, "data": big}]},
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("max_request_bytes", error.message)
        self.assertEqual(ros.calls, [])

    def test_unknown_argument_is_rejected(self):
        error = _error(
            self,
            peripherals.display_images,
            FakeRos(),
            {"images": [{"width": 480, "height": 854, "data": JPEG}], "duration": [1]},
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("未知参数", error.message)

    def test_unknown_image_field_is_rejected(self):
        # 拼错的字段（如 encoidng）不能被静默回落成默认 encoding。
        error = _error(
            self,
            peripherals.display_images,
            FakeRos(),
            {"images": [{"width": 480, "height": 854, "data": JPEG, "encoidng": "png"}]},
        )
        self.assertEqual(error.code, Code.BAD_REQUEST)
        self.assertIn("未知参数", error.message)


class DisplayStatusTests(unittest.TestCase):
    def test_samples_topic_with_documented_qos(self):
        ros = FakeRos(samples={"/display_node/status": DISPLAY_SAMPLE})
        result = peripherals.display_status(ros)
        wait = ros.waits[0]
        self.assertEqual(wait["topic"], "/display_node/status")
        self.assertEqual(wait["type"], "aorta_msgs/msg/DisplayStatus")
        self.assertEqual(
            wait["qos"],
            {"reliability": "reliable", "durability": "transient_local", "depth": 1},
        )
        self.assertEqual(wait["timeout"], 3.0)
        self.assertEqual(result["data"], '{"screen":"idle"}')
        self.assertEqual(result["age_ms"], 42)
        self.assertEqual(result["completion"], "observation_only")
        self.assertIn("不证明", result["note"])

    def test_timeout_message_says_observation_window(self):
        ros = FakeRos(
            errors={
                "/display_node/status": VbotError(
                    Code.AGENT_TIMEOUT, "等待话题 /display_node/status 超时"
                )
            }
        )
        error = _error(self, peripherals.display_status, ros)
        self.assertEqual(error.code, Code.AGENT_TIMEOUT)
        self.assertIn("观察窗口", error.message)
        self.assertNotIn("结果未知", error.message)

    def test_missing_data_field_is_protocol_error(self):
        ros = FakeRos(
            samples={"/display_node/status": {"sample": {"has_aorta_header": True}, "age_ms": 5}}
        )
        error = _error(self, peripherals.display_status, ros)
        self.assertEqual(error.code, Code.PROTOCOL_ERROR)

    def test_non_string_data_is_protocol_error(self):
        ros = FakeRos(
            samples={"/display_node/status": {"sample": {"data": 123}, "age_ms": 5}}
        )
        error = _error(self, peripherals.display_status, ros)
        self.assertEqual(error.code, Code.PROTOCOL_ERROR)


class LightStatusTests(unittest.TestCase):
    def test_parses_documented_fields(self):
        ros = FakeRos()
        result = peripherals.light_status(ros)
        call = ros.calls[0]
        self.assertEqual(call["name"], "/light_node/status")
        self.assertEqual(call["type"], "peripheral_msgs/srv/GetLightStatus")
        self.assertEqual(call["fields"], {})
        self.assertEqual(call["timeout"], 5.0)  # routes.json L332
        self.assertEqual(result["current_mode"], 2)
        self.assertEqual(result["mode_name"], "BREATHING")
        self.assertEqual(result["current_rgb"], [0, 128, 255])
        self.assertEqual(result["current_brightness"], 200)
        self.assertEqual(result["current_speed"], 1.5)
        self.assertTrue(result["is_enabled"])
        self.assertEqual(result["missing"], [])
        self.assertEqual(result["completion"], "observation_only")

    def test_missing_fields_are_none_not_zero(self):
        ros = FakeRos(responses={"/light_node/status": {"success": True, "message": "ok"}})
        result = peripherals.light_status(ros)
        self.assertIsNone(result["is_enabled"])
        self.assertIsNone(result["current_mode"])
        self.assertIsNone(result["current_rgb"])
        self.assertIsNone(result["current_brightness"])
        self.assertIsNone(result["current_speed"])
        self.assertIn("current_brightness", result["missing"])

    def test_rejection_is_service_rejected(self):
        ros = FakeRos(
            responses={"/light_node/status": {"success": False, "message": "unavailable"}}
        )
        error = _error(self, peripherals.light_status, ros)
        self.assertEqual(error.code, Code.SERVICE_REJECTED)

    def test_bad_field_type_is_protocol_error(self):
        ros = FakeRos(
            responses={
                "/light_node/status": {"success": True, "message": "ok", "current_mode": 999}
            }
        )
        error = _error(self, peripherals.light_status, ros)
        self.assertEqual(error.code, Code.PROTOCOL_ERROR)


class RoutingContractTests(unittest.TestCase):
    def test_every_route_constant_has_name_type_and_documented_timeout(self):
        expected = {
            "ROUTE_SET_SPEAK": ("/set_speak", "function_msgs/srv/SetSpeak", 5000),
            "ROUTE_VOLUME_CONTROL": (
                "/volume_control",
                "speech_msgs/srv/VolumeControl",
                5000,
            ),
            "ROUTE_PLAY_EMOTION": (
                "/display_node/play_emotion",
                "peripheral_msgs/srv/PlayEmotion",
                5000,
            ),
            "ROUTE_GET_SUPPORTED_EMOTIONS": (
                "/display_node/get_supported_emotions",
                "peripheral_msgs/srv/GetSupportedEmotions",
                5000,
            ),
            "ROUTE_LIGHT_CONTROL": (
                "/light_node/control",
                "peripheral_msgs/srv/LightControl",
                5000,
            ),
            "ROUTE_LIGHT_GRADIENT": (
                "/light_node/gradient",
                "peripheral_msgs/srv/LightGradient",
                5000,
            ),
            "ROUTE_DISPLAY_IMGS": (
                "/display_node/display_imgs",
                "peripheral_msgs/srv/DisplayImgs",
                8000,
            ),
            "ROUTE_LIGHT_STATUS": (
                "/light_node/status",
                "peripheral_msgs/srv/GetLightStatus",
                5000,
            ),
            "ROUTE_DISPLAY_STATUS": (
                "/display_node/status",
                "aorta_msgs/msg/DisplayStatus",
                3000,
            ),
        }
        self.assertEqual(len(expected), 9)
        for constant, (name, type_str, timeout_ms) in expected.items():
            route = getattr(peripherals, constant)
            self.assertEqual(route["name"], name, constant)
            self.assertEqual(route["type"], type_str, constant)
            self.assertEqual(route["timeout_ms"], timeout_ms, constant)

    def test_enums_match_upstream_service_comments(self):
        self.assertEqual(peripherals.SPEAK_MODE_MACHINE_LANGUAGE, 0)
        self.assertEqual(peripherals.SPEAK_MODE_HUMAN_VOICE, 1)
        self.assertEqual(peripherals.LIGHT_MODE_CIRCLE_AND_FLASH, 4)
        self.assertEqual(peripherals.LIGHT_MODE_CUSTOM_MIN, 8)
        self.assertEqual(peripherals.LIGHT_MODE_CUSTOM_MAX, 247)
        self.assertEqual(peripherals.LIGHT_MODE_OTA_PROGRESS, 248)
        self.assertEqual(peripherals.LIGHT_MODE_CHARGING_PROGRESS, 249)
        self.assertEqual(peripherals.EMOTION_DURATION_RESTORE_DEFAULT, -1)

    def test_wiring_matches_route_constants(self):
        wiring = peripherals.WIRING
        for name, entry in wiring.items():
            self.assertIn(entry["handler"], peripherals.__dict__.values(), name)
            self.assertIn(entry["access_level"], ("L1", "L2"), name)
            self.assertGreater(entry["timeout_ms"], 0, name)
        self.assertEqual(wiring["audio.speak"]["routes"], ("/set_speak",))
        self.assertEqual(wiring["audio.volume"]["routes"], ("/volume_control",))
        self.assertEqual(
            wiring["system.display_images"]["timeout_ms"],
            peripherals.ROUTE_DISPLAY_IMGS["timeout_ms"],
        )
        self.assertEqual(wiring["system.display_images"]["access_level"], "L2")
        self.assertEqual(wiring["system.emotions"]["access_level"], "L1")
        self.assertEqual(wiring["system.light_status"]["access_level"], "L1")
        self.assertEqual(wiring["system.display_status"]["access_level"], "L1")

    def test_legacy_aliases_are_the_same_objects(self):
        # 任务书里用过 emotion/supported_emotions/ear_light/gradient 四个旧名字。
        self.assertIs(peripherals.emotion, peripherals.play_emotion)
        self.assertIs(peripherals.supported_emotions, peripherals.get_supported_emotions)
        self.assertIs(peripherals.ear_light, peripherals.set_ear_light)
        self.assertIs(peripherals.gradient, peripherals.set_light_gradient)
        for name in ("emotion", "supported_emotions", "ear_light", "gradient"):
            self.assertIn(name, peripherals.__all__)


class ReadOnlyBehaviourTests(unittest.TestCase):
    def test_read_only_capabilities_never_send_control_fields(self):
        ros = FakeRos(samples={"/display_node/status": DISPLAY_SAMPLE})
        peripherals.get_supported_emotions(ros)
        peripherals.display_status(ros)
        peripherals.light_status(ros)
        by_name = {call["name"]: call for call in ros.calls}
        self.assertEqual(by_name["/display_node/get_supported_emotions"]["fields"], {})
        self.assertEqual(by_name["/light_node/status"]["fields"], {})
        self.assertEqual(len(ros.waits), 1)

    def test_secret_leak_guard_no_payload_in_returned_result(self):
        # 返回结果不应把整块图像/文本原样抄回去（协议帧有上限），只给摘要与预览。
        ros = FakeRos()
        result = peripherals.display_images(
            ros, {"images": [{"width": 480, "height": 854, "data": JPEG}]}
        )
        self.assertNotIn("data", result["images"][0])
        self.assertIn("sha256", result["images"][0])
        long_text = "字" * 200
        speak_result = peripherals.speak(FakeRos(), {"text": long_text})
        self.assertLess(len(speak_result["text_preview"]), len(long_text))
        self.assertEqual(speak_result["text_chars"], 200)
        self.assertNotIn("human_language_text", speak_result)


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
