"""SLAM 能力（``vbotkit.device.slam``）的离线测试。

用假 ROS 后端返回构造好的样本，验证：

- 路由 topic/类型/QoS 与 timeout 与 ``schemas/ros2/routes.json`` 一致；
- 枚举数值 + 名称、必填字段缺失/非数值/NaN 一律报错，不用默认值顶替；
- 样本过期走 ``STREAM_GAP``，调用方参数非法走 ``BAD_REQUEST``；
- 模式切换只把 ``accepted=true`` 当“入队”，返回固定
  ``completion="action_continues"``，拒绝时抛 ``SERVICE_REJECTED``；
- 栅格 PNG 的魔数/base64/sha256/format 元数据校验；
- QueryMap 的 FOV/PIXEL 互斥、PointCloud2 XYZI 解码与截断。

全部测试不连接设备、不产生运动。
"""

from __future__ import annotations

import base64
import hashlib
import os
import struct
import sys
import unittest
from unittest import mock

# 允许在未安装 vbotkit 的机器上直接 `python3 -m unittest discover -s tests`。
sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src")
)

from vbotkit.device import slam  # noqa: E402
from vbotkit.errors import Code, VbotError  # noqa: E402

STATUS_STAMP = {"sec": 1764550000, "nanosec": 500}
ODOM_STAMP = {"sec": 1764550000, "nanosec": 400000000}
TILE_STAMP = {"sec": 1764550000, "nanosec": 200000000}
STATUS_STAMP_NS = STATUS_STAMP["sec"] * 1000000000 + STATUS_STAMP["nanosec"]
ODOM_STAMP_NS = ODOM_STAMP["sec"] * 1000000000 + ODOM_STAMP["nanosec"]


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


def _status(**overrides):
    sample = {
        "header": {"stamp": dict(STATUS_STAMP)},
        "operation_mode": 2,
        "odom_status": 2,
        "odom_status_seq": 7,
        "map_status": 1,
        "loc_status": 2,
        "cloud_sync_status": 0,
        "cloud_sync_map_name": "",
        "tracking_quality": 0.9,
        "context": "mapping",
        "map_id": 3,
        "mileage": 12.5,
        "accumulated_mileage": 30.0,
        "current_map_name": "edu_lab_1f",
        "num_keyframes": 42,
        "num_landmarks": 900,
        "process_time": 0.02,
        "cpu_usage": 0.4,
        "mem_usage": 0.3,
        "gps_align_status": 0,
    }
    sample.update(overrides)
    return sample


def _odometry(**overrides):
    sample = {
        "header": {"stamp": dict(ODOM_STAMP)},
        "child_frame_id": "body",
        "pose": {
            "pose": {
                "position": {"x": 1.5, "y": -2.0, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            },
            "covariance": [0.0] * 36,
        },
        "twist": {
            "twist": {
                "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
            },
            "covariance": [0.0] * 36,
        },
    }
    sample.update(overrides)
    return sample


def _composite_odometry():
    return _odometry(
        body_position_in_map={"x": 3.0, "y": 4.0, "z": 0.1},
        body_orientation_in_map={"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        head_position_in_body={"x": 0.2, "y": 0.0, "z": 0.3},
        head_orientation_in_body={"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
    )


def _cloud(points, *, frame_id="map", include_intensity=True, bigendian=False,
           width=None, height=1, names=None):
    """构造 sensor_msgs/PointCloud2 的 JSON 形态（float32 XYZI）。"""
    names = names or (["x", "y", "z"] + (["intensity"] if include_intensity else []))
    fields = [
        {"name": name, "offset": 4 * index, "datatype": 7, "count": 1}
        for index, name in enumerate(names)
    ]
    prefix = ">" if bigendian else "<"
    layout = struct.Struct(prefix + "f" * len(names))
    data = b"".join(layout.pack(*tuple(row)[: len(names)]) for row in points)
    point_step = 4 * len(names)
    return {
        "header": {"stamp": {"sec": 1764550000, "nanosec": 100000000}},
        "frame_id": frame_id,
        "height": height,
        "width": len(points) if width is None else width,
        "fields": fields,
        "is_bigendian": bigendian,
        "point_step": point_step,
        "row_step": point_step * (len(points) if width is None else width),
        "data": data,
        "is_dense": True,
    }


def _query_response(cloud=None, **overrides):
    response = {
        "success": True,
        "error_code": 0,
        "message": "",
        "header": {"stamp": {"sec": 1764550000, "nanosec": 100000000}},
        "cloud": cloud if cloud is not None else _cloud(
            [(1.0, 2.0, 3.0, 0.5)]
        ),
        "point_count_raw": 1,
        "point_count_after_filter": 1,
        "matched_time_diff_ms": 5.0,
    }
    response.update(overrides)
    return response


class SlamTestBase(unittest.TestCase):
    def assert_error(self, code, func, *args, **kwargs):
        with self.assertRaises(VbotError) as ctx:
            func(*args, **kwargs)
        self.assertEqual(ctx.exception.code, code, str(ctx.exception))
        return ctx.exception


class SlamStatusTests(SlamTestBase):
    def _ros(self, status=None, odometry=None, status_age=0, odom_age=0):
        return FakeRos(
            samples={
                "/slam/status": (status if status is not None else _status(), status_age),
                "/odometry": (
                    odometry if odometry is not None else _odometry(),
                    odom_age,
                ),
            }
        )

    def test_route_qos_and_combined_view(self):
        ros = self._ros()
        result = slam.slam_status(ros)

        self.assertEqual(
            ros.sample_calls[0],
            (
                "/slam/status",
                "slam_msgs/msg/SlamStatus",
                {
                    "reliability": "reliable",
                    "durability": "transient_local",
                    "history": "keep_last",
                    "depth": 1,
                },
                5.0,
            ),
        )
        self.assertEqual(ros.sample_calls[1][0], "/odometry")
        self.assertEqual(ros.sample_calls[1][1], "nav_msgs/msg/Odometry")
        self.assertEqual(ros.sample_calls[1][2]["reliability"], "best_effort")
        self.assertEqual(ros.sample_calls[1][2]["depth"], 5)
        self.assertEqual(ros.sample_calls[1][3], 5.0)

        status = result["status"]
        self.assertEqual(status["operation_mode"], {"value": 2, "name": "MODE_MAPPING", "known": True})
        self.assertEqual(status["odom_status"]["name"], "ODOM_STATUS_TRACKING")
        self.assertEqual(status["map_status"]["name"], "MAP_STATUS_MAPPING")
        self.assertEqual(status["loc_status"]["name"], "LOC_STATUS_WAITING")
        self.assertEqual(status["current_map_name"], "edu_lab_1f")
        self.assertEqual(status["num_keyframes"], 42)
        self.assertEqual(status["header_stamp_ns"], STATUS_STAMP_NS)
        self.assertEqual(status["sensor_timestamp_ns"], STATUS_STAMP_NS)
        self.assertIn("header.stamp", status["sensor_timestamp_source"])

        odometry = result["odometry"]
        self.assertEqual(
            odometry["body_in_map_source"], "nav_msgs/msg/Odometry.pose.pose"
        )
        self.assertAlmostEqual(odometry["body_in_map"]["position"]["x"], 1.5)
        self.assertAlmostEqual(odometry["body_in_map"]["position"]["y"], -2.0)
        self.assertEqual(odometry["body_in_map"]["orientation"]["w"], 1.0)
        self.assertIsNone(odometry["head_in_body"])
        self.assertEqual(odometry["head_in_body_status"], "unavailable")
        self.assertEqual(odometry["header_stamp_ns"], ODOM_STAMP_NS)

        self.assertFalse(result["localization_ready"])
        self.assertEqual(result["age_ms"], 0)
        self.assertEqual(result["ages_ms"], {"status": 0, "odometry": 0})
        self.assertTrue(any("nav_msgs/msg/Odometry" in item for item in result["warnings"]))
        self.assertTrue(any("head_*_in_body" in item for item in result["warnings"]))

    def test_composite_body_and_head_pose_used_when_present(self):
        result = slam.slam_status(self._ros(odometry=_composite_odometry()))
        odometry = result["odometry"]
        self.assertIn("body_position_in_map", odometry["body_in_map_source"])
        self.assertAlmostEqual(odometry["body_in_map"]["position"]["x"], 3.0)
        self.assertAlmostEqual(odometry["body_in_map"]["position"]["y"], 4.0)
        self.assertEqual(odometry["head_in_body_status"], "available")
        self.assertAlmostEqual(odometry["head_in_body"]["position"]["z"], 0.3)
        self.assertFalse(any("nav_msgs/msg/Odometry" in item for item in result["warnings"]))

    def test_partial_body_pair_is_protocol_error(self):
        odometry = _odometry(body_position_in_map={"x": 1.0, "y": 2.0, "z": 0.0})
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(odometry=odometry))

    def test_partial_head_pair_is_protocol_error(self):
        odometry = _odometry(head_orientation_in_body={"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0})
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(odometry=odometry))

    def test_missing_required_status_field(self):
        status = _status()
        status.pop("map_status")
        error = self.assert_error(
            Code.PROTOCOL_ERROR, slam.slam_status, self._ros(status=status)
        )
        self.assertIn("map_status", str(error))

    def test_missing_header_stamp_is_error(self):
        status = _status(header={})
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(status=status))

    def test_zero_header_stamp_is_error(self):
        status = _status(header={"stamp": {"sec": 0, "nanosec": 0}})
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(status=status))

    def test_nan_tracking_quality_is_error(self):
        status = _status(tracking_quality=float("nan"))
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(status=status))

    def test_nonfinite_marker_is_error(self):
        status = _status(tracking_quality={"nonfinite": "nan"})
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(status=status))

    def test_unknown_enum_value_returned_with_warning(self):
        result = slam.slam_status(self._ros(status=_status(operation_mode=9)))
        self.assertEqual(result["status"]["operation_mode"]["value"], 9)
        self.assertEqual(result["status"]["operation_mode"]["name"], "UNKNOWN_9")
        self.assertFalse(result["status"]["operation_mode"]["known"])
        self.assertTrue(any("未定义的枚举值 9" in item for item in result["warnings"]))

    def test_missing_current_map_name_is_error(self):
        status = _status()
        status.pop("current_map_name")
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(status=status))

    def test_negative_keyframe_count_is_error(self):
        self.assert_error(
            Code.PROTOCOL_ERROR,
            slam.slam_status,
            self._ros(status=_status(num_keyframes=-1)),
        )

    def test_stale_status_is_stream_gap(self):
        ros = self._ros(status_age=5000)
        error = self.assert_error(Code.STREAM_GAP, slam.slam_status, ros)
        self.assertIn("/slam/status", str(error))
        self.assertEqual(error.detail["age_ms"], 5000)

    def test_stale_odometry_is_stream_gap(self):
        self.assert_error(Code.STREAM_GAP, slam.slam_status, self._ros(odom_age=1600))

    def test_max_age_ms_argument_relaxes_freshness(self):
        result = slam.slam_status(self._ros(odom_age=4000), {"max_age_ms": 5000})
        self.assertEqual(result["ages_ms"]["odometry"], 4000)

    def test_invalid_max_age_ms_is_bad_request(self):
        self.assert_error(
            Code.BAD_REQUEST, slam.slam_status, self._ros(), {"max_age_ms": 10}
        )

    def test_sample_without_age_ms_is_protocol_error(self):
        class NoAgeRos:
            def wait_sample(self, topic, type_str, qos, timeout):
                return {"sample": _status()}

        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, NoAgeRos())

    def test_sample_without_sample_key_is_protocol_error(self):
        class NoSampleRos:
            def wait_sample(self, topic, type_str, qos, timeout):
                return {"age_ms": 0}

        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, NoSampleRos())

    def test_odometry_without_pose_is_protocol_error(self):
        odometry = _odometry()
        odometry.pop("pose")
        self.assert_error(Code.PROTOCOL_ERROR, slam.slam_status, self._ros(odometry=odometry))

    def test_localization_ready_requires_all_three_checks(self):
        ready = slam.slam_status(
            self._ros(
                status=_status(operation_mode=3, loc_status=3, odom_status=2)
            )
        )
        self.assertTrue(ready["localization_ready"])

        not_ready = slam.slam_status(
            self._ros(
                status=_status(operation_mode=3, loc_status=3, odom_status=3)
            )
        )
        self.assertFalse(not_ready["localization_ready"])

    def test_status_and_odometry_skew_warning(self):
        result = slam.slam_status(self._ros(status_age=0, odom_age=400))
        self.assertEqual(result["skew_ms"], 400)
        self.assertTrue(any("不是同一刻" in item for item in result["warnings"]))

    def test_ros_error_propagates(self):
        error = VbotError(Code.STREAM_GAP, "no samples", stage=None)
        ros = FakeRos(errors={"/slam/status": error})
        with self.assertRaises(VbotError) as ctx:
            slam.slam_status(ros)
        self.assertIs(ctx.exception, error)

    def test_timeout_override_passed_to_backend(self):
        ros = self._ros()
        slam.slam_status(ros, {"timeout_ms": 1000})
        self.assertEqual(ros.sample_calls[0][3], 1.0)


class SlamSetModeTests(SlamTestBase):
    def _ros(self, **response):
        payload = {"accepted": True, "message": "queued", "server_task_id": 11}
        payload.update(response)
        return FakeRos(responses={"/slam/set_slam_mode": payload})

    def _call(self, args, ros=None):
        ros = ros or self._ros()
        result = slam.slam_set_mode(ros, args)
        return result, ros

    def test_enter_odometry_request_shape(self):
        result, ros = self._call({"mode": 1})
        self.assertEqual(
            result["request"],
            {"mode": 1, "map_name": "", "request_reloc": False},
        )
        self.assertEqual(result["intent"], "enter_odometry")
        self.assertEqual(result["completion"], "action_continues")
        self.assertIn("入队", result["accepted_means"])
        self.assertEqual(result["expected_status"]["operation_mode"]["value"], 1)
        self.assertTrue(ros.service_calls[0][0] == "/slam/set_slam_mode")
        self.assertEqual(ros.service_calls[0][1], "slam_msgs/srv/SetSlamMode")
        self.assertEqual(ros.service_calls[0][2], result["request"])
        self.assertEqual(ros.service_calls[0][3], 5.0)

    def test_start_mapping_intent(self):
        result, _ = self._call({"mode": 2})
        self.assertEqual(result["intent"], "start_mapping")
        self.assertEqual(result["expected_status"]["map_status"]["value"], 1)
        self.assertEqual(result["request"]["map_name"], "")
        self.assertTrue(any("建图" in item for item in result["notes"]))

    def test_stop_mapping_and_save_intent(self):
        result, _ = self._call({"mode": 2, "map_name": "edu_lab_1f"})
        self.assertEqual(result["intent"], "stop_mapping_and_save")
        self.assertEqual(result["expected_status"]["map_status"]["value"], 4)
        self.assertEqual(
            result["expected_status"]["current_map_name"], "edu_lab_1f"
        )
        self.assertEqual(result["request"]["map_name"], "edu_lab_1f")

    def test_load_map_and_localize_intent(self):
        result, _ = self._call(
            {"mode": 3, "map_name": "edu_lab_1f", "request_reloc": True}
        )
        self.assertEqual(result["intent"], "load_map_and_localize")
        self.assertEqual(result["expected_status"]["loc_status"]["value"], 3)
        self.assertEqual(result["request"]["request_reloc"], True)
        self.assertFalse(result["warnings"])

    def test_reuse_loaded_map_intent(self):
        result, _ = self._call({"mode": 3})
        self.assertEqual(result["intent"], "reuse_loaded_map")
        self.assertEqual(result["expected_status"]["operation_mode"]["value"], 3)
        self.assertTrue(any("已加载地图" in item for item in result["notes"]))

    def test_odometry_mode_rejects_map_name(self):
        self.assert_error(
            Code.BAD_REQUEST, slam.slam_set_mode, self._ros(), {"mode": 1, "map_name": "x"}
        )

    def test_illegal_map_name_characters(self):
        for name in ("lab/1", "../x", "a b", "地图"):
            with self.subTest(name=name):
                self.assert_error(
                    Code.BAD_REQUEST,
                    slam.slam_set_mode,
                    self._ros(),
                    {"mode": 2, "map_name": name},
                )

    def test_invalid_mode_values(self):
        for args in ({}, {"mode": 0}, {"mode": 4}, {"mode": "2"}, {"mode": True}):
            with self.subTest(args=args):
                self.assert_error(Code.BAD_REQUEST, slam.slam_set_mode, self._ros(), args)

    def test_accepted_false_is_service_rejected(self):
        ros = self._ros(accepted=False, message="busy")
        error = self.assert_error(
            Code.SERVICE_REJECTED, slam.slam_set_mode, ros, {"mode": 3, "map_name": "lab"}
        )
        self.assertEqual(error.detail["response"]["message"], "busy")
        self.assertEqual(error.detail["request"]["map_name"], "lab")

    def test_missing_accepted_is_protocol_error(self):
        ros = FakeRos(
            responses={"/slam/set_slam_mode": {"message": "x", "server_task_id": 0}}
        )
        self.assert_error(
            Code.PROTOCOL_ERROR, slam.slam_set_mode, ros, {"mode": 2}
        )

    def test_aorta_status_nonzero_rejects(self):
        ros = self._ros(accepted=True, status=5)
        error = self.assert_error(
            Code.SERVICE_REJECTED, slam.slam_set_mode, ros, {"mode": 2}
        )
        self.assertEqual(error.detail["response"]["status"]["name"], "REJECTED")

    def test_aorta_status_success_is_fine(self):
        ros = self._ros(accepted=True, status=0)
        result = slam.slam_set_mode(ros, {"mode": 2})
        self.assertEqual(result["response"]["status"]["name"], "SUCCESS")

    def test_request_reloc_outside_localization_warns(self):
        result, _ = self._call({"mode": 2, "request_reloc": True})
        self.assertTrue(any("request_reloc" in item for item in result["warnings"]))

    def test_client_fields_are_forwarded(self):
        result, _ = self._call(
            {"mode": 3, "map_name": "lab", "client_id": "cli", "client_req_id": 9}
        )
        self.assertEqual(result["request"]["client_id"], "cli")
        self.assertEqual(result["request"]["client_req_id"], 9)

    def test_bad_client_req_id_is_bad_request(self):
        self.assert_error(
            Code.BAD_REQUEST,
            slam.slam_set_mode,
            self._ros(),
            {"mode": 2, "client_req_id": -1},
        )

    def test_message_missing_defaults_to_empty_string(self):
        ros = FakeRos(responses={"/slam/set_slam_mode": {"accepted": True}})
        result = slam.slam_set_mode(ros, {"mode": 2})
        self.assertEqual(result["response"]["message"], "")
        self.assertIsNone(result["response"]["server_task_id"])

    def test_timeout_override(self):
        ros = self._ros()
        slam.slam_set_mode(ros, {"mode": 2, "timeout_ms": 1000})
        self.assertEqual(ros.service_calls[0][3], 1.0)


class MapTileTests(SlamTestBase):
    PNG = slam.PNG_MAGIC + b"\x00" * 64

    def _ros(self, data=None, fmt="png;resolution=0.050000;x_min=-10.500000;y_min=-20.250000",
             age=0, timestamp=None, frame_id="map"):
        sample = {
            "timestamp": dict(TILE_STAMP) if timestamp is None else timestamp,
            "frame_id": frame_id,
            "data": self.PNG if data is None else data,
            "format": fmt,
        }
        return FakeRos(samples={"/grid_map/compressed": (sample, age)})

    def test_route_qos_and_png_payload(self):
        ros = self._ros()
        result = slam.map_tile(ros)
        self.assertEqual(
            ros.sample_calls[0],
            (
                "/grid_map/compressed",
                "foxglove_msgs/msg/CompressedImage",
                {
                    "reliability": "best_effort",
                    "durability": "volatile",
                    "history": "keep_last",
                    "depth": 1,
                },
                5.0,
            ),
        )
        self.assertEqual(result["png"]["bytes"], len(self.PNG))
        self.assertEqual(
            result["png"]["sha256"], hashlib.sha256(self.PNG).hexdigest()
        )
        self.assertEqual(base64.b64decode(result["png"]["base64"]), self.PNG)
        self.assertEqual(result["map"]["media_type"], "png")
        self.assertAlmostEqual(result["map"]["resolution"], 0.05)
        self.assertAlmostEqual(result["map"]["x_min"], -10.5)
        self.assertAlmostEqual(result["map"]["y_min"], -20.25)
        self.assertEqual(result["frame_id"], "map")
        self.assertEqual(
            result["timestamp_ns"],
            TILE_STAMP["sec"] * 1000000000 + TILE_STAMP["nanosec"],
        )
        self.assertEqual(result["age_ms"], 0)
        self.assertFalse(result["warnings"])

    def test_accepts_base64_string_payload(self):
        encoded = base64.b64encode(self.PNG).decode("ascii")
        result = slam.map_tile(self._ros(data=encoded))
        self.assertEqual(result["png"]["sha256"], hashlib.sha256(self.PNG).hexdigest())

    def test_extra_format_keys_are_preserved(self):
        result = slam.map_tile(
            self._ros(fmt="png;resolution=0.05;x_min=0;y_min=0;origin=flip")
        )
        self.assertEqual(result["map"]["extras"], {"origin": "flip"})

    def test_empty_data_is_error(self):
        self.assert_error(Code.PROTOCOL_ERROR, slam.map_tile, self._ros(data=b""))

    def test_non_png_payload_is_error(self):
        self.assert_error(
            Code.PROTOCOL_ERROR, slam.map_tile, self._ros(data=b"\xff\xd8\xff\xe0junk")
        )

    def test_oversized_png_is_error(self):
        big = slam.PNG_MAGIC + b"\x00" * 64
        with mock.patch.object(slam, "MAX_MAP_PNG_BYTES", len(big) - 1):
            self.assert_error(Code.PROTOCOL_ERROR, slam.map_tile, self._ros(data=big))

    def test_length_only_payload_is_error(self):
        self.assert_error(
            Code.PROTOCOL_ERROR, slam.map_tile, self._ros(data={"bytes_len": 128})
        )

    def test_missing_format_is_error(self):
        sample = {
            "timestamp": dict(TILE_STAMP),
            "frame_id": "map",
            "data": self.PNG,
        }
        ros = FakeRos(samples={"/grid_map/compressed": (sample, 0)})
        self.assert_error(Code.PROTOCOL_ERROR, slam.map_tile, ros)

    def test_non_numeric_metadata_is_error(self):
        self.assert_error(
            Code.PROTOCOL_ERROR,
            slam.map_tile,
            self._ros(fmt="png;resolution=abc"),
        )

    def test_wrong_media_type_is_error(self):
        self.assert_error(
            Code.PROTOCOL_ERROR,
            slam.map_tile,
            self._ros(fmt="jpeg;resolution=0.05"),
        )

    def test_missing_metadata_warns(self):
        result = slam.map_tile(self._ros(fmt="png"))
        self.assertIsNone(result["map"]["resolution"])
        self.assertIsNone(result["map"]["x_min"])
        self.assertTrue(
            any("resolution/x_min/y_min" in item for item in result["warnings"])
        )

    def test_negative_resolution_warns(self):
        result = slam.map_tile(self._ros(fmt="png;resolution=-0.1"))
        self.assertTrue(any("resolution" in item for item in result["warnings"]))

    def test_missing_timestamp_warns(self):
        sample = {
            "frame_id": "map",
            "data": self.PNG,
            "format": "png;resolution=0.05;x_min=0;y_min=0",
        }
        ros = FakeRos(samples={"/grid_map/compressed": (sample, 0)})
        result = slam.map_tile(ros)
        self.assertIsNone(result["timestamp_ns"])
        self.assertTrue(any("timestamp" in item for item in result["warnings"]))

    def test_zero_timestamp_warns(self):
        result = slam.map_tile(
            self._ros(timestamp={"sec": 0, "nanosec": 0})
        )
        self.assertIsNone(result["timestamp_ns"])

    def test_stale_tile_is_stream_gap(self):
        self.assert_error(Code.STREAM_GAP, slam.map_tile, self._ros(age=4000))

    def test_max_age_ms_argument(self):
        result = slam.map_tile(self._ros(age=4000), {"max_age_ms": 5000})
        self.assertEqual(result["age_ms"], 4000)

    def test_timeout_override(self):
        ros = self._ros()
        slam.map_tile(ros, {"timeout_ms": 1000})
        self.assertEqual(ros.sample_calls[0][3], 1.0)


class QueryMapTests(SlamTestBase):
    def _ros(self, response=None, odometry=None, odom_age=0):
        payload = response if response is not None else _query_response()
        return FakeRos(
            responses={"/slam/query_map": payload},
            samples={
                "/odometry": (
                    odometry if odometry is not None else _odometry(),
                    odom_age,
                )
            },
        )

    def _fov_args(self, **overrides):
        args = {"mode": "FOV", "hor_fov_deg": 60.0, "ver_fov_deg": 40.0}
        args.update(overrides)
        return args

    def test_fov_success_decodes_cloud(self):
        cloud = _cloud([(1.0, 2.0, 3.0, 0.5), (-1.0, -2.0, -3.0, 0.25)])
        ros = self._ros(response=_query_response(cloud=cloud))
        result = slam.query_map(ros, self._fov_args(stamp_ns=STATUS_STAMP_NS))

        call = ros.service_calls[0]
        self.assertEqual(call[0], "/slam/query_map")
        self.assertEqual(call[1], "slam_msgs/srv/QueryMap")
        self.assertEqual(call[3], 8.0)
        request = call[2]
        self.assertEqual(request["mode"], 0)
        self.assertEqual(request["camera_id"], 0)
        self.assertAlmostEqual(request["hor_fov"], 60.0)
        self.assertAlmostEqual(request["ver_fov"], 40.0)
        self.assertEqual(request["max_points"], 1000)
        self.assertNotIn("radius", request)
        self.assertNotIn("pixel", request)
        self.assertEqual(request["stamp"], {"sec": 1764550000, "nanosec": 500})

        self.assertEqual(result["query"]["mode_name"], "FOV")
        self.assertEqual(result["query"]["stamp_source"], "request.stamp_ns")
        self.assertIsNone(result["age_ms"])
        self.assertEqual(result["point_count"], 2)
        self.assertFalse(result["truncated"])
        self.assertAlmostEqual(result["points"][0]["x"], 1.0, places=5)
        self.assertAlmostEqual(result["points"][0]["intensity"], 0.5, places=5)
        self.assertAlmostEqual(result["points"][1]["z"], -3.0, places=5)
        self.assertEqual(result["response"]["error_code"]["name"], "ERROR_CODE_OK")
        self.assertEqual(result["frame_id"], "map")

    def test_pixel_mode_request(self):
        ros = self._ros()
        result = slam.query_map(
            ros,
            {"mode": "PIXEL", "pixel_x": 320, "pixel_y": 240, "pixel_depth": 1.5},
        )
        request = ros.service_calls[0][2]
        self.assertEqual(request["mode"], 1)
        self.assertEqual(request["pixel"], {"x": 320.0, "y": 240.0, "z": 1.5})
        self.assertNotIn("hor_fov", request)
        self.assertEqual(result["query"]["mode_name"], "PIXEL")

    def test_pixel_depth_defaults_to_minus_one(self):
        ros = self._ros()
        slam.query_map(ros, {"pixel_x": 10, "pixel_y": 20})
        request = ros.service_calls[0][2]
        self.assertEqual(request["pixel"], {"x": 10.0, "y": 20.0, "z": -1.0})

    def test_mode_inferred_from_parameters(self):
        ros = self._ros()
        slam.query_map(ros, {"pixel_x": 1, "pixel_y": 2})
        self.assertEqual(ros.service_calls[0][2]["mode"], 1)

        ros = self._ros()
        slam.query_map(ros, {"hor_fov_deg": 30, "ver_fov_deg": 20})
        self.assertEqual(ros.service_calls[0][2]["mode"], 0)

    def test_fov_and_pixel_parameters_are_mutually_exclusive(self):
        for args in (
            {"mode": "FOV", "hor_fov_deg": 30, "ver_fov_deg": 20, "pixel_x": 1},
            {"mode": "PIXEL", "pixel_x": 1, "pixel_y": 2, "hor_fov_deg": 30},
            {"hor_fov_deg": 30, "ver_fov_deg": 20, "pixel_x": 1, "pixel_y": 2},
        ):
            with self.subTest(args=args):
                self.assert_error(Code.BAD_REQUEST, slam.query_map, self._ros(), args)

    def test_missing_query_parameters_is_bad_request(self):
        self.assert_error(Code.BAD_REQUEST, slam.query_map, self._ros(), {})

    def test_radius_is_rejected(self):
        error = self.assert_error(
            Code.BAD_REQUEST,
            slam.query_map,
            self._ros(),
            self._fov_args(radius=1.0),
        )
        self.assertIn("radius", str(error))

    def test_fov_range_validation(self):
        for value in (0.0, -1.0, 180.5):
            with self.subTest(value=value):
                self.assert_error(
                    Code.BAD_REQUEST,
                    slam.query_map,
                    self._ros(),
                    self._fov_args(hor_fov_deg=value),
                )

    def test_invalid_mode_token(self):
        self.assert_error(
            Code.BAD_REQUEST,
            slam.query_map,
            self._ros(),
            self._fov_args(mode="SIDEWAYS"),
        )
        self.assert_error(
            Code.BAD_REQUEST,
            slam.query_map,
            self._ros(),
            self._fov_args(mode=2),
        )

    def test_dir_cam_accepts_dict_and_list(self):
        ros = self._ros()
        slam.query_map(ros, self._fov_args(dir_cam=[0.0, 0.0, 1.0]))
        self.assertEqual(ros.service_calls[0][2]["dir_cam"], {"x": 0.0, "y": 0.0, "z": 1.0})

        ros = self._ros()
        slam.query_map(ros, self._fov_args(dir_cam={"x": 0.0, "y": 0.0, "z": 1.0}))
        self.assertEqual(ros.service_calls[0][2]["dir_cam"], {"x": 0.0, "y": 0.0, "z": 1.0})

    def test_invalid_dir_cam_is_bad_request(self):
        self.assert_error(
            Code.BAD_REQUEST,
            slam.query_map,
            self._ros(),
            self._fov_args(dir_cam="up"),
        )

    def test_stamp_falls_back_to_fresh_odometry(self):
        ros = self._ros(odom_age=0)
        result = slam.query_map(ros, self._fov_args())
        self.assertEqual(ros.sample_calls[0][0], "/odometry")
        self.assertEqual(result["query"]["stamp_source"], "/odometry.header.stamp")
        self.assertEqual(result["query"]["stamp_ns"], ODOM_STAMP_NS)
        self.assertEqual(result["age_ms"], 0)

    def test_stale_odometry_for_stamp_fallback_is_stream_gap(self):
        self.assert_error(
            Code.STREAM_GAP, slam.query_map, self._ros(odom_age=5000), self._fov_args()
        )

    def test_invalid_stamp_ns_is_bad_request(self):
        for value in (0, -1, "now"):
            with self.subTest(value=value):
                self.assert_error(
                    Code.BAD_REQUEST,
                    slam.query_map,
                    self._ros(),
                    self._fov_args(stamp_ns=value),
                )

    def test_success_false_is_service_rejected(self):
        response = _query_response(success=False, error_code=3, message="no map")
        error = self.assert_error(
            Code.SERVICE_REJECTED,
            slam.query_map,
            self._ros(response=response),
            self._fov_args(),
        )
        self.assertEqual(
            error.detail["response"]["error_code"]["name"], "ERROR_CODE_NO_MAP_DATA"
        )

    def test_missing_success_is_protocol_error(self):
        response = _query_response()
        response.pop("success")
        self.assert_error(
            Code.PROTOCOL_ERROR, slam.query_map, self._ros(response=response), self._fov_args()
        )

    def test_missing_cloud_is_protocol_error(self):
        response = _query_response()
        response.pop("cloud")
        self.assert_error(
            Code.PROTOCOL_ERROR, slam.query_map, self._ros(response=response), self._fov_args()
        )

    def test_cloud_without_xyz_is_protocol_error(self):
        cloud = _cloud([(1.0, 2.0)], names=["x", "y"])
        self.assert_error(
            Code.PROTOCOL_ERROR,
            slam.query_map,
            self._ros(response=_query_response(cloud=cloud)),
            self._fov_args(),
        )

    def test_short_cloud_data_is_protocol_error(self):
        cloud = _cloud([(1.0, 2.0, 3.0, 0.5), (4.0, 5.0, 6.0, 0.6)])
        cloud["data"] = cloud["data"][:-8]
        self.assert_error(
            Code.PROTOCOL_ERROR,
            slam.query_map,
            self._ros(response=_query_response(cloud=cloud)),
            self._fov_args(),
        )

    def test_point_field_must_be_scalar(self):
        cloud = _cloud([(1.0, 2.0, 3.0, 0.5)])
        cloud["fields"][0]["count"] = 2
        self.assert_error(
            Code.PROTOCOL_ERROR,
            slam.query_map,
            self._ros(response=_query_response(cloud=cloud)),
            self._fov_args(),
        )

    def test_field_outside_point_step_is_protocol_error(self):
        cloud = _cloud([(1.0, 2.0, 3.0, 0.5)])
        cloud["point_step"] = 8
        self.assert_error(
            Code.PROTOCOL_ERROR,
            slam.query_map,
            self._ros(response=_query_response(cloud=cloud)),
            self._fov_args(),
        )

    def test_nonfinite_points_are_skipped(self):
        cloud = _cloud([(float("nan"), 1.0, 2.0, 0.5), (3.0, 4.0, 5.0, 0.6)])
        result = slam.query_map(
            self._ros(response=_query_response(cloud=cloud)), self._fov_args()
        )
        self.assertEqual(result["point_count"], 1)
        self.assertEqual(result["skipped_nonfinite"], 1)
        self.assertAlmostEqual(result["points"][0]["x"], 3.0, places=5)

    def test_cloud_is_truncated_to_decode_limit(self):
        total = slam.MAX_DECODE_POINTS + 100
        points = [(float(index), 0.0, 0.0, 0.0) for index in range(total)]
        result = slam.query_map(
            self._ros(response=_query_response(cloud=_cloud(points))), self._fov_args()
        )
        self.assertTrue(result["truncated"])
        self.assertEqual(result["point_count"], slam.MAX_DECODE_POINTS)
        self.assertEqual(result["point_count_cloud"], total)
        self.assertTrue(any("只解码前" in item for item in result["warnings"]))

    def test_missing_intensity_returns_null(self):
        cloud = _cloud([(1.0, 2.0, 3.0, 0.0)], include_intensity=False)
        cloud["fields"] = [
            {"name": "x", "offset": 0, "datatype": 7, "count": 1},
            {"name": "y", "offset": 4, "datatype": 7, "count": 1},
            {"name": "z", "offset": 8, "datatype": 7, "count": 1},
        ]
        cloud["point_step"] = 12
        cloud["row_step"] = 12
        result = slam.query_map(
            self._ros(response=_query_response(cloud=cloud)), self._fov_args()
        )
        self.assertIsNone(result["points"][0]["intensity"])
        self.assertTrue(any("intensity" in item for item in result["warnings"]))

    def test_big_endian_cloud_is_decoded(self):
        cloud = _cloud([(1.5, -2.5, 3.5, 0.25)], bigendian=True)
        self.assertTrue(cloud["is_bigendian"])
        result = slam.query_map(
            self._ros(response=_query_response(cloud=cloud)), self._fov_args()
        )
        self.assertAlmostEqual(result["points"][0]["x"], 1.5, places=5)
        self.assertAlmostEqual(result["points"][0]["y"], -2.5, places=5)

    def test_unknown_error_code_warns(self):
        response = _query_response(error_code=99)
        result = slam.query_map(
            self._ros(response=response), self._fov_args()
        )
        self.assertEqual(result["response"]["error_code"]["name"], "UNKNOWN_99")
        self.assertTrue(any("error_code 99" in item for item in result["warnings"]))

    def test_empty_cloud_returns_no_points(self):
        cloud = _cloud([])
        result = slam.query_map(
            self._ros(response=_query_response(cloud=cloud)), self._fov_args()
        )
        self.assertEqual(result["points"], [])
        self.assertEqual(result["point_count"], 0)

    def test_max_points_and_camera_id_are_validated(self):
        for args in (
            self._fov_args(max_points=0),
            self._fov_args(camera_id=-1),
            self._fov_args(camera_id=True),
        ):
            with self.subTest(args=args):
                self.assert_error(Code.BAD_REQUEST, slam.query_map, self._ros(), args)

    def test_timeout_override(self):
        ros = self._ros()
        slam.query_map(ros, self._fov_args(timeout_ms=1000))
        self.assertEqual(ros.service_calls[0][3], 1.0)


if __name__ == "__main__":
    unittest.main()
