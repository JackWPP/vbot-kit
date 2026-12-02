"""感知能力（``vbotkit.device.perception``）的离线测试。"""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from vbotkit.device import perception
from vbotkit.errors import Code, VbotError


class FakeRos:
    def __init__(self, samples=None, errors=None):
        self.samples = samples or {}
        self.errors = errors or {}
        self.sample_calls = []

    def wait_sample(self, topic, type_str, qos, timeout):
        self.sample_calls.append((topic, type_str, qos, timeout))
        if topic in self.errors:
            raise self.errors[topic]
        payload, age_ms = self.samples[topic]
        return {"sample": payload, "age_ms": age_ms}

    def call(self, name, type_str, fields, timeout):  # pragma: no cover - 本模块不用 service
        raise AssertionError("perception 不应调用 service")


def _detection(class_id="person", score=0.9, cx=320.0, cy=240.0, w=100.0, h=200.0):
    return {
        "results": [{"hypothesis": {"class_id": class_id, "score": score}}],
        "bbox": {"center": {"position": {"x": cx, "y": cy}}, "size_x": w, "size_y": h},
    }


def _array(detections, frame_id="camera_left"):
    return (
        {
            "detections": detections,
            "frame_id": frame_id,
            "header": {"stamp": {"sec": 1764550000, "nanosec": 250}},
        },
        120,
    )


def _pose(keypoints=None, class_id=0, score=2.5):
    points = keypoints or [
        {"position": {"x": 10.0 + i, "y": 20.0 + i}, "confidence": 1.5} for i in range(17)
    ]
    return (
        {
            "class_id": class_id,
            "score": score,
            "bbox_min": {"x": 0.0, "y": 0.0, "z": 0.0},
            "bbox_max": {"x": 100.0, "y": 200.0, "z": 0.0},
            "keypoints": points,
            "frame_id": "camera_left",
            "header": {"stamp": {"sec": 1764550000, "nanosec": 0}},
        },
        90,
    )


class DetectionTests(unittest.TestCase):
    def test_person_detection_parsed(self):
        ros = FakeRos({"/perception/detections2d": _array([_detection()])})
        result = perception.detections(ros, {})
        data = result["detections"]
        self.assertEqual(data["count"], 1)
        self.assertEqual(data["person_count"], 1)
        item = data["items"][0]
        self.assertEqual(item["class_id"], "person")
        self.assertTrue(item["is_person"])
        self.assertAlmostEqual(item["bbox"]["left"], 270.0)
        self.assertAlmostEqual(item["bbox"]["top"], 140.0)
        self.assertEqual(data["age_ms"], 120)
        self.assertEqual(data["header_stamp_ns"], 1764550000 * 1_000_000_000 + 250)
        self.assertFalse(data["frames_include_size"])

    def test_empty_array_is_valid_no_person_frame(self):
        ros = FakeRos({"/perception/detections2d": _array([])})
        data = perception.detections(ros, {})["detections"]
        self.assertEqual(data["count"], 0)
        self.assertEqual(data["person_count"], 0)
        self.assertEqual(data["items"], [])

    def test_non_person_class_not_counted(self):
        ros = FakeRos({"/perception/detections2d": _array([_detection(class_id="dog")])})
        data = perception.detections(ros, {})["detections"]
        self.assertEqual(data["count"], 1)
        self.assertEqual(data["person_count"], 0)

    def test_missing_results_is_protocol_error(self):
        bad = {"results": [], "bbox": {"center": {"position": {"x": 1, "y": 2}}, "size_x": 1, "size_y": 1}}
        ros = FakeRos({"/perception/detections2d": _array([bad])})
        with self.assertRaises(VbotError) as raised:
            perception.detections(ros, {})
        self.assertEqual(raised.exception.code, Code.PROTOCOL_ERROR)

    def test_nan_score_is_protocol_error(self):
        ros = FakeRos({"/perception/detections2d": _array([_detection(score=float("nan"))])})
        with self.assertRaises(VbotError) as raised:
            perception.detections(ros, {})
        self.assertEqual(raised.exception.code, Code.PROTOCOL_ERROR)

    def test_sample_timeout_propagates(self):
        ros = FakeRos(errors={"/perception/detections2d": VbotError(Code.AGENT_TIMEOUT, "超时", stage=None)})
        with self.assertRaises(VbotError) as raised:
            perception.detections(ros, {})
        self.assertEqual(raised.exception.code, Code.AGENT_TIMEOUT)


class PoseTests(unittest.TestCase):
    def test_keypoints_named_and_sigmoided(self):
        ros = FakeRos({"/perception/poses": _pose()})
        data = perception.poses(ros, {})["poses"]
        self.assertEqual(data["class_name"], "person")
        self.assertEqual(data["keypoint_count"], 17)
        self.assertEqual(data["keypoints"][0]["name"], "nose")
        self.assertEqual(data["keypoints"][16]["name"], "right_ankle")
        self.assertAlmostEqual(data["keypoints"][0]["confidence"], 1.0 / (1.0 + math.exp(-1.5)))
        self.assertTrue(data["keypoints"][0]["valid"])

    def test_unknown_class_id_kept_visible(self):
        ros = FakeRos({"/perception/poses": _pose(class_id=7)})
        data = perception.poses(ros, {})["poses"]
        self.assertEqual(data["class_id"], 7)
        self.assertEqual(data["class_name"], "class_7")

    def test_bad_confidence_marks_invalid_not_crash(self):
        points = [{"position": {"x": 1.0, "y": 2.0}, "confidence": float("nan")} for _ in range(17)]
        ros = FakeRos({"/perception/poses": _pose(keypoints=points)})
        data = perception.poses(ros, {})["poses"]
        self.assertFalse(data["keypoints"][0]["valid"])
        self.assertIsNone(data["keypoints"][0]["confidence"])

    def test_bad_position_raises(self):
        points = [{"position": {"x": "x", "y": 2.0}, "confidence": 1.0} for _ in range(17)]
        ros = FakeRos({"/perception/poses": _pose(keypoints=points)})
        with self.assertRaises(VbotError) as raised:
            perception.poses(ros, {})
        self.assertEqual(raised.exception.code, Code.PROTOCOL_ERROR)

    def test_timeout_argument_validated(self):
        ros = FakeRos({"/perception/poses": _pose()})
        with self.assertRaises(VbotError) as raised:
            perception.poses(ros, {"timeout_ms": 1})
        self.assertEqual(raised.exception.code, Code.BAD_REQUEST)


if __name__ == "__main__":
    unittest.main()
