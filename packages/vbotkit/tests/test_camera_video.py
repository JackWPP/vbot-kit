"""相机视频能力与录制工具的离线测试（假 ros / 假流，不连设备）。"""

from __future__ import annotations

import base64
import hashlib
import json
import sys
import tempfile
import threading
import unittest
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG_ROOT / "src"))

from vbotkit.device import camera_video  # noqa: E402
from vbotkit.errors import Code, Stage, VbotError  # noqa: E402
from vbotkit.session import StreamEvent  # noqa: E402
from vbotkit.video import record_video, unique_path  # noqa: E402


def make_sample(payload=b"\x00\x00\x00\x01\x67hevc", fmt="h265", frame_id="left_camera", sec=5, nsec=250):
    return {
        "timestamp": {"sec": sec, "nanosec": nsec},
        "frame_id": frame_id,
        "format": fmt,
        "data": {"bytes_b64": base64.b64encode(payload).decode("ascii"), "bytes_len": len(payload)},
        "aorta_header": {"stamp": {"sec": sec, "nanosec": nsec}},
    }


class FakeRos:
    def __init__(self, samples=None, error=None):
        self.samples = list(samples or [])
        self.error = error
        self.calls = []
        self.seq = 0

    def wait_sample(self, name, type_name, qos, timeout_s):
        self.calls.append((name, type_name, qos, timeout_s))
        if self.error:
            raise self.error
        if not self.samples:
            raise VbotError(Code.AGENT_TIMEOUT, "等不到帧", stage=Stage.CAPABILITY)
        return {"sample": self.samples.pop(0), "age_ms": 12}

    def wait_fresh_sample(self, name, type_name, qos, timeout_s, last_seq):
        self.calls.append((name, type_name, qos, timeout_s))
        if self.error:
            raise self.error
        if not self.samples:
            raise VbotError(Code.AGENT_TIMEOUT, "等不到帧", stage=Stage.CAPABILITY)
        self.seq += 1
        return self.samples.pop(0), 12, self.seq


class RouteTests(unittest.TestCase):
    def test_route_matrix(self):
        self.assertEqual(
            camera_video.resolve_route({"channel": "left", "quality": "full"})["name"],
            "/image_left_raw/h265",
        )
        self.assertEqual(
            camera_video.resolve_route({"channel": "right", "quality": "half"})["name"],
            "/image_right_raw/h265_half",
        )
        self.assertEqual(
            camera_video.resolve_route({"channel": "left", "quality": "quarter"})["name"],
            "/image_left_raw/h265_quarter",
        )
        self.assertEqual(
            camera_video.resolve_route({"channel": "left_undistort", "quality": "quarter"})["name"],
            "/image_left_raw/h265_undistort",
        )

    def test_qos_matches_route_contract(self):
        route = camera_video.resolve_route({})
        self.assertEqual(route["type"], "foxglove_msgs/msg/CompressedVideo")
        self.assertEqual(route["qos"]["reliability"], "best_effort")
        self.assertEqual(route["qos"]["depth"], 1)

    def test_invalid_channel_and_quality(self):
        with self.assertRaises(VbotError) as caught:
            camera_video.resolve_route({"channel": "up"})
        self.assertEqual(caught.exception.code, Code.BAD_REQUEST)
        with self.assertRaises(VbotError):
            camera_video.resolve_route({"quality": "lossless"})


class FrameMetaTests(unittest.TestCase):
    def test_reports_metadata_without_payload(self):
        ros = FakeRos([make_sample(payload=b"x" * 1234)])
        result = camera_video.frame_meta(ros, {"channel": "left", "quality": "quarter", "timeout_ms": 1000})
        frame = result["frame"]
        self.assertEqual(frame["bytes_len"], 1234)
        self.assertEqual(frame["format"], "h265")
        self.assertEqual(frame["frame_id"], "left_camera")
        self.assertEqual(frame["timestamp_ns"], 5_000_000_250)
        self.assertNotIn("data", frame)
        self.assertTrue(frame["notes"])

    def test_empty_frame_is_protocol_error(self):
        ros = FakeRos([make_sample(payload=b"")])
        with self.assertRaises(VbotError) as caught:
            camera_video.frame_meta(ros)
        self.assertEqual(caught.exception.code, Code.PROTOCOL_ERROR)

    def test_timeout_is_propagated_not_faked(self):
        ros = FakeRos([])
        with self.assertRaises(VbotError) as caught:
            camera_video.frame_meta(ros, {"timeout_ms": 200})
        self.assertEqual(caught.exception.code, Code.AGENT_TIMEOUT)

    def test_none_ros(self):
        with self.assertRaises(VbotError) as caught:
            camera_video.frame_meta(None)
        self.assertEqual(caught.exception.code, Code.RCLPY_UNAVAILABLE)


class FramesStreamTests(unittest.TestCase):
    def test_yields_payload_and_meta(self):
        ros = FakeRos([make_sample(b"abc", nsec=250), make_sample(b"de", nsec=250 + 33_000_000)])
        stop = threading.Event()
        items = list(camera_video.frames(ros, {"max_frames": 2}, stop))
        self.assertEqual([item["data"] for item in items], [b"abc", b"de"])
        self.assertEqual(items[0]["kind"], "video")
        self.assertEqual(items[0]["meta"]["bytes_len"], 3)
        self.assertEqual(items[1]["meta"]["index"], 2)

    def test_stops_on_max_frames(self):
        ros = FakeRos([make_sample(b"1", nsec=250 + i * 33_000_000) for i in range(10)])
        stop = threading.Event()
        items = list(camera_video.frames(ros, {"max_frames": 3}, stop))
        self.assertEqual(len(items), 3)
        self.assertEqual(len(ros.calls), 3)

    def test_duplicate_timestamps_are_skipped(self):
        ros = FakeRos([make_sample(b"a"), make_sample(b"b"), make_sample(b"c", nsec=250 + 33_000_000)])
        stop = threading.Event()
        items = list(camera_video.frames(ros, {"max_frames": 2}, stop))
        self.assertEqual([item["data"] for item in items], [b"a", b"c"])
        self.assertEqual(items[1]["meta"]["duplicates_skipped"], 1)

    def test_stop_event_ends_loop(self):
        stop = threading.Event()
        stop.set()
        items = list(camera_video.frames(FakeRos([make_sample()]), {}, stop))
        self.assertEqual(items, [])


class FakeStream:
    def __init__(self, events, timeout_error=None):
        self.events = list(events)
        self.timeout_error = timeout_error

    def next_event(self, timeout=0.0):
        if self.timeout_error:
            raise VbotError(Code.AGENT_TIMEOUT, "no event", stage=Stage.TRANSPORT)
        return self.events.pop(0) if self.events else None


def video_event(index, data, ts=1000 + 30 * 0):
    return StreamEvent(
        stream_id="s-1",
        seq=index,
        kind="video",
        data_b64=base64.b64encode(data).decode("ascii"),
        meta={"index": index, "route": "/image_left_raw/h265_quarter", "format": "h265", "timestamp_ns": ts, "age_ms": 5},
    )


class RecordVideoTests(unittest.TestCase):
    def test_writes_concatenated_frames_and_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            stream = FakeStream([video_event(1, b"AAAA"), video_event(2, b"BB")])
            recording = record_video(stream, Path(tmp) / "cap.h265", seconds=5, max_frames=2)
            self.assertEqual(Path(recording.path).read_bytes(), b"AAAABB")
            self.assertEqual(recording.frame_count, 2)
            self.assertEqual(recording.total_bytes, 6)
            sidecar = json.loads(Path(recording.sidecar_path).read_text())
            self.assertEqual(sidecar["frames"], 2)
            self.assertEqual(sidecar["sha256"], hashlib.sha256(b"AAAABB").hexdigest())
            self.assertEqual(recording.sha256, sidecar["sha256"])
            summary = recording.summary()
            self.assertIn("ffmpeg", summary["decode_hint"])

    def test_does_not_overwrite_existing_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "cap.h265"
            target.write_bytes(b"old")
            self.assertEqual(unique_path(target), target.with_name("cap-1.h265"))

    def test_zero_frames_raises_and_keeps_empty_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            stream = FakeStream([])
            with self.assertRaises(VbotError) as caught:
                record_video(stream, Path(tmp) / "empty.h265", seconds=1)
            self.assertEqual(caught.exception.code, Code.STREAM_GAP)
            self.assertTrue((Path(tmp) / "empty.h265").exists())

    def test_timeout_stops_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            stream = FakeStream([], timeout_error=True)
            with self.assertRaises(VbotError):
                record_video(stream, Path(tmp) / "t.h265", seconds=1)
            self.assertFalse((Path(tmp) / "t.json").exists())

    def test_invalid_bounds(self):
        with tempfile.TemporaryDirectory() as tmp:
            for kwargs in ({"seconds": 0}, {"seconds": 4000}, {"max_frames": 0}, {"max_bytes": 0}):
                with self.subTest(**kwargs):
                    with self.assertRaises(VbotError):
                        record_video(FakeStream([]), Path(tmp) / "x.h265", **kwargs)


if __name__ == "__main__":
    unittest.main()
