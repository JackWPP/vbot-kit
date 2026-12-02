"""视频录制：把设备端 H.265 帧流落成文件 + sidecar（电脑侧，不连设备）。

设计边界：

- **不解码**。``.h265`` 是裸 Annex-B 流，交给 ffmpeg/VLC/浏览器解码；本模块只保证
  字节顺序、帧数和时间戳记录正确。
- **不覆盖**。目标文件已存在时自动加 ``-1``/``-2`` 后缀，复用照片保存的同一约定。
- **有界**。``max_frames``/``max_bytes``/``seconds`` 任一触发即停；没有"一直录"默认值。
- 流是 best effort，丢帧不会补齐；sidecar 里的 ``frames`` 与时长就是真实取证。

用法::

    stream = device.camera.frames(channel="left", quality="quarter")
    recording = record_video(stream, Path("photos/patrol-1.h265"), seconds=10)
    print(recording.summary())
"""

from __future__ import annotations

import hashlib
import json
import os
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

from .errors import Code, Stage, VbotError

DEFAULT_MAX_BYTES = 64 * 1024 * 1024
DEFAULT_MAX_FRAMES = 10000
DEFAULT_SECONDS = 10.0


def unique_path(path: Path) -> Path:
    """不覆盖既有文件：``a.h265`` → ``a-1.h265`` → ``a-2.h265``。"""
    if not path.exists():
        return path
    stem, suffix = path.stem, path.suffix
    for index in range(1, 10000):
        candidate = path.with_name("{}-{}{}".format(stem, index, suffix))
        if not candidate.exists():
            return candidate
    raise VbotError(
        Code.INTERNAL,
        "找不到可用文件名：{} 已存在超过 9999 个同名文件".format(path),
        stage=Stage.LOCAL,
    )


@dataclass
class FrameRecord:
    index: int
    bytes_len: int
    timestamp_ns: Optional[int]
    age_ms: Optional[float]
    received_at_ms: int


@dataclass
class VideoRecording:
    path: Path
    sidecar_path: Path
    frames: List[FrameRecord] = field(default_factory=list)
    total_bytes: int = 0
    started_at_ms: int = 0
    ended_at_ms: int = 0
    sha256: str = ""
    route: str = ""
    format: str = ""
    stopped_by: str = ""

    @property
    def frame_count(self) -> int:
        return len(self.frames)

    @property
    def duration_ms(self) -> int:
        return max(0, self.ended_at_ms - self.started_at_ms)

    @property
    def fps(self) -> float:
        duration_s = self.duration_ms / 1000.0
        return round(self.frame_count / duration_s, 2) if duration_s > 0 else 0.0

    def summary(self) -> Dict[str, Any]:
        return {
            "path": str(self.path),
            "sidecar": str(self.sidecar_path),
            "frames": self.frame_count,
            "bytes": self.total_bytes,
            "duration_ms": self.duration_ms,
            "fps_observed": self.fps,
            "sha256": self.sha256,
            "route": self.route,
            "format": self.format,
            "stopped_by": self.stopped_by,
            "decode_hint": "裸 H.265：用 ffmpeg -f hevc -i <file> 或 VLC 解码；本工具不解码",
        }

    def write_sidecar(self) -> Path:
        payload = {
            "kind": "vbotkit.video",
            "version": 1,
            "path": str(self.path),
            "sha256": self.sha256,
            "route": self.route,
            "format": self.format,
            "frames": self.frame_count,
            "bytes": self.total_bytes,
            "started_at_ms": self.started_at_ms,
            "ended_at_ms": self.ended_at_ms,
            "duration_ms": self.duration_ms,
            "fps_observed": self.fps,
            "stopped_by": self.stopped_by,
            "frame_records": [record.__dict__ for record in self.frames],
        }
        self.sidecar_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        return self.sidecar_path


def record_video(
    stream: Any,
    path: Path,
    *,
    seconds: float = DEFAULT_SECONDS,
    max_frames: int = DEFAULT_MAX_FRAMES,
    max_bytes: int = DEFAULT_MAX_BYTES,
    event_timeout: float = 2.0,
) -> VideoRecording:
    """消费帧流写文件；任何参数非法都先于录制报错。"""
    if seconds <= 0 or seconds > 3600:
        raise VbotError(Code.BAD_REQUEST, "seconds 必须在 (0, 3600] 内", stage=Stage.LOCAL)
    if max_frames <= 0 or max_bytes <= 0:
        raise VbotError(Code.BAD_REQUEST, "max_frames/max_bytes 必须为正", stage=Stage.LOCAL)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    target = unique_path(path)
    sidecar = target.with_suffix(".json")
    recording = VideoRecording(path=target, sidecar_path=sidecar, started_at_ms=int(time.time() * 1000))
    digest = hashlib.sha256()
    started = time.monotonic()
    try:
        with target.open("wb") as handle:
            while True:
                if time.monotonic() - started >= seconds:
                    recording.stopped_by = "seconds"
                    break
                if len(recording.frames) >= max_frames:
                    recording.stopped_by = "max_frames"
                    break
                if recording.total_bytes >= max_bytes:
                    recording.stopped_by = "max_bytes"
                    break
                try:
                    event = stream.next_event(timeout=event_timeout)
                except VbotError:
                    recording.stopped_by = "stream_timeout"
                    break
                if event is None:
                    recording.stopped_by = "stream_error"
                    break
                if event.kind != "video":
                    continue
                data = event.data()
                if not data:
                    continue
                if not recording.frames:
                    meta = event.meta or {}
                    recording.route = str(meta.get("route") or "")
                    recording.format = str(meta.get("format") or "")
                handle.write(data)
                digest.update(data)
                recording.total_bytes += len(data)
                recording.frames.append(
                    FrameRecord(
                        index=len(recording.frames) + 1,
                        bytes_len=len(data),
                        timestamp_ns=event.meta.get("timestamp_ns") if event.meta else None,
                        age_ms=event.meta.get("age_ms") if event.meta else None,
                        received_at_ms=int(time.time() * 1000),
                    )
                )
    finally:
        recording.ended_at_ms = int(time.time() * 1000)
        recording.sha256 = digest.hexdigest()
        if recording.frames:
            recording.write_sidecar()
    if not recording.frames:
        raise VbotError(
            Code.STREAM_GAP,
            "录制期间没有收到任何视频帧，已保留空文件 {}（不当作成功）".format(target),
            stage=Stage.PROTOCOL,
            hint="确认相机通道在出帧、channel/quality 正确，且没有其它会话占用相机",
        )
    return recording
