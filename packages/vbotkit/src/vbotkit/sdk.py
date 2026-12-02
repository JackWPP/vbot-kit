"""host 侧高层 SDK：把 Session 的能力调用包装成面向对象接口。

设计约束：
- 这里只做参数整理与结果校验，不做任何"猜测设备状态"的事；设备端没实现的能力
  会以 CAPABILITY_UNAVAILABLE / CAPABILITY_UNKNOWN 失败，而不是返回默认值。
- 授权仍由 Session 决定：L2 需要 allow_write，L3 需要 allow_write + confirm_motion。
- 所有返回值都是 JSON 可序列化的 dict，字段语义见 docs/architecture/protocol.md。
"""

from __future__ import annotations

from typing import Any, Dict, Optional

from .camera import decode_photo_result
from .errors import Code, Stage, VbotError
from .imaging import save_photo
from .session import Session

__all__ = ["Device", "open_device"]


class Device:
    """一台通过 vbotkit Agent 访问的机器狗。

    典型用法::

        from vbotkit import connect
        from vbotkit.sdk import Device

        session = connect("vbot@192.0.2.10", allow_write=True)
        dog = Device(session)
        print(dog.battery()["battery"]["soc_percent"])
    """

    def __init__(self, session: Session) -> None:
        self._session = session
        self._status_ns = StatusNamespace(self)
        self.camera = CameraNamespace(self)
        self.audio = AudioNamespace(self)
        self.motion = MotionNamespace(self)
        self.perception = PerceptionNamespace(self)
        self.slam = SlamNamespace(self)
        self.follow = FollowNamespace(self)
        self.peripherals = PeripheralsNamespace(self)
        self.rcp = RcpNamespace(self)

    # -- 基础设施 --------------------------------------------------------
    @property
    def session(self) -> Session:
        return self._session

    @property
    def hello(self):
        return self._session.hello

    def call(self, capability: str, args: Optional[Dict[str, Any]] = None, *, timeout: Optional[float] = None):
        """逃生入口：直接调用任意已注册能力。"""
        return self._session.call(capability, args, timeout=timeout)

    def stream(self, capability: str, args: Optional[Dict[str, Any]] = None, *, timeout: Optional[float] = None) -> Any:
        """逃生入口：打开任意已注册的流能力。"""
        return self._session.stream(capability, args, timeout=timeout)

    def close(self) -> None:
        self._session.close()

    def __enter__(self) -> "Device":
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    # -- L1 只读 ----------------------------------------------------------
    def info(self) -> Dict[str, Any]:
        """设备身份：应用版本（含是否在适配列表）、系统镜像、四类固件版本。"""
        return self._session.call("device.info")

    def battery(self) -> Dict[str, Any]:
        """电量/电压/电流/充电状态，附样本年龄。"""
        return self._session.call("battery.read")

    @property
    def status(self) -> "StatusNamespace":
        """``device.status()`` 返回一次状态快照；``device.status.battery()`` 是命名空间写法。"""
        return self._status_ns

    def uwb(self) -> Dict[str, Any]:
        """UWB 标签状态（是否 CONNECTED / RANGING、遥控器电量）。"""
        return self._session.call("uwb.state")

    def uwb_ranging(self) -> Dict[str, Any]:
        """UWB 测距：距离/角度/置信度，附样本年龄。"""
        return self._session.call("uwb.ranging")

    # -- L2 相机 ----------------------------------------------------------
    def photo(
        self,
        *,
        width: int = 1920,
        height: int = 1080,
        quality: int = 90,
        channel_id: int = 0,
        undistort: bool = False,
        timeout: float = 8.0,
        save_to: Optional[str] = None,
        stamp: Optional[str] = None,
    ) -> Dict[str, Any]:
        """拍照。width/height 只是通道选择参考，以响应尺寸为准。

        save_to 给出时会把 JPEG 解码、校验 SHA256 与结构后写盘（不覆盖已有文件）。
        """
        payload = {
            "width": width,
            "height": height,
            "quality": quality,
            "channel_id": channel_id,
            "undistort": undistort,
            "timeout_ms": int(timeout * 1000),
        }
        result = self._session.call("camera.photo", payload, timeout=timeout + 2.0)
        photo = result.get("photo") if isinstance(result, dict) else None
        if isinstance(photo, dict):
            status = photo.get("status")
            if status not in (None, 0):
                raise VbotError(
                    Code.SERVICE_REJECTED,
                    "相机返回失败状态 {}: {}".format(status, photo.get("message")),
                    stage=Stage.SERVICE_CALL,
                )
        decoded = decode_photo_result(result)
        data = decoded["data"]
        info = decoded["info"]
        out: Dict[str, Any] = {"photo": info}
        if save_to is not None:
            out["path"] = save_photo(data, save_to, stamp)
        return out

    # -- L2 外设 ----------------------------------------------------------
    def speak(self, text: str, *, pre_check: bool = True) -> Dict[str, Any]:
        """用真人语音播报文本（目标状态 ON）。"""
        return self._session.call(
            "audio.speak",
            {"target_state": 1, "mode": "HUMAN_VOICE", "text": text, "pre_check": pre_check},
        )

    def set_volume(self, volume: int, *, app_name: str = "vbotkit") -> Dict[str, Any]:
        return self._session.call("audio.volume", {"app_name": app_name, "volume": volume})

    def emotion(self, resource_id: int, duration_ms: int = -1) -> Dict[str, Any]:
        return self._session.call(
            "system.emotion", {"resource_id": resource_id, "duration_ms": duration_ms, "pre_check": True}
        )

    def ear_light(self, rgb: int, brightness: int = 100, duration_ms: int = 0) -> Dict[str, Any]:
        return self._session.call(
            "system.light",
            {"mode": 254, "rgb": rgb, "brightness": brightness, "duration_ms": duration_ms},
        )

    # -- L2 SLAM ----------------------------------------------------------
    def slam_status(self) -> Dict[str, Any]:
        return self._session.call("slam.status")

    def start_mapping(self) -> Dict[str, Any]:
        """开始建图（mode=MAPPING，无地图名）。需要现场人员看护移动。"""
        return self._session.call("slam.set_mode", {"mode": 2})

    def stop_mapping(self, save_as: str) -> Dict[str, Any]:
        """结束建图并保存为 save_as（只允许字母数字下划线连字符）。"""
        return self._session.call("slam.save_map", {"map_name": save_as})

    def localize(self, map_name: str, *, request_reloc: bool = False) -> Dict[str, Any]:
        return self._session.call(
            "slam.load_map", {"map_name": map_name, "request_reloc": request_reloc}
        )

    def map_tile(self) -> Dict[str, Any]:
        return self._session.call("slam.map_tile")

    def query_map(self, *, mode: str = "FOV", hor_fov_deg: float = 90.0, ver_fov_deg: float = 60.0,
                  pixel_x: Optional[int] = None, pixel_y: Optional[int] = None,
                  pixel_depth: float = -1.0, max_points: int = 2000) -> Dict[str, Any]:
        """按视野或像素查询地图点云（只读）。"""
        args: Dict[str, Any] = {
            "mode": mode,
            "max_points": max_points,
        }
        if mode.upper() == "PIXEL":
            if pixel_x is None or pixel_y is None:
                raise VbotError(Code.BAD_REQUEST, "PIXEL 模式必须给 pixel_x/pixel_y", stage=Stage.LOCAL)
            args.update({"pixel_x": pixel_x, "pixel_y": pixel_y, "pixel_depth": pixel_depth})
        else:
            args.update({"hor_fov_deg": hor_fov_deg, "ver_fov_deg": ver_fov_deg})
        return self._session.call("slam.query_map", args)

    # -- L3 运动（必须现场监护 + 显式授权）--------------------------------
    def precheck(self) -> Dict[str, Any]:
        """只读运动前置检查（状态新鲜/姿态/低功耗/冲突）。"""
        return self._session.call("motion.precheck")

    def stand(self) -> Dict[str, Any]:
        return self._session.call("motion.stand")

    def lie_down(self) -> Dict[str, Any]:
        return self._session.call("motion.lie_down")

    def wake(self) -> Dict[str, Any]:
        return self._session.call("motion.wake")

    def safe_stop(self) -> Dict[str, Any]:
        return self._session.call("motion.safe_stop")

    def head(self, pitch: float, yaw: float, *, duration_ms: int = 600) -> Dict[str, Any]:
        return self._session.call(
            "motion.head", {"pitch": pitch, "yaw": yaw, "duration_ms": duration_ms}
        )

    # -- L3 跟随/导航 -----------------------------------------------------
    def follow(self, mode: str = "FOLLOWING", *, pre_check: bool = True, **options: Any) -> Dict[str, Any]:
        """打开跟随（默认 FOLLOWING；可选 ROAMING/ACCOMPANY 等，见 FollowMode）。"""
        args: Dict[str, Any] = {"target_state": 1, "mode": mode, "pre_check": pre_check}
        args.update({k: v for k, v in options.items() if v is not None})
        return self._session.call("follow.set", args)

    def follow_off(self) -> Dict[str, Any]:
        return self._session.call("follow.set", {"target_state": 0})

    def go_to(self, x: float, y: float, *, yaw: Optional[float] = None, stop_distance: Optional[float] = None) -> Dict[str, Any]:
        args: Dict[str, Any] = {"x": x, "y": y}
        if yaw is not None:
            args["yaw"] = yaw
        if stop_distance is not None:
            args["stop_distance"] = stop_distance
        return self._session.call("nav.go_to", args)

    # -- L3 RCP -----------------------------------------------------------
    def run_preset(self, preset: str) -> Dict[str, Any]:
        """执行 RCP 预设动作，例如 actions/WAVE.json。"""
        return self._session.call("rcp.run", {"preset": preset})


# ---------------------------------------------------------------------------
# 命名空间视图：与上游 App/接口分类一致（status/camera/audio/motion/
# perception/slam/follow/peripherals/rcp）。所有方法都转发到 Device 的
# 同名能力方法，不缓存、不伪造数据。
# ---------------------------------------------------------------------------


class StatusNamespace:
    """状态与只读快照。"""

    def __init__(self, device: "Device") -> None:
        self._device = device

    def __call__(self) -> Dict[str, Any]:
        return self._device._session.call("status.subscribe")

    def snapshot(self) -> Dict[str, Any]:
        return self._session_call("status.subscribe")

    def info(self) -> Dict[str, Any]:
        return self._device.info()

    def battery(self) -> Dict[str, Any]:
        return self._device.battery()

    def _session_call(self, capability: str, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        return self._device._session.call(capability, args)


class CameraNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def photo(self, **kwargs: Any) -> Dict[str, Any]:
        return self._device.photo(**kwargs)

    def map_tile(self) -> Dict[str, Any]:
        return self._device.map_tile()

    def frame_meta(self, *, channel: str = "left", quality: str = "quarter", timeout_ms: int = 5000) -> Dict[str, Any]:
        """等一帧 H.265 并返回元数据（不含画面）；确认通道在出帧用。"""
        return self._device.call(
            "camera.frame_meta",
            {"channel": channel, "quality": quality, "timeout_ms": timeout_ms},
            timeout=timeout_ms / 1000.0 + 3.0,
        )

    def frames(self, *, channel: str = "left", quality: str = "quarter", max_frames: int = 3000, timeout_ms: int = 1000) -> Any:
        """打开 H.265 帧流（best effort，不增删帧）；落盘用 vbotkit.video.record_video。"""
        return self._device.stream(
            "camera.stream",
            {"channel": channel, "quality": quality, "max_frames": max_frames, "timeout_ms": timeout_ms},
        )


class AudioNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def speak(self, text: str, *, pre_check: bool = True) -> Dict[str, Any]:
        return self._device.speak(text, pre_check=pre_check)

    def set_volume(self, volume: int, *, app_name: str = "vbotkit") -> Dict[str, Any]:
        return self._device.set_volume(volume, app_name=app_name)

    def asr(self, *, timeout_ms: int = 5000) -> Dict[str, Any]:
        """读一帧 ASR 文本（只读）。没收到样本会超时，不会返回空文本。"""
        return self._device.call("audio.asr", {"timeout_ms": timeout_ms}, timeout=timeout_ms / 1000.0 + 3.0)

    def events(self, *, timeout_ms: int = 5000) -> Dict[str, Any]:
        """读一条语音事件（唤醒词/命令词/TTS 起止等，只读）。"""
        return self._device.call("audio.events", {"timeout_ms": timeout_ms}, timeout=timeout_ms / 1000.0 + 3.0)


class MotionNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def precheck(self) -> Dict[str, Any]:
        return self._device.precheck()

    def stand(self) -> Dict[str, Any]:
        return self._device.stand()

    def lie_down(self) -> Dict[str, Any]:
        return self._device.lie_down()

    def wake(self) -> Dict[str, Any]:
        return self._device.wake()

    def safe_stop(self) -> Dict[str, Any]:
        return self._device.safe_stop()

    def head(self, pitch: float, yaw: float, *, duration_ms: int = 600) -> Dict[str, Any]:
        return self._device.head(pitch, yaw, duration_ms=duration_ms)

    def velocity(self, **kwargs: Any) -> Dict[str, Any]:
        return self._device.call("motion.velocity", kwargs)


class PerceptionNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def __call__(self, kind: str = "detections") -> Dict[str, Any]:
        return self._device._session.call("perception." + kind)

    def detections(self) -> Dict[str, Any]:
        return self("detections")

    def poses(self) -> Dict[str, Any]:
        return self("poses")

    def get(self, kind: str = "detections") -> Dict[str, Any]:
        return self(kind)


class SlamNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def status(self) -> Dict[str, Any]:
        return self._device.slam_status()

    def start_mapping(self) -> Dict[str, Any]:
        return self._device.start_mapping()

    def stop_mapping(self, save_as: str) -> Dict[str, Any]:
        return self._device.stop_mapping(save_as)

    def localize(self, map_name: str, *, request_reloc: bool = False) -> Dict[str, Any]:
        return self._device.localize(map_name, request_reloc=request_reloc)

    def set_mode(self, mode: int, *, map_name: str = "", request_reloc: bool = False) -> Dict[str, Any]:
        args = {"mode": mode, "map_name": map_name, "request_reloc": request_reloc}
        return self._device.call("slam.set_mode", args)

    def map_tile(self, **kwargs: Any) -> Dict[str, Any]:
        return self._device.map_tile()

    def query_map(self, **kwargs: Any) -> Dict[str, Any]:
        return self._device.query_map(**kwargs)


#: FollowMode 枚举名 ↔ 数值（``aorta_msgs`` FollowMode；未知字符串原样下发由设备端报错）。
FOLLOW_MODES = {
    "STOP": 0,
    "FOLLOWING": 1,
    "ROAMING": 2,
    "NAV_TO_POINT": 3,
    "COME_TO_ME": 4,
    "WALK": 5,
    "SYNC_SEMANTIC_NAV": 6,
    "ASYNC_SEMANTIC_NAV": 7,
    "ACCOMPANY": 8,
    "CIVIC_NAV": 9,
}


class FollowNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def precheck(self) -> Dict[str, Any]:
        return self._device.call("follow.precheck")

    def __call__(self, mode: Any = "FOLLOWING", *, pre_check: bool = True, **options: Any) -> Dict[str, Any]:
        return self._device._session.call(
            "follow.set",
            dict({"target_state": 1, "mode": FOLLOW_MODES.get(str(mode).upper(), mode), "pre_check": pre_check}, **options),
        )

    def on(self, mode: str = "FOLLOWING", **options: Any) -> Dict[str, Any]:
        return self(mode, **options)

    def off(self, **options: Any) -> Dict[str, Any]:
        args: Dict[str, Any] = {"target_state": 0}
        args.update({k: v for k, v in options.items() if v is not None})
        return self._device.call("follow.set", args)

    def go_to(self, x: float, y: float, **kwargs: Any) -> Dict[str, Any]:
        return self._device.go_to(x, y, **kwargs)


class PeripheralsNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def emotion(self, resource_id: int, duration_ms: int = -1) -> Dict[str, Any]:
        return self._device.emotion(resource_id, duration_ms)

    def ear_light(self, rgb: int, brightness: int = 100, duration_ms: int = 0) -> Dict[str, Any]:
        return self._device.ear_light(rgb, brightness, duration_ms)

    def supported_emotions(self) -> Dict[str, Any]:
        """L1：查询屏幕支持的表情资源列表（只读）。"""
        return self._device.call("system.emotions")

    def light_gradient(self, colors: Any, *, brightness: int = 100, transition_time: float = 1.0,
                       loop: bool = True, duration_ms: int = 0) -> Dict[str, Any]:
        """L2：耳灯渐变灯效。colors 为 [(r,g,b), ...]。"""
        return self._device.call(
            "system.light_gradient",
            {
                "colors": [list(item) for item in colors],
                "brightness": brightness,
                "transition_time": transition_time,
                "loop": loop,
                "duration_ms": duration_ms,
            },
        )

    def display_images(self, images: Any, duration_ms: Any = None) -> Dict[str, Any]:
        """L2：屏幕显示图像；images 为 [{width,height,data,encoding}, ...]。"""
        payload: Dict[str, Any] = {"images": list(images)}
        if duration_ms is not None:
            payload["duration_ms"] = list(duration_ms)
        return self._device.call("system.display_images", payload, timeout=12.0)

    def display_status(self) -> Dict[str, Any]:
        """L1：屏幕状态只读采样。"""
        return self._device.call("system.display_status")

    def light_status(self) -> Dict[str, Any]:
        """L1：耳灯状态只读采样。"""
        return self._device.call("system.light_status")


class RcpNamespace:
    def __init__(self, device: "Device") -> None:
        self._device = device

    def run_preset(self, preset: str, *, wait: bool = True, timeout_ms: Optional[int] = None) -> Dict[str, Any]:
        """L3：执行一个 RCP 预设，默认等终态；未收到 result 只会是 commanded_only。"""
        payload: Dict[str, Any] = {"preset": preset, "wait": bool(wait)}
        if timeout_ms is not None:
            payload["timeout_ms"] = int(timeout_ms)
        timeout = ((timeout_ms or 60000) / 1000.0) + 5.0
        return self._device.call("rcp.run", payload, timeout=timeout)

    def cancel(self) -> Dict[str, Any]:
        """取消同一 Agent 进程内、尚未终态的 goal（跨进程取消不支持）。"""
        return self._device.call("rcp.run", {"command": "cancel"}, timeout=15.0)

    def trace(self, *, limit: int = 10) -> Dict[str, Any]:
        """最近若干条 /rcp/trace 事件（有限窗口）。"""
        return self._device.call("rcp.run", {"command": "trace", "limit": int(limit)}, timeout=10.0)


def open_device(host: Optional[str] = None, **kwargs: Any) -> Device:
    """connect() 的便捷包装，返回 Device。"""
    from . import connect

    return Device(connect(host, **kwargs))
