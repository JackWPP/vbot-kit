#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 VBOT EDU 大头（foot_quadruped）设备侧执行的一次性代理程序。

由电脑端 vbot_demo.py 通过 SSH 以 argv 送入 `python3 -c` 执行，
不在设备上写任何文件、不改任何配置；常驻会话另用 stdin 传 JSON 控制记录。

输出协议（严格分离）：
  stdout 只写带标记的记录：
    VBOT-REC-META {json}
    VBOT-REC-ERROR {json}
    VBOT-JPEG-BEGIN {json} / <Base64 行> / VBOT-JPEG-END {json}
  其他一切（含 ROS/rclpy 的 C 层输出）都被重定向到 stderr。

接口依据 vbot-lab release/V1.6.0：
  /get_jpeg_images  camera_msgs/srv/GetJpegImages   （schemas/ros2/routes.json 行 17）
  /bms_state        lowlevel_msg/msg/BmsState       （行 1，transient_local/depth 1）
  /uwb/data         uwb_location/msg/UWB            （行 9，best_effort/depth 5）
  /uwb/state        uwb_msgs/msg/Status             （行 10，transient_local/depth 1）
  /set_speak        function_msgs/srv/SetSpeak      （行 48，Aorta /speech/set_speak）
  /function/following function_msgs/srv/ControlFollowing（行 62，FOLLOWING=1）
"""

import base64
import hashlib
import json
import math
import os
import sys
import time

# --- 保护协议通道：先把真实 stdout 复制出来，再把 fd 1 指向 stderr ---------
# 这样任何库（rclpy / rcutils / DDS）往 stdout 打印的内容都变成日志，
# 不可能污染照片记录。
_PROTO_FD = os.dup(1)
os.dup2(2, 1)
sys.stdout = sys.stderr
_PROTO = os.fdopen(_PROTO_FD, "w", encoding="utf-8", buffering=1)


class AgentError(Exception):
    """带阶段标签的设备侧失败，由顶层统一转成 VBOT-REC-ERROR。"""

    def __init__(self, stage, message, hint=""):
        super().__init__(message)
        self.stage = stage
        self.message = message
        self.hint = hint


def emit_record(tag, payload):
    _PROTO.write("VBOT-REC-{} {}\n".format(tag, json.dumps(payload, ensure_ascii=False)))
    _PROTO.flush()


def emit_meta(payload):
    emit_record("META", payload)


def emit_error(stage, message, hint=""):
    emit_record("ERROR", {"stage": stage, "message": message, "hint": hint})
    sys.stderr.write("[device-agent] {} {}\n".format(stage, message))
    sys.stderr.flush()


def log(msg):
    sys.stderr.write("[device-agent] {}\n".format(msg))
    sys.stderr.flush()


def env_int(name, default):
    try:
        return int(os.environ.get(name, default))
    except ValueError:
        raise AgentError("device_env",
                         "{} 不是整数: {!r}".format(name, os.environ.get(name)))


def env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        raise AgentError("device_env",
                         "{} 不是数值: {!r}".format(name, os.environ.get(name)))


def emit_jpeg(index, status, width, height, data):
    """把 JPEG 字节写成带明确标记的 Base64 记录。"""
    digest = hashlib.sha256(data).hexdigest()
    begin = {"index": index, "status": status, "width": width, "height": height,
             "nbytes": len(data), "sha256": digest}
    _PROTO.write("VBOT-JPEG-BEGIN {}\n".format(json.dumps(begin, ensure_ascii=False)))
    encoded = base64.b64encode(data).decode("ascii")
    for offset in range(0, len(encoded), 76):
        _PROTO.write(encoded[offset:offset + 76] + "\n")
    _PROTO.write("VBOT-JPEG-END {}\n".format(
        json.dumps({"index": index, "nbytes": len(data), "sha256": digest})))
    _PROTO.flush()


# ---------------------------------------------------------------------------
# ROS 2 客户端
# ---------------------------------------------------------------------------

def init_node(name):
    try:
        import rclpy
        from rclpy.node import Node
    except ImportError as exc:
        raise AgentError("device_env", "无法导入 rclpy: {}".format(exc),
                         "确认已 source /opt/vita/ros/humble/setup.bash 与 "
                         "/opt/vita/aorta/ros/local_setup.bash")
    try:
        rclpy.init(args=[])
    except Exception as exc:
        raise AgentError("device_env", "rclpy 初始化失败: {}".format(exc),
                         "核对 ROS_DOMAIN_ID=178、RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    return rclpy, Node(name)


def call_service(node, rclpy, srv_type, route, request, timeout, stage):
    client = node.create_client(srv_type, route)
    try:
        if not client.wait_for_service(timeout_sec=min(timeout, 5.0)):
            raise AgentError(
                stage, "服务 {} 在 {:.1f}s 内未发现提供方".format(route, timeout),
                "用 ros2 service list --no-daemon -t 核对路由；"
                "提供方未运行时超时不代表接口不存在")
        log("调用 {}".format(route))
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise AgentError(
                stage, "调用 {} 超过 {:.1f}s 未返回".format(route, timeout),
                "结果未知；不要据此断定失败原因，先查提供方状态")
        if future.exception() is not None:
            raise AgentError(stage, "调用 {} 抛出异常: {}".format(route, future.exception()))
        response = future.result()
        if response is None:
            raise AgentError(stage, "调用 {} 返回空响应".format(route))
        return response
    finally:
        node.destroy_client(client)


def read_one_topic(node, rclpy, msg_type, route, timeout, stage, transient_local=False,
                   best_effort=False, depth=1):
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy)
    qos = QoSProfile(
        reliability=(ReliabilityPolicy.BEST_EFFORT if best_effort
                     else ReliabilityPolicy.RELIABLE),
        durability=DurabilityPolicy.TRANSIENT_LOCAL if transient_local
        else DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth)
    box = {}

    def on_msg(msg):
        if "msg" not in box:
            box["msg"] = msg

    sub = node.create_subscription(msg_type, route, on_msg, qos)
    try:
        deadline = time.monotonic() + timeout
        while "msg" not in box and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.2, max(0.01, deadline - time.monotonic())))
        if "msg" not in box:
            raise AgentError(
                stage, "在 {:.1f}s 内没有收到 {} 的样本".format(timeout, route),
                "未收数不等于传感器故障；先查发布者是否活跃、QoS 是否匹配")
        return box["msg"]
    finally:
        node.destroy_subscription(sub)


# ---------------------------------------------------------------------------
# 操作
# ---------------------------------------------------------------------------

def op_photo():
    from camera_msgs.srv import GetJpegImages
    from camera_msgs.msg import JpegRequest

    timeout = env_float("VBOT_SERVICE_TIMEOUT", 8.0)
    rclpy, node = init_node("vbot_quickstart_photo")
    try:
        request = GetJpegImages.Request()
        item = JpegRequest()
        item.channel_id = env_int("VBOT_CHANNEL_ID", 0)
        item.width = env_int("VBOT_WIDTH", 1920)
        item.height = env_int("VBOT_HEIGHT", 1080)
        item.quality = env_int("VBOT_QUALITY", 90)
        item.undistort = os.environ.get("VBOT_UNDISTORT", "0") == "1"
        request.request = [item]

        response = call_service(node, rclpy, GetJpegImages, "/get_jpeg_images",
                                request, timeout, "camera")
        items = list(response.response)
        if not items:
            raise AgentError("camera", "/get_jpeg_images 返回空 response 数组",
                             "相机没有给出任何响应项；检查通道是否启用")
        first = items[0]
        status = int(first.status)
        width = int(first.width)
        height = int(first.height)
        data = bytes(first.data)
        log("响应 status={} {}x{} {} 字节".format(status, width, height, len(data)))
        if status != 0:
            emit_meta({"op": "photo", "ok": False, "status": status,
                       "width": width, "height": height, "nbytes": len(data)})
            raise AgentError(
                "camera",
                "相机响应 status={}（非 SUCCESS），{}x{}，{} 字节".format(
                    status, width, height, len(data)),
                "相机未成功出图；这不是传输或本地保存问题")
        if not data:
            raise AgentError("camera", "相机响应 status=0 但 data 为空",
                             "响应状态成功却没有载荷，需单独排查相机通道")
        emit_jpeg(0, status, width, height, data)
        emit_meta({"op": "photo", "ok": True, "status": status,
                   "width": width, "height": height, "nbytes": len(data),
                   "response_items": len(items)})
    finally:
        node.destroy_node()
        rclpy.shutdown()


def op_battery():
    from lowlevel_msg.msg import BmsState

    timeout = env_float("VBOT_SAMPLE_TIMEOUT", 10.0)
    rclpy, node = init_node("vbot_quickstart_battery")
    try:
        msg = read_one_topic(node, rclpy, BmsState, "/bms_state", timeout,
                             "battery", transient_local=True)
        soc = float(msg.soc_percent)
        payload = {"op": "battery", "ok": True, "soc_percent": soc,
                   "voltage_mv": int(msg.voltage_mv),
                   "current_ma": int(msg.current_ma),
                   "charge_state": int(msg.charge_state),
                   "is_charger_connected": bool(msg.is_charger_connected),
                   "alarm": int(msg.alarm),
                   "route": "/bms_state", "type": "lowlevel_msg/msg/BmsState"}
        # ROS 映射不携带 Aorta 的 sensor_timestamp_ns；有就带上，没有不编造
        stamp = getattr(msg, "sensor_timestamp_ns", None)
        if stamp is not None:
            payload["sensor_timestamp_ns"] = int(stamp)
        log("soc_percent={} voltage_mv={} current_ma={}".format(
            soc, msg.voltage_mv, msg.current_ma))
        emit_meta(payload)
    finally:
        node.destroy_node()
        rclpy.shutdown()


UWB_STATE_NAMES = {0: "IDLE", 1: "CONNECTED", 2: "RANGING"}
UWB_MODE_NAMES = {0: "BLE", 1: "ANCHOR"}


def _finite_float(value, field, stage):
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise AgentError(stage, "{} 不是数值: {!r}".format(field, value)) from exc
    if not math.isfinite(number):
        raise AgentError(stage, "{} 非有限值: {}".format(field, number))
    return number


def op_tag_monitor():
    """限时订阅 UWB 状态/测距和 BMS；只保留最新样本，内存有界。"""
    from lowlevel_msg.msg import BmsState
    from uwb_location.msg import UWB
    from uwb_msgs.msg import Status
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy)

    duration = env_float("VBOT_MONITOR_DURATION", 10.0)
    rate = env_float("VBOT_MONITOR_RATE", 5.0)
    stale_after = env_float("VBOT_STALE_AFTER", 1.0)
    if not 0.5 <= duration <= 300.0:
        raise AgentError("device_env", "VBOT_MONITOR_DURATION 需在 0.5–300 秒之间")
    if not 0.5 <= rate <= 20.0:
        raise AgentError("device_env", "VBOT_MONITOR_RATE 需在 0.5–20 之间")
    if not 0.2 <= stale_after <= 30.0:
        raise AgentError("device_env", "VBOT_STALE_AFTER 需在 0.2–30 秒之间")

    rclpy, node = init_node("vbot_quickstart_tag_monitor")
    latest = {"state": None, "ranging": None, "battery": None}
    counts = {"state": 0, "ranging": 0, "battery": 0}
    subs = []

    def on_state(msg):
        battery = int(msg.battery_percentage)
        if not 0 <= battery <= 100:
            raise AgentError("tag", "标签 battery_percentage 超出 0–100: {}".format(battery))
        state = int(msg.state)
        mode = int(msg.mode)
        latest["state"] = {
            "state": state, "state_name": UWB_STATE_NAMES.get(state, "UNKNOWN"),
            "mode": mode, "mode_name": UWB_MODE_NAMES.get(mode, "UNKNOWN"),
            "battery_percent": battery, "is_charging": bool(msg.is_charging),
            "ble_rssi_dbm": int(msg.rssi_dbm),
            "angle_offset_deg": _finite_float(msg.angle_offset, "angle_offset", "tag"),
            "received_s": time.monotonic(),
        }
        counts["state"] += 1

    def on_ranging(msg):
        confidence = int(msg.pos_confidence)
        if not 0 <= confidence <= 100:
            raise AgentError("tag", "pos_confidence 超出 0–100: {}".format(confidence))
        now = time.monotonic()
        header_ns = _header_ns(msg)
        previous = latest["ranging"]
        advanced_s = previous.get("source_advanced_s") if previous else None
        if previous is not None and header_ns > previous["header_stamp_ns"]:
            advanced_s = now
        latest["ranging"] = {
            "distance_m": _finite_float(msg.distance, "distance", "tag"),
            "angle_deg": _finite_float(msg.angle, "angle", "tag"),
            "pitch_deg": _finite_float(msg.pitch, "pitch", "tag"),
            "distance_filtered_m": _finite_float(
                msg.distance_filtered, "distance_filtered", "tag"),
            "angle_filtered_deg": _finite_float(
                msg.angle_filtered, "angle_filtered", "tag"),
            "pos_confidence": confidence,
            "rssi_dbm": [int(v) for v in msg.rssi],
            "header_stamp_ns": header_ns,
            "received_s": now,
            "source_advanced_s": advanced_s,
        }
        counts["ranging"] += 1

    def on_battery(msg):
        soc = _finite_float(msg.soc_percent, "soc_percent", "battery")
        if not 0.0 <= soc <= 100.0:
            raise AgentError("battery", "soc_percent 超出 0–100: {}".format(soc))
        latest["battery"] = {
            "soc_percent": soc, "voltage_mv": int(msg.voltage_mv),
            "current_ma": int(msg.current_ma), "charge_state": int(msg.charge_state),
            "is_charger_connected": bool(msg.is_charger_connected),
            "alarm": int(msg.alarm), "received_s": time.monotonic(),
        }
        counts["battery"] += 1

    def with_age(item, threshold):
        if item is None:
            return None
        out = {k: v for k, v in item.items()
               if k not in ("received_s", "source_advanced_s")}
        age = max(0.0, time.monotonic() - item["received_s"])
        out["age_s"] = round(age, 3)
        out["stream_fresh"] = age <= threshold
        out["freshness_threshold_s"] = threshold
        return out

    try:
        q_ranging = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=5)
        q_snapshot = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        subs.append(node.create_subscription(UWB, "/uwb/data", on_ranging, q_ranging))
        subs.append(node.create_subscription(Status, "/uwb/state", on_state, q_snapshot))
        subs.append(node.create_subscription(BmsState, "/bms_state", on_battery, q_snapshot))

        started = time.monotonic()
        deadline = started + duration
        interval = 1.0 / rate
        next_emit = started + interval
        seq = 0
        emit_meta({"op": "tag_monitor", "phase": "started", "duration_s": duration,
                   "rate_hz": rate, "routes": ["/uwb/data", "/uwb/state", "/bms_state"],
                   "position_semantics": "relative polar distance/angle/pitch; not map x/y"})

        def snapshot():
            nonlocal seq
            state = with_age(latest["state"], max(3.0, stale_after))
            position = with_age(latest["ranging"], stale_after)
            battery = with_age(latest["battery"], max(5.0, stale_after))
            if position is not None:
                position["source_time_known"] = position["header_stamp_ns"] > 0
                advanced_s = latest["ranging"].get("source_advanced_s")
                position["source_stamp_observed_advancing"] = advanced_s is not None
                source_age = (None if advanced_s is None
                              else max(0.0, time.monotonic() - advanced_s))
                position["source_advance_age_s"] = (
                    None if source_age is None else round(source_age, 3))
                position["usable"] = bool(
                    position["stream_fresh"] and position["source_time_known"]
                    and advanced_s is not None and source_age <= stale_after
                    and state is not None and state["stream_fresh"]
                    and state["state"] == 2)
            seq += 1
            emit_meta({"op": "tag_monitor", "phase": "sample", "seq": seq,
                       "tag_state": state, "tag_position": position,
                       "robot_battery": battery})

        while time.monotonic() < deadline:
            remaining = max(0.0, min(0.05, deadline - time.monotonic()))
            rclpy.spin_once(node, timeout_sec=remaining)
            now = time.monotonic()
            if now >= next_emit:
                snapshot()
                next_emit += interval
                if next_emit < now:
                    next_emit = now + interval
        if seq == 0:
            snapshot()
        summary = {"op": "tag_monitor", "phase": "summary",
                   "ok": counts["state"] > 0 and counts["battery"] > 0,
                   "duration_s": round(time.monotonic() - started, 3),
                   "state_samples": counts["state"],
                   "ranging_samples": counts["ranging"],
                   "battery_samples": counts["battery"],
                   "snapshots": seq}
        if counts["ranging"] == 0:
            summary["warning"] = "观察窗口内未收到 /uwb/data；IDLE/CONNECTED 时这是可能正常的"
        emit_meta(summary)
        if counts["state"] == 0:
            raise AgentError("tag", "观察窗口内未收到 /uwb/state",
                             "先核对路由、发布者与标签连接；不要把缺失电量显示为 0%")
        if counts["battery"] == 0:
            raise AgentError("battery", "观察窗口内未收到 /bms_state",
                             "不要把缺失电量显示为 0%")
    finally:
        for sub in subs:
            node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()


def op_speak():
    from function_msgs.srv import SetSpeak

    text = os.environ.get("VBOT_SPEAK_TEXT", "")
    if not text:
        raise AgentError("speak", "没有收到播报文本（VBOT_SPEAK_TEXT 为空）",
                         "拒绝播报空内容或占位文本")
    timeout = env_float("VBOT_SERVICE_TIMEOUT", 5.0)
    rclpy, node = init_node("vbot_quickstart_speak")
    try:
        request = SetSpeak.Request()
        request.target_state = 1          # 1 = start playing
        request.mode = 1                  # 1 = HUMAN_VOICE（文本合成）
        request.req_id = "vbot-quickstart-{}".format(int(time.time()))
        request.pre_check = False
        request.machine_language_name = ""
        request.human_language_text = text
        log("播报文本: {}".format(text))
        response = call_service(node, rclpy, SetSpeak, "/set_speak",
                                request, timeout, "speak")
        success = bool(response.success)
        error_code = int(response.error_code)
        message = str(response.message)
        emit_meta({"op": "speak", "ok": success,
                   "status": 0 if success else (error_code or 1),
                   "error_code": error_code, "message": message,
                   "spoken_text": text,
                   "route": "/set_speak", "type": "function_msgs/srv/SetSpeak"})
        if not success:
            raise AgentError(
                "speak",
                "播报服务返回 success=false error_code={} message={}".format(
                    error_code, message),
                "确认语音链路在运行、音量未静音")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def op_doctor():
    """只读核对：应用版本、路由发现、消息类型、电量样本。不拍照、不播报。"""
    import platform
    import subprocess

    info = {"op": "doctor", "ok": True}
    info["whoami"] = os.environ.get("USER", "")
    info["arch"] = platform.machine()
    info["python"] = platform.python_version()
    try:
        with open("/etc/version", "r", encoding="utf-8", errors="replace") as handle:
            info["system_image_etc_version"] = handle.read().strip()
    except OSError as exc:
        info["system_image_etc_version"] = "unreadable: {}".format(exc)

    paths = {}
    for path in ("/opt/vita/aorta/bin/aorta",
                 "/opt/vita/aorta/edu/edu_session.json5",
                 "/opt/vita/aorta/edu/edu_session_peer.json5",
                 "/opt/vita/ros/humble/setup.bash",
                 "/opt/vita/aorta/ros/local_setup.bash"):
        mode = os.R_OK if path.endswith((".json5", ".bash")) else os.X_OK
        paths[path] = os.access(path, mode)
    info["public_paths"] = paths

    cli = {}
    try:
        out = subprocess.run(["aorta", "--version"], capture_output=True, text=True,
                             timeout=20)
        cli["aorta"] = (out.stdout.strip() or out.stderr.strip())[:200]
    except Exception as exc:
        cli["aorta"] = "error: {}".format(exc)
    # ros2 没有 --version；只记录可执行文件位置，不编造版本号
    import shutil as _shutil
    cli["ros2_path"] = _shutil.which("ros2") or "NOT_FOUND"
    cli["aorta_path"] = _shutil.which("aorta") or "NOT_FOUND"
    info["cli_versions"] = cli

    # 消息类型能否加载（typesupport 是否随交付提供）
    types = {}
    for label, module, name in (
            ("camera_msgs/srv/GetJpegImages", "camera_msgs.srv", "GetJpegImages"),
            ("camera_msgs/msg/JpegRequest", "camera_msgs.msg", "JpegRequest"),
            ("lowlevel_msg/msg/BmsState", "lowlevel_msg.msg", "BmsState"),
            ("uwb_location/msg/UWB", "uwb_location.msg", "UWB"),
            ("uwb_msgs/msg/Status", "uwb_msgs.msg", "Status"),
            ("function_msgs/srv/SetSpeak", "function_msgs.srv", "SetSpeak"),
            ("function_msgs/srv/ControlFollowing", "function_msgs.srv", "ControlFollowing"),
            ("std_msgs/msg/String", "std_msgs.msg", "String")):
        try:
            mod = __import__(module, fromlist=[name])
            getattr(mod, name)
            types[label] = "loadable"
        except Exception as exc:
            types[label] = "FAILED: {}".format(exc)
    info["message_types"] = types

    rclpy, node = init_node("vbot_quickstart_doctor")
    try:
        time.sleep(1.5)  # 留出发现时间
        topics = dict(node.get_topic_names_and_types())
        services = dict(node.get_service_names_and_types())
        info["ros2_topic_count"] = len(topics)
        info["ros2_service_count"] = len(services)
        routes = {}
        for route in ("/bms_state", "/uwb/data", "/uwb/state", "/ota_version",
                      "/get_jpeg_images", "/set_speak", "/function/following"):
            found = topics.get(route) or services.get(route)
            routes[route] = found or "NOT_DISCOVERED"
        info["ros2_routes"] = routes

        # Aorta 原生侧发现（只读 list，不调用服务）
        for label, argv in (("aorta_topic_list", ["aorta", "topic", "list"]),
                            ("aorta_service_list", ["aorta", "service", "list"])):
            try:
                out = subprocess.run(argv, capture_output=True, text=True, timeout=25)
                text = out.stdout + out.stderr
                hits = [ln.strip() for ln in text.splitlines()
                        if any(k in ln for k in ("bms_state", "uwb/", "ota_version",
                                                 "get_jpeg_images", "set_speak",
                                                 "function/following"))]
                info[label] = {"exit": out.returncode,
                               "total_lines": len(text.splitlines()),
                               "relevant": hits}
            except Exception as exc:
                info[label] = "error: {}".format(exc)

        # 应用版本：只认实际收到的样本
        try:
            from std_msgs.msg import String
            msg = read_one_topic(node, rclpy, String, "/ota_version", 12.0, "doctor")
            raw = str(msg.data)
            info["application_version_raw"] = raw
            info["application_version"] = raw.split("~")[0]
            info["application_version_supported"] = (
                info["application_version"] in ("V1.6.0-15", "V1.6.0-17"))
        except AgentError as exc:
            info["application_version_raw"] = None
            info["application_version_note"] = (
                "观测窗口内未收到 /ota_version 样本，已安装应用版本保持未确认: "
                + exc.message)

        # 电量样本（只读订阅，不触发拍照或播报）
        try:
            from lowlevel_msg.msg import BmsState
            bms = read_one_topic(node, rclpy, BmsState, "/bms_state", 10.0,
                                 "doctor", transient_local=True)
            info["bms_sample"] = {"soc_percent": float(bms.soc_percent),
                                  "voltage_mv": int(bms.voltage_mv),
                                  "current_ma": int(bms.current_ma),
                                  "charge_state": int(bms.charge_state),
                                  "is_charger_connected": bool(bms.is_charger_connected)}
        except AgentError as exc:
            info["bms_sample"] = None
            info["bms_sample_note"] = "未收到样本: " + exc.message
        emit_meta(info)
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---------------------------------------------------------------------------
# 运动（站起 / 趴下 / 安全停止）
#
# 契约依据 vbot-lab release/V1.6.0：
#   docs/interfaces/locomotion.zh-CN.md「站起与趴下」+ recipes/locomotion
#   站起 = /locomotion/set_run_mode: MANUAL=0, target_state=1,
#          显式 has_is_traction_user_param=true 且 is_traction_user_param=false
#          （不得用 FIXED_STAND 替代）
#   趴下 = /sm/action/lowlevel: SAFE_LAYDOWN_SEQUENCE=4, target_state=1
#   安全停止 = /sm/action/lowlevel: SAFE_STOP_SEQUENCE=3, target_state=1
#   完成判据：service 受理 != 完成；站起需 body/task_report 的 EXECUTE 终态，
#   再观察连续 3 个推进样本的站姿（仅观察，不作因果完成报告）。
#
# ROS 侧差异（已实机核实）：software_msgs/LocomotionStatus 没有 heartbeat_seq，
#   stamp_ns 是状态快照时间（状态不变时恒定），只有 header.stamp 每 100ms 推进。
#   因此用 header.stamp 推进证明流新鲜，用 stamp_ns 记录状态快照时间。
# ---------------------------------------------------------------------------

POSTURE_NAMES = {0: "UNKNOWN", 1: "STANDING", 2: "LYING", 3: "TRANSITIONING"}
MOTION_NAMES = {0: "IDLE", 1: "RECOVERING", 2: "EMERGENCY"}


def _header_ns(msg):
    return int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec)


def _status_snapshot(msg):
    return {"header_ns": _header_ns(msg), "stamp_ns": int(msg.stamp_ns),
            "posture": int(msg.posture), "posture_name": POSTURE_NAMES.get(int(msg.posture)),
            "motion": int(msg.motion), "motion_name": MOTION_NAMES.get(int(msg.motion)),
            "current_action": str(msg.current_action), "source": str(msg.source)}


def _open_motion_streams(node, rclpy, want_task_report, want_action_report):
    """在发送任何请求**之前**建立订阅。返回 (samples, reports, subs)。"""
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy)
    from software_msgs.msg import LocomotionStatus

    samples, reports = [], []
    subs = []
    q_status = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          history=HistoryPolicy.KEEP_LAST, depth=1)
    subs.append(node.create_subscription(
        LocomotionStatus, "/locomotion/status",
        lambda m: samples.append(_status_snapshot(m)), q_status))
    q_report = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE,
                          history=HistoryPolicy.KEEP_LAST, depth=10)
    if want_task_report:
        from aorta_msgs.msg import TaskReport
        subs.append(node.create_subscription(
            TaskReport, "/locomotion/body/task_report",
            lambda m: reports.append(m), q_report))
    if want_action_report:
        from aorta_msgs.msg import ActionReport
        subs.append(node.create_subscription(
            ActionReport, "/locomotion/action_report",
            lambda m: reports.append(m), q_report))
    return samples, reports, subs


def _pump(rclpy, node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=min(0.1, max(0.01, end - time.monotonic())))


def _await_live_status(rclpy, node, samples, timeout, require_idle):
    """等到 header.stamp 推进（证明流是活的），再检查姿态前置条件。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        headers = {s["header_ns"] for s in samples}
        if len(headers) >= 2:
            break
    else:
        raise AgentError("motion", "在 {:.1f}s 内 /locomotion/status 的 header.stamp 未推进".format(timeout),
                         "状态流不新鲜，拒绝发送运动请求；先查运控发布者")
    latest = samples[-1]
    log("前置姿态 posture={} motion={} action={} stamp_ns={}".format(
        latest["posture_name"], latest["motion_name"],
        latest["current_action"], latest["stamp_ns"]))
    if require_idle and (latest["motion"] != 0 or latest["posture"] not in (1, 2)):
        raise AgentError(
            "motion",
            "机器人不处于空闲的已知姿态（posture={} motion={}），拒绝改变模式".format(
                latest["posture_name"], latest["motion_name"]),
            "先现场查明状态；不要在此状态下站起或趴下")
    return latest


def op_posture():
    """只读：报告当前姿态与状态流新鲜度。不发送任何控制请求。"""
    timeout = env_float("VBOT_SAMPLE_TIMEOUT", 8.0)
    rclpy, node = init_node("vbot_quickstart_posture")
    try:
        samples, _, subs = _open_motion_streams(node, rclpy, False, False)
        try:
            latest = _await_live_status(rclpy, node, samples, timeout, require_idle=False)
            emit_meta({"op": "posture", "ok": True, "latest": latest,
                       "samples": len(samples),
                       "distinct_header_ns": len({s["header_ns"] for s in samples}),
                       "note": "header.stamp 推进证明流新鲜；stamp_ns 是状态快照时间"})
        finally:
            for sub in subs:
                node.destroy_subscription(sub)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def op_follow():
    """开关 FOLLOWING=1；ON 允许从 CONNECTED 启动，并在受理后核对测距。"""
    import uuid
    from function_msgs.srv import ControlFollowing
    from uwb_location.msg import UWB
    from uwb_msgs.msg import Status
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy)

    target = os.environ.get("VBOT_FOLLOW_TARGET", "")
    target_state = env_int("VBOT_TARGET_STATE", -1)
    mode = env_int("VBOT_MODE", -1)
    pre_check = os.environ.get("VBOT_PRE_CHECK", "0") == "1"
    stop_distance = env_float("VBOT_STOP_DISTANCE", 0.0)
    if stop_distance != 0.0 and not 0.3 <= stop_distance <= 5.0:
        raise AgentError("motion", "stop_distance 需为 0.0 或 0.3–5.0 m: {}".format(stop_distance))
    if target == "off" and stop_distance != 0.0:
        raise AgentError("motion", "OFF 不接受 stop_distance 覆盖")
    if target not in ("on", "off") or target_state != (1 if target == "on" else 0):
        raise AgentError("motion", "跟随目标状态参数不一致: {!r}/{}".format(target, target_state))
    if mode != 1:
        raise AgentError("motion", "本命令只允许 ControlFollowing.FOLLOWING=1，拒绝其他模式")
    if target == "off" and pre_check:
        raise AgentError("motion", "OFF 不使用 pre_check")
    sample_timeout = env_float("VBOT_SAMPLE_TIMEOUT", 6.0)
    svc_timeout = env_float("VBOT_SERVICE_TIMEOUT", 5.0)
    rclpy, node = init_node("vbot_quickstart_follow_" + target)
    states = []
    ranges = []
    subs = []
    try:
        samples, _, motion_subs = _open_motion_streams(node, rclpy, False, False)
        subs.extend(motion_subs)
        if target == "on":
            q_state = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST, depth=1)
            q_ranging = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST, depth=5)

            def on_state(msg):
                states.append((msg, time.monotonic()))
                del states[:-20]

            def on_ranging(msg):
                ranges.append((msg, time.monotonic()))
                del ranges[:-20]

            # 请求前建立订阅，才能区分请求前后的 CONNECTED/RANGING 与测距。
            subs.append(node.create_subscription(Status, "/uwb/state", on_state, q_state))
            subs.append(node.create_subscription(UWB, "/uwb/data", on_ranging, q_ranging))

        # OFF 是停止路径，不要求站立/空闲或标签在线；ON/OFF 都要求本体状态流新鲜。
        latest = _await_live_status(
            rclpy, node, samples, min(8.0, sample_timeout), require_idle=(target == "on"))
        if target == "on":
            if latest["posture"] != 1:
                raise AgentError(
                    "motion", "开启跟随前要求已站立且空闲，当前 posture={}".format(
                        latest["posture_name"]),
                    "先现场确认并用 stand 命令站起；本命令不隐式站起")

            # transient-local 的第一帧可能只是保留快照；第二个接收事件才证明状态在更新。
            state_deadline = time.monotonic() + sample_timeout
            while len(states) < 2 and time.monotonic() < state_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not states:
                raise AgentError("tag", "开启跟随前未收到 /uwb/state",
                                 "核对标签发布者与连接状态")
            if len(states) < 2:
                raise AgentError("tag", "开启跟随前 /uwb/state 只有保留快照，未观察到后续更新",
                                 "状态新鲜度不足，不要开启跟随")
            connection_state = int(states[-1][0].state)
            if connection_state not in (1, 2):
                raise AgentError(
                    "tag", "开启跟随前标签未连接，当前 state={}".format(connection_state),
                    "先在 App 中配对/连接标签；CONNECTED 或 RANGING 均可提交 ON")

            # UWB 检查期间订阅仍在 spin；提交前再次确认本体状态已推进且保持站立空闲。
            previous_header = latest["header_ns"]
            status_deadline = time.monotonic() + min(2.0, sample_timeout)
            while samples[-1]["header_ns"] <= previous_header and time.monotonic() < status_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if samples[-1]["header_ns"] <= previous_header:
                raise AgentError("motion", "提交前 /locomotion/status 未继续推进",
                                 "状态可能已过期，拒绝开启跟随")
            latest = samples[-1]
            if latest["posture"] != 1 or latest["motion"] != 0:
                raise AgentError(
                    "motion", "提交前本体状态已变化: posture={} motion={}".format(
                        latest["posture_name"], latest["motion_name"]),
                    "保持无其他控制者；重新只读检查后再决定")

        req_id = "vbot-quickstart-follow-{}-{}".format(target, uuid.uuid4().hex)
        request = ControlFollowing.Request()
        request.target_state = target_state
        request.mode = 1                       # FOLLOWING；ON/OFF 使用同一模式域
        request.req_id = req_id
        request.pre_check = pre_check
        request.x = 0.0                        # 以下导航字段在 FOLLOWING 中不使用
        request.y = 0.0
        request.yaw = 0.0
        request.goal_frame = ""
        request.stop_distance = stop_distance   # 0=设备默认；ON 可显式覆盖
        request.max_xvel = 0.0                  # 不覆盖设备速度配置
        request.prompt = ""
        log("提交 follow {} target_state={} mode=1 pre_check={} req_id={}".format(
            target, target_state, pre_check, req_id))
        emit_meta({"op": "follow", "phase": "submitting", "target": target,
                   "target_state": target_state, "mode": 1, "mode_name": "FOLLOWING",
                   "pre_check": pre_check, "req_id": req_id})
        submitted_s = time.monotonic()
        range_stamp_at_submit = _header_ns(ranges[-1][0]) if ranges else 0
        response = call_service(node, rclpy, ControlFollowing, "/function/following",
                                request, svc_timeout, "motion")
        accepted = bool(response.success) and int(response.error_code) == 0
        emit_meta({"op": "follow", "phase": "service_reply", "target": target,
                   "req_id": req_id, "pre_check": pre_check,
                   "accepted": accepted, "success": bool(response.success),
                   "error_code": int(response.error_code),
                   "message": str(response.message),
                   "completion": "acknowledged_only",
                   "note": "公开接口没有独立的当前 FOLLOWING 状态；受理不等于实际跟随已启停"})
        if not accepted:
            raise AgentError(
                "motion", "/function/following 未受理: success={} error_code={} message={}".format(
                    response.success, response.error_code, response.message),
                "检查其他控制者、设备状态和标签会话；不要自动重发")

        if target == "on" and not pre_check:
            # CONNECTED 时 ON 可能正是启动测距的动作，因此把 RANGING/位置作为受理后检查。
            # 失败时不重发；结果保持未知。
            deadline = time.monotonic() + sample_timeout
            last_stamp = range_stamp_at_submit
            advancing = 0
            latest_advancing = None
            observed_state = None
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                post_states = [msg for msg, rx in states
                               if rx >= submitted_s and int(msg.state) == 2]
                if post_states:
                    observed_state = post_states[-1]
                for msg, rx in ranges:
                    if rx < submitted_s:
                        continue
                    stamp = _header_ns(msg)
                    if stamp > last_stamp:
                        last_stamp = stamp
                        advancing += 1
                        latest_advancing = msg
                if observed_state is not None and advancing >= 2:
                    break
            active = observed_state is not None and advancing >= 2
            result = {"op": "follow", "phase": "activation_check", "target": target,
                      "req_id": req_id, "ranging_observed": active,
                      "post_request_ranging_state": observed_state is not None,
                      "advancing_range_samples": advancing,
                      "position_semantics": "relative polar; not map x/y",
                      "note": "测距证据只确认数据路径，不证明实际跟随运动或 App 状态"}
            if latest_advancing is not None:
                for field in ("distance", "angle", "pitch", "distance_filtered", "angle_filtered"):
                    _finite_float(getattr(latest_advancing, field), field, "tag")
                confidence = int(latest_advancing.pos_confidence)
                if not 0 <= confidence <= 100:
                    raise AgentError("tag", "pos_confidence 超出 0–100: {}".format(confidence))
                result["latest_position"] = {
                    "distance_m": float(latest_advancing.distance),
                    "angle_deg": float(latest_advancing.angle),
                    "pitch_deg": float(latest_advancing.pitch),
                    "pos_confidence": confidence,
                    "header_stamp_ns": _header_ns(latest_advancing),
                }
            emit_meta(result)
    finally:
        for sub in subs:
            node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()

def op_step():
    """受控有界小步：站立空闲前置、20Hz /vel_cmd、退出强制归零。"""
    from geometry_msgs.msg import Twist
    from software_msgs.msg import LocomotionStatus
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy, LivelinessPolicy)
    from rclpy.duration import Duration

    distance = env_float("VBOT_STEP_DISTANCE", 0.0)
    speed = env_float("VBOT_STEP_SPEED", 0.1)
    if not 0.05 <= abs(distance) <= 0.5:
        raise AgentError("motion", "step distance 需为 0.05–0.5 m: {}".format(distance))
    if not 0.05 <= speed <= 0.2:
        raise AgentError("motion", "step speed 需为 0.05–0.2 m/s: {}".format(speed))
    duration = abs(distance) / speed
    rclpy, node = init_node("vbot_quickstart_step")
    q_status = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          history=HistoryPolicy.KEEP_LAST, depth=1)
    q_vel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=1,
                       liveliness=LivelinessPolicy.MANUAL_BY_TOPIC,
                       liveliness_lease_duration=Duration(nanoseconds=200000000),
                       deadline=Duration(nanoseconds=100000000))
    pub = node.create_publisher(Twist, "/vel_cmd", q_vel)
    samples = []
    sub = node.create_subscription(
        LocomotionStatus, "/locomotion/status",
        lambda m: samples.append(_status_snapshot(m)), q_status)
    period = 0.05
    sign = 1.0 if distance > 0 else -1.0
    try:
        _await_live_status(rclpy, node, samples, 8.0, require_idle=True)
        if samples[-1]["posture"] != 1:
            raise AgentError("motion", "小步要求 STANDING，当前为 {}".format(
                samples[-1]["posture_name"]), "先确认站立稳定")
        emit_meta({"op": "step", "phase": "started", "distance_m": distance,
                   "speed_mps": speed, "duration_s": round(duration, 3)})
        end = time.monotonic() + duration
        while time.monotonic() < end:
            msg = Twist()
            msg.linear.x = sign * speed
            msg.linear.y = 0.0
            msg.linear.z = 0.0
            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = 0.0
            pub.publish(msg)
            pub.assert_liveliness()
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(period)
    finally:
        for _ in range(8):
            pub.publish(Twist())
            pub.assert_liveliness()
            time.sleep(period)
        emit_meta({"op": "step", "phase": "stopped", "distance_m": distance,
                   "speed_mps": speed, "duration_s": round(duration, 3),
                   "zero_sent": True,
                   "completion": "commanded_only"})
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)
        node.destroy_node()
        rclpy.shutdown()


def op_stand():
    import uuid
    from function_msgs.srv import SetRunMode

    timeout = env_float("VBOT_MOTION_TIMEOUT", 25.0)
    svc_timeout = env_float("VBOT_SERVICE_TIMEOUT", 5.0)
    rclpy, node = init_node("vbot_quickstart_stand")
    try:
        samples, reports, subs = _open_motion_streams(node, rclpy, True, False)
        try:
            _await_live_status(rclpy, node, samples, min(8.0, timeout), require_idle=True)
            req_id = "vbot-quickstart-stand-" + uuid.uuid4().hex
            request = SetRunMode.Request()
            request.target_state = 1
            request.mode = 0                       # MANUAL（RL_TROT），不是 FIXED_STAND
            request.req_id = req_id
            request.pre_check = False
            request.has_is_traction_user_param = True
            request.is_traction_user_param = False  # 文档要求显式 false
            log("提交站起 req_id={}".format(req_id))
            emit_meta({"op": "stand", "phase": "submitting", "req_id": req_id})
            response = call_service(node, rclpy, SetRunMode, "/locomotion/set_run_mode",
                                    request, svc_timeout, "motion")
            accepted = bool(response.success) and int(response.error_code) == 0
            emit_meta({"op": "stand", "phase": "service_reply", "req_id": req_id,
                       "accepted": accepted, "error_code": int(response.error_code),
                       "message": str(response.message),
                       "note": "受理只表示控制器启动请求被接受，不表示物理站起完成"})
            if not accepted:
                raise AgentError("motion",
                                 "set_run_mode 未受理: success={} error_code={} message={}".format(
                                     response.success, response.error_code, response.message),
                                 "检查是否有其他控制者或并发任务")

            # 等相同 req_id 的 EXECUTE 终态
            deadline = time.monotonic() + timeout
            execute_seen = False
            while time.monotonic() < deadline and not execute_seen:
                rclpy.spin_once(node, timeout_sec=0.1)
                for rep in reports:
                    if str(rep.req_id) != req_id:
                        continue
                    if int(rep.result_type) != 3:   # RESULT_TYPE_LOCOMOTION_TASK_RESULT
                        continue
                    if int(rep.result_locomotion_task_result.stage) != 2:  # EXECUTE
                        continue
                    execute_seen = True
                    emit_meta({"op": "stand", "phase": "execute_terminal", "req_id": req_id,
                               "task_status": int(rep.status), "reason": str(rep.reason),
                               "diagnostic": str(rep.diagnostic),
                               "completion_point": "action_started"})
                    if int(rep.status) != 0:
                        raise AgentError("motion",
                                         "站起 EXECUTE 终态失败 status={} reason={}".format(
                                             rep.status, rep.reason),
                                         "现场检查机器人；不要自动重发")
                    break
            if not execute_seen:
                raise AgentError("motion",
                                 "在 {:.1f}s 内未收到 req_id={} 的 EXECUTE 终态".format(timeout, req_id),
                                 "结果未知，设备可能仍在动作；用停止方式并现场检查，不要盲目重发")

            # 观察连续 3 个推进样本的站姿（仅观察，状态消息没有 req_id）
            last_header = samples[-1]["header_ns"] if samples else 0
            matching = 0
            observed = None
            while time.monotonic() < deadline and matching < 3:
                rclpy.spin_once(node, timeout_sec=0.1)
                for s in samples:
                    if s["header_ns"] <= last_header:
                        continue
                    last_header = s["header_ns"]
                    target = (s["posture"] == 1 and s["motion"] == 0
                              and s["current_action"] == "RL_TROT")
                    matching = matching + 1 if target else 0
                    observed = s
                    if matching >= 3:
                        break
            emit_meta({"op": "stand", "phase": "observed", "req_id": req_id,
                       "target_state_observed": matching >= 3,
                       "consecutive_matching": matching,
                       "observation_only": True, "completion": False,
                       "action_continues": True, "latest": observed,
                       "note": "状态无 req_id，此为观察结果而非因果完成报告；"
                               "程序退出后控制器仍持续运行"})
            if matching < 3:
                raise AgentError("motion",
                                 "EXECUTE 已成功，但未观察到连续 3 个站姿样本（最后 {}）".format(observed),
                                 "现场确认实际姿态与稳定性；必要时用 lie-down 停止")
        finally:
            for sub in subs:
                node.destroy_subscription(sub)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def op_lowlevel_action():
    """趴下 / 安全停止。op 由 VBOT_OP 决定（lie_down / safe_stop）。"""
    import uuid
    from software_msgs.srv import LowlevelAction

    op = os.environ.get("VBOT_OP", "")
    mode = 4 if op == "lie_down" else 3   # SAFE_LAYDOWN_SEQUENCE / SAFE_STOP_SEQUENCE
    label = "lie-down" if op == "lie_down" else "safe-stop"
    timeout = env_float("VBOT_MOTION_TIMEOUT", 25.0)
    svc_timeout = env_float("VBOT_SERVICE_TIMEOUT", 5.0)
    rclpy, node = init_node("vbot_quickstart_" + op)
    try:
        samples, reports, subs = _open_motion_streams(node, rclpy, False, True)
        try:
            # safe-stop 是停止手段，不能被它要中断的状态挡住：只要求流新鲜。
            # lie-down 仍按示例要求空闲已知姿态。
            _await_live_status(rclpy, node, samples, min(8.0, timeout),
                               require_idle=(op == "lie_down"))
            req_id = "vbot-quickstart-{}-{}".format(op, uuid.uuid4().hex)
            request = LowlevelAction.Request()
            request.target_state = 1
            request.mode = mode
            request.req_id = req_id
            request.pre_check = False
            request.action_path = ""
            request.action_params_json = ""
            log("提交 {} mode={} req_id={}".format(label, mode, req_id))
            emit_meta({"op": op, "phase": "submitting", "req_id": req_id, "mode": mode})
            response = call_service(node, rclpy, LowlevelAction, "/sm/action/lowlevel",
                                    request, svc_timeout, "motion")
            accepted = bool(response.success) and int(response.error_code) == 0
            emit_meta({"op": op, "phase": "service_reply", "req_id": req_id,
                       "accepted": accepted, "error_code": int(response.error_code),
                       "message": str(response.message)})
            if not accepted:
                raise AgentError("motion",
                                 "{} 未受理: error_code={} message={}".format(
                                     label, response.error_code, response.message),
                                 "查 error_detail 与现场状态")
            deadline = time.monotonic() + timeout
            terminal = None
            while time.monotonic() < deadline and terminal is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                for rep in reports:
                    if str(rep.req_id) == req_id and int(rep.action_family) == 0:  # BODY
                        terminal = rep
                        break
            if terminal is None:
                raise AgentError("motion",
                                 "在 {:.1f}s 内未收到 req_id={} 的 BODY 终态".format(timeout, req_id),
                                 "结果未知；检查状态，不要盲目重发")
            emit_meta({"op": op, "phase": "terminal", "req_id": req_id,
                       "terminal_status": int(terminal.terminal_status),
                       "error_code": int(terminal.error_code),
                       "reason": str(terminal.reason),
                       "action_name": str(terminal.action_name)})
            if int(terminal.terminal_status) != 0 or int(terminal.error_code) != 0:
                raise AgentError("motion",
                                 "{} 终态失败 terminal_status={} error_code={} reason={}".format(
                                     label, terminal.terminal_status,
                                     terminal.error_code, terminal.reason),
                                 "现场检查机器人状态")
        finally:
            for sub in subs:
                node.destroy_subscription(sub)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def op_wake():
    """退出低功耗模式（站起的合法前置步骤）。data=false 退出。

    依据 docs/interfaces/system-peripherals.zh-CN.md「低功耗服务」：
    ROS 2 同名服务 std_srvs/srv/SetBool，data=true 进入 / false 退出。
    退出后读 /sm/status 确认状态机已离开 POWER_SAVING，不凭服务成功推断。
    """
    from std_srvs.srv import SetBool
    from software_msgs.msg import SystemStateMachineStatus

    svc_timeout = env_float("VBOT_SERVICE_TIMEOUT", 5.0)
    rclpy, node = init_node("vbot_quickstart_wake")
    try:
        request = SetBool.Request()
        request.data = False  # 退出低功耗
        response = call_service(node, rclpy, SetBool, "/system/power_saving/enable",
                                request, svc_timeout, "motion")
        ok = bool(response.success)
        emit_meta({"op": "wake", "phase": "service_reply", "success": ok,
                   "message": str(response.message)})
        if not ok:
            raise AgentError("motion",
                             "退出低功耗未成功: success={} message={}".format(
                                 response.success, response.message),
                             "查系统状态；不要重复猛发")
        # 确认状态机真的离开 POWER_SAVING
        from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                               HistoryPolicy)
        q = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=10)
        seen = []
        sub = node.create_subscription(
            SystemStateMachineStatus, "/sm/status",
            lambda m: seen.append(m), q)
        try:
            deadline = time.monotonic() + 10.0
            latest = None
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                states = [m for m in seen if int(m.category) == 0]
                if states:
                    latest = states[-1]
                    path = list(latest.active_state_path_names)
                    if not any("POWER_SAVING" in name for name in path):
                        break
            if latest is None:
                raise AgentError("motion", "退出低功耗后 10s 内未收到 /sm/status 状态样本",
                                 "结果未知；只读复查状态后再决定")
            path = list(latest.active_state_path_names)
            kv = {str(item.key): str(item.value) for item in latest.data}
            in_ps = kv.get("in_power_saving")
            emit_meta({"op": "wake", "phase": "state", "state_name": str(latest.state_name),
                       "active_state_path": path, "in_power_saving": in_ps,
                       "left_power_saving": not any("POWER_SAVING" in n for n in path)})
            if any("POWER_SAVING" in n for n in path):
                raise AgentError("motion",
                                 "服务返回成功但状态机仍在 POWER_SAVING: {}".format(path),
                                 "不要在此状态下站起；复查系统状态")
        finally:
            node.destroy_subscription(sub)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _stdin_command():
    """非阻塞读一行 stdin 命令；无数据返回 None。EOF 抛 EOFError。"""
    import select
    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
    if not ready:
        return None
    line = sys.stdin.readline()
    if line == "":
        raise EOFError
    line = line.strip()
    if not line:
        return None
    try:
        obj = json.loads(line)
    except ValueError:
        log("忽略非法 stdin 命令: {!r}".format(line[:60]))
        return None
    return obj if isinstance(obj, dict) else None


def op_stream():
    """常驻图传：按目标 fps 循环调用 /get_jpeg_images，输出 JPEG 记录。

    与速度控制分会话运行，相机阻塞不会拖停运动控制。
    stdin 收 {"t":"quit"} 或 EOF 时退出。
    """
    from camera_msgs.srv import GetJpegImages
    from camera_msgs.msg import JpegRequest

    fps = env_float("VBOT_STREAM_FPS", 3.0)
    fps = max(0.5, min(fps, 5.0))  # bridge 服务限速 5/s
    interval = 1.0 / fps
    width = env_int("VBOT_WIDTH", 960)
    height = env_int("VBOT_HEIGHT", 540)
    quality = env_int("VBOT_QUALITY", 70)
    rclpy, node = init_node("vbot_quickstart_stream")
    client = node.create_client(GetJpegImages, "/get_jpeg_images")
    frames = 0
    snap = None
    try:
        if not client.wait_for_service(timeout_sec=5.0):
            raise AgentError("camera", "/get_jpeg_images 未发现提供方", "图传无法启动")
        emit_meta({"op": "stream", "phase": "started", "fps": fps,
                   "width": width, "height": height, "quality": quality})
        next_capture = 0.0
        while True:
            try:
                cmd = _stdin_command()
            except EOFError:
                break
            if cmd:
                t = cmd.get("t")
                if t == "quit":
                    break
                if t == "snap":
                    # single-writer 占用按会话持有：高分辨率截图必须由本会话自己拍
                    snap = (int(cmd.get("width", 1920)), int(cmd.get("height", 1080)),
                            int(cmd.get("quality", 90)))
            now = time.monotonic()
            if snap is None and now < next_capture:
                time.sleep(0.02)
                continue
            if snap is not None:
                w, h, q = snap
                snap = None
                is_snap = True
            else:
                w, h, q = width, height, quality
                is_snap = False
                next_capture = now + interval
            request = GetJpegImages.Request()
            item = JpegRequest()
            item.channel_id = 0
            item.width = w
            item.height = h
            item.quality = q
            item.undistort = False
            request.request = [item]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
            if future.done() and future.exception() is None and future.result() is not None:
                items = list(future.result().response)
                if items and int(items[0].status) == 0:
                    data = bytes(items[0].data)
                    if data:
                        if not is_snap:
                            emit_jpeg(frames, 0, int(items[0].width), int(items[0].height), data)
                            frames += 1
                        else:
                            emit_meta({"op": "stream", "phase": "snap_begin"})
                            emit_jpeg(frames, 0, int(items[0].width), int(items[0].height), data)
                            emit_meta({"op": "stream", "phase": "snap_done"})
                else:
                    emit_meta({"op": "stream", "phase": "frame_error",
                               "status": int(items[0].status) if items else None})
            else:
                emit_meta({"op": "stream", "phase": "frame_timeout"})
        emit_meta({"op": "stream", "phase": "stopped", "frames": frames})
    finally:
        node.destroy_client(client)
        node.destroy_node()
        rclpy.shutdown()


def op_teleop():
    """常驻速度控制：从 stdin 收速度设定，按 20Hz 发布 /vel_cmd。

    契约（schemas/ros2/routes.json 行 25）：linear.x/y ∈ [-0.5,0.5] m/s，
    angular.z ∈ [-1,1] rad/s，linear.z/angular.x/angular.y 必须精确为 0。
    设备侧 deadman：超过 0.2s 未收到新设定即归零（bridge 另有 250ms 归零）。
    退出前连发零指令再关闭 publisher。
    """
    from geometry_msgs.msg import Twist
    from software_msgs.msg import LocomotionStatus
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy, LivelinessPolicy)
    from rclpy.duration import Duration

    rclpy, node = init_node("vbot_quickstart_teleop")
    # 实机读取的两端 QoS：
    #   /locomotion/status  PUB: AUTOMATIC liveliness, TRANSIENT_LOCAL
    #   /vel_cmd            SUB: MANUAL_BY_TOPIC lease 250ms, deadline 100ms
    # 订阅与发布必须分别匹配，不能共用一个 QoSProfile。
    q_sub = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
    q_pub = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=1,
                       liveliness=LivelinessPolicy.MANUAL_BY_TOPIC,
                       liveliness_lease_duration=Duration(nanoseconds=200000000),
                       deadline=Duration(nanoseconds=100000000))
    pub = node.create_publisher(Twist, "/vel_cmd", q_pub)
    samples = []
    sub = node.create_subscription(
        LocomotionStatus, "/locomotion/status",
        lambda m: samples.append(_status_snapshot(m)), q_sub)
    setpoint = (0.0, 0.0, 0.0)
    last_rx = 0.0
    DEADMAN = 0.2
    PERIOD = 0.05  # 20 Hz
    last_meta = 0.0
    published = 0
    try:
        emit_meta({"op": "teleop", "phase": "started", "deadman_s": DEADMAN,
                   "rate_hz": 1.0 / PERIOD})
        while True:
            try:
                cmd = _stdin_command()
            except EOFError:
                break
            if cmd:
                t = cmd.get("t")
                if t == "quit":
                    break
                if t == "vel":
                    vx = max(-0.5, min(0.5, float(cmd.get("vx", 0.0))))
                    vy = max(-0.5, min(0.5, float(cmd.get("vy", 0.0))))
                    wz = max(-1.0, min(1.0, float(cmd.get("wz", 0.0))))
                    setpoint = (vx, vy, wz)
                    last_rx = time.monotonic()
                elif t == "stop":
                    setpoint = (0.0, 0.0, 0.0)
                    last_rx = time.monotonic()
            now = time.monotonic()
            # 驱动订阅回调（姿态），否则 samples 永远为空
            rclpy.spin_once(node, timeout_sec=0.0)
            stale = (now - last_rx) > DEADMAN or last_rx == 0.0
            vx, vy, wz = (0.0, 0.0, 0.0) if stale else setpoint
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.linear.z = 0.0
            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = float(wz)
            pub.publish(msg)
            pub.assert_liveliness()  # MANUAL_BY_TOPIC 需在 lease 内显式断言
            published += 1
            if now - last_meta >= 1.0:
                last_meta = now
                latest = samples[-1] if samples else None
                emit_meta({"op": "teleop", "phase": "status",
                           "commanded": [vx, vy, wz], "deadman_zero": stale,
                           "published": published, "posture": latest})
            time.sleep(PERIOD)
    finally:
        # 退出前连发零指令，再释放 publisher
        for _ in range(6):
            zero = Twist()
            pub.publish(zero)
            pub.assert_liveliness()
            time.sleep(PERIOD)
        emit_meta({"op": "teleop", "phase": "stopped", "published": published,
                   "zero_sent": True})
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)
        node.destroy_node()
        rclpy.shutdown()


def op_rcp_preset():
    """通过 RCP ExecuteTask 执行完整预设（如 actions/WAVE.json）。

    bridge 同时只允许一个 goal，其余 GOAL_BUSY。顺序提交、等待终态。
    结果 duration_ms/error_category；取消是请求，需等取消终态。
    """
    import uuid
    from aorta_msgs.action import ExecuteTask

    preset = os.environ.get("VBOT_PRESET", "")
    if not preset:
        raise AgentError("motion", "未指定预设（VBOT_PRESET 为空）")
    timeout = env_float("VBOT_MOTION_TIMEOUT", 30.0)
    rclpy, node = init_node("vbot_quickstart_rcp")
    from rclpy.action import ActionClient
    client = ActionClient(node, ExecuteTask, "/rcp/execute_task")
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            raise AgentError("motion", "/rcp/execute_task 未发现提供方", "RCP 不可用")
        goal = ExecuteTask.Goal()
        goal.source = "vbot-quickstart"
        goal.input_type = 2  # INPUT_TYPE_DAG_PRESET_REF
        goal.input_dag_preset_ref.relative_path = preset
        goal.input_dag_preset_ref.template_args = []
        goal.has_user_interaction_context = False
        req_id = "vbot-quickstart-rcp-" + uuid.uuid4().hex
        log("提交预设 {} req_id={}".format(preset, req_id))
        emit_meta({"op": "rcp", "phase": "submitting", "preset": preset, "req_id": req_id})
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=timeout)
        if not send_future.done():
            raise AgentError("motion", "提交预设超时", "结果未知")
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise AgentError("motion", "预设 goal 被拒绝（可能 GOAL_BUSY：已有任务在执行）",
                             "等当前任务终态后再提交；不要并发提交")
        emit_meta({"op": "rcp", "phase": "accepted", "preset": preset})
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=timeout)
        if not result_future.done():
            raise AgentError("motion", "等待预设终态超时",
                             "任务可能仍在执行；关闭终端不等于取消")
        result = result_future.result().result
        emit_meta({"op": "rcp", "phase": "terminal", "preset": preset,
                   "duration_ms": int(result.duration_ms),
                   "error_category": int(result.error_category)})
        if int(result.error_category) != 0:
            raise AgentError("motion",
                             "预设终态 error_category={}".format(result.error_category),
                             "查设备状态；不要自动重试")
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()


OPS = {"photo": op_photo, "battery": op_battery, "tag_monitor": op_tag_monitor,
       "speak": op_speak, "doctor": op_doctor, "posture": op_posture,
       "follow": op_follow, "step": op_step, "stand": op_stand,
       "lie_down": op_lowlevel_action, "safe_stop": op_lowlevel_action,
       "wake": op_wake, "stream": op_stream, "teleop": op_teleop,
       "rcp": op_rcp_preset}


def main():
    op = os.environ.get("VBOT_OP", "")
    exit_code = 0
    if op not in OPS:
        emit_error("device_env", "未知操作 VBOT_OP={!r}".format(op))
        exit_code = 1
    else:
        log("op={} python={}".format(op, sys.version.split()[0]))
        try:
            OPS[op]()
        except AgentError as exc:
            emit_error(exc.stage, exc.message, exc.hint)
            exit_code = 1
        except BaseException as exc:
            import traceback
            traceback.print_exc()
            stage = {"photo": "camera", "battery": "battery",
                     "tag_monitor": "tag", "speak": "speak",
                     "follow": "motion", "step": "motion"}.get(op, "device_env")
            emit_error(stage, "{}: {}".format(type(exc).__name__, exc),
                       "加 --verbose 查看设备完整堆栈")
            exit_code = 1
    try:
        _PROTO.close()
    except Exception:
        pass
    sys.stderr.flush()
    os._exit(exit_code)


if __name__ == "__main__":
    main()