#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""本地测试：不连接设备、不触发拍照或播报。

覆盖 JPEG 校验（含 EOI 后零填充）、Base64 记录传输、错误阶段归类、
北京时间命名与同名序号、电量数值拒绝规则、UWB 实时监控输出和跟随安全门。

运行（电脑本地终端）：
    python -m unittest discover -s tests -v
"""

import base64
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from datetime import datetime, timedelta, timezone

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import vbot_demo as V  # noqa: E402

FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "fixtures", "sample.jpeg")


def make_records(data, status=0, width=None, height=None, sha=None,
                 nbytes=None, extra_lines=(), omit_end=False,
                 b64_corrupt=False):
    """构造与设备侧一致的记录流。"""
    digest = sha or hashlib.sha256(data).hexdigest()
    begin = {"index": 0, "status": status,
             "width": width if width is not None else 1812,
             "height": height if height is not None else 664,
             "nbytes": nbytes if nbytes is not None else len(data),
             "sha256": digest}
    encoded = base64.b64encode(data).decode("ascii")
    if b64_corrupt:
        encoded = encoded[:20] + "!!!not-base64!!!" + encoded[20:]
    lines = [V.JPEG_BEGIN + json.dumps(begin) + "\n"]
    lines += [encoded[i:i + 76] + "\n" for i in range(0, len(encoded), 76)]
    if not omit_end:
        lines += [V.JPEG_END + json.dumps({"index": 0, "nbytes": len(data),
                                           "sha256": digest}) + "\n"]
    lines += list(extra_lines)
    return lines


class TestJpegValidation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(FIXTURE, "rb") as handle:
            cls.jpeg = handle.read()

    def test_valid_fixture(self):
        info = V.validate_jpeg(self.jpeg)
        self.assertEqual((info["width"], info["height"]), (1812, 664))
        self.assertEqual(info["padding_bytes_stripped"], 0)

    def test_zero_padding_after_eoi_tolerated(self):
        for pad in (1, 7, 64, 4096):
            info = V.validate_jpeg(self.jpeg + b"\x00" * pad)
            self.assertEqual(info["padding_bytes_stripped"], pad)
            self.assertEqual(info["bytes_jpeg"], len(self.jpeg))
            self.assertEqual((info["width"], info["height"]), (1812, 664))

    def test_strip_padding_is_lossless(self):
        clean, pad = V.strip_eoi_padding(self.jpeg + b"\x00" * 32)
        self.assertEqual(clean, self.jpeg)
        self.assertEqual(pad, 32)

    def test_nonzero_trailing_garbage_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.validate_jpeg(self.jpeg + b"\x01\x02")
        self.assertEqual(ctx.exception.stage, "transport")

    def test_truncated_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.validate_jpeg(self.jpeg[:len(self.jpeg) // 2])
        self.assertEqual(ctx.exception.stage, "transport")

    def test_empty_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.validate_jpeg(b"")
        self.assertEqual(ctx.exception.stage, "transport")

    def test_bad_soi_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.validate_jpeg(b"\x00\x01" + self.jpeg[2:])
        self.assertEqual(ctx.exception.stage, "transport")

    def test_all_zero_payload_rejected(self):
        with self.assertRaises(V.DemoError):
            V.validate_jpeg(b"\x00" * 100)


class TestTransport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(FIXTURE, "rb") as handle:
            cls.jpeg = handle.read()

    def test_roundtrip(self):
        stream = V.RecordStream(make_records(self.jpeg))
        stream.parse()
        self.assertEqual(stream.jpeg, self.jpeg)
        self.assertEqual(stream.jpeg_meta["status"], 0)

    def test_roundtrip_with_padding(self):
        padded = self.jpeg + b"\x00" * 128
        stream = V.RecordStream(make_records(padded))
        stream.parse()
        self.assertEqual(stream.jpeg, padded)

    def test_sha256_mismatch(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.RecordStream(make_records(self.jpeg, sha="0" * 64)).parse()
        self.assertEqual(ctx.exception.stage, "transport")
        self.assertIn("SHA256", ctx.exception.message)

    def test_length_mismatch(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.RecordStream(make_records(self.jpeg, nbytes=len(self.jpeg) + 1)).parse()
        self.assertEqual(ctx.exception.stage, "transport")

    def test_missing_end_marker(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.RecordStream(make_records(self.jpeg, omit_end=True)).parse()
        self.assertEqual(ctx.exception.stage, "transport")
        self.assertIn("VBOT-JPEG-END", ctx.exception.message)

    def test_non_base64_inside_record(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.RecordStream(make_records(self.jpeg, b64_corrupt=True)).parse()
        self.assertEqual(ctx.exception.stage, "transport")

    def test_unmarked_stdout_is_protocol_error(self):
        lines = make_records(self.jpeg, extra_lines=["some random log line\n"])
        with self.assertRaises(V.DemoError) as ctx:
            V.RecordStream(lines).parse()
        self.assertEqual(ctx.exception.stage, "protocol")

    def test_meta_record_accepted(self):
        lines = make_records(
            self.jpeg,
            extra_lines=[V.REC_META + json.dumps({"op": "photo", "ok": True}) + "\n"])
        stream = V.RecordStream(lines)
        stream.parse()
        self.assertEqual(stream.metas[-1]["op"], "photo")

    def test_device_error_record_surfaced(self):
        lines = [V.REC_ERROR + json.dumps(
            {"stage": "camera", "message": "status=3", "hint": "check channel"}) + "\n"]
        stream = V.RecordStream(lines)
        stream.parse()
        self.assertEqual(stream.error["stage"], "camera")

    def test_two_jpegs_rejected(self):
        lines = make_records(self.jpeg) + make_records(self.jpeg)
        with self.assertRaises(V.DemoError) as ctx:
            V.RecordStream(lines).parse()
        self.assertEqual(ctx.exception.stage, "transport")


class TestSave(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="vbot-test-")
        with open(FIXTURE, "rb") as handle:
            self.jpeg = handle.read()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_beijing_naming_and_absolute_path(self):
        stamp = V.beijing_stamp(datetime(2026, 11, 25, 7, 8, 9,
                                        tzinfo=timezone.utc))
        self.assertEqual(stamp, "20261125_150809")  # UTC 07:08:09 -> 北京 15:08:09
        path = V.save_photo(self.jpeg, os.path.join(self.tmp, "photos"), stamp)
        self.assertTrue(os.path.isabs(path))
        self.assertEqual(os.path.basename(path), "photo_20261125_150809.jpg")
        with open(path, "rb") as handle:
            self.assertEqual(handle.read(), self.jpeg)

    def test_collision_appends_sequence(self):
        out = os.path.join(self.tmp, "photos")
        stamp = "20261125_150809"
        first = V.save_photo(self.jpeg, out, stamp)
        second = V.save_photo(self.jpeg, out, stamp)
        third = V.save_photo(self.jpeg, out, stamp)
        self.assertEqual(os.path.basename(first), "photo_20261125_150809.jpg")
        self.assertEqual(os.path.basename(second), "photo_20261125_150809_1.jpg")
        self.assertEqual(os.path.basename(third), "photo_20261125_150809_2.jpg")

    def test_existing_file_never_overwritten(self):
        out = os.path.join(self.tmp, "photos")
        os.makedirs(out)
        target = os.path.join(out, "photo_20261125_150809.jpg")
        with open(target, "wb") as handle:
            handle.write(b"DO NOT TOUCH")
        V.save_photo(self.jpeg, out, "20261125_150809")
        with open(target, "rb") as handle:
            self.assertEqual(handle.read(), b"DO NOT TOUCH")

    def test_save_stage_when_path_is_file(self):
        blocker = os.path.join(self.tmp, "blocker")
        with open(blocker, "w") as handle:
            handle.write("x")
        with self.assertRaises(V.DemoError) as ctx:
            V.save_photo(self.jpeg, blocker)
        self.assertEqual(ctx.exception.stage, "save")

    def test_beijing_stamp_ignores_local_tz(self):
        utc_noon = datetime(2026, 11, 25, 12, 0, 0, tzinfo=timezone.utc)
        self.assertEqual(V.beijing_stamp(utc_noon), "20261125_200000")
        self.assertEqual(V.beijing_stamp(utc_noon + timedelta(hours=13)),
                         "20261126_090000")  # 跨日


class TestBatteryParsing(unittest.TestCase):
    def test_valid(self):
        got = V.parse_soc({"soc_percent": 58.0})
        self.assertEqual(got["percent"], 58)
        self.assertEqual(got["text"], "当前电量百分之五十八")

    def test_rounding_shared_by_display_and_speech(self):
        got = V.parse_soc({"soc_percent": 57.6})
        self.assertEqual(got["percent"], 58)
        self.assertIn("五十八", got["text"])

    def test_missing_field_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.parse_soc({})
        self.assertEqual(ctx.exception.stage, "battery")

    def test_none_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.parse_soc({"soc_percent": None})
        self.assertEqual(ctx.exception.stage, "battery")

    def test_nan_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.parse_soc({"soc_percent": float("nan")})
        self.assertEqual(ctx.exception.stage, "battery")

    def test_out_of_range_rejected(self):
        for bad in (-1.0, 100.5, 1e9):
            with self.assertRaises(V.DemoError) as ctx:
                V.parse_soc({"soc_percent": bad})
            self.assertEqual(ctx.exception.stage, "battery")

    def test_non_numeric_rejected(self):
        with self.assertRaises(V.DemoError) as ctx:
            V.parse_soc({"soc_percent": "unknown"})
        self.assertEqual(ctx.exception.stage, "battery")

    def test_zero_is_valid_not_a_default(self):
        self.assertEqual(V.parse_soc({"soc_percent": 0.0})["percent"], 0)

    def test_chinese_numerals(self):
        cases = {0: "零", 5: "五", 10: "十", 11: "十一", 20: "二十",
                 58: "五十八", 99: "九十九", 100: "一百"}
        for value, want in cases.items():
            self.assertEqual(V.int_to_zh(value), want)


class TestRemoteCommand(unittest.TestCase):
    def test_no_nounset_and_no_stdin_program(self):
        cmd = V.build_remote_command("print('hi')\n", {"VBOT_OP": "battery"})
        self.assertIn("set +u", cmd)
        self.assertNotIn("set -u", cmd)
        self.assertIn("python3 -c", cmd)
        self.assertIn("ROS_DOMAIN_ID=178", cmd)
        self.assertIn("ROS_LOCALHOST_ONLY=1", cmd)
        # 环境块必须在 python 之前
        self.assertLess(cmd.index("setup.bash"), cmd.index("python3 -c"))

    def test_params_are_shell_quoted(self):
        cmd = V.build_remote_command("pass\n", {"VBOT_SPEAK_TEXT": "a b'c;d"})
        self.assertIn("VBOT_SPEAK_TEXT=", cmd)
        self.assertNotIn("VBOT_SPEAK_TEXT=a b'c;d\n", cmd)

    def test_source_roundtrips_through_shell(self):
        # 只验证 python -c 的引号转义；设备环境块在 Mac 上不存在，不在此执行
        import shlex
        source = "import sys\nsys.stdout.write('QUOTE\\'TEST ' + str(1+1))\n"
        cmd = "exec python3 -c " + shlex.quote(source)
        out = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertEqual(out.stdout, "QUOTE'TEST 2")


class TestEndToEndWithFakeDevice(unittest.TestCase):
    """用本地假设备替换 ssh，验证完整管道与错误阶段归类。不连接实机。"""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="vbot-e2e-")
        with open(FIXTURE, "rb") as handle:
            self.jpeg = handle.read()
        self._orig = V.ssh_command

    def tearDown(self):
        V.ssh_command = self._orig
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _fake(self, stdout_text, stderr_text="", rc=0):
        script = os.path.join(self.tmp, "fake_device.py")
        with open(script, "w", encoding="utf-8") as handle:
            handle.write(
                "import sys\n"
                "sys.stderr.write({!r})\n"
                "sys.stdout.write({!r})\n"
                "sys.exit({})\n".format(stderr_text, stdout_text, rc))
        V.ssh_command = lambda host, remote, allow_password=False: [
            sys.executable, script]

    def test_photo_pipeline_saves_file(self):
        self._fake("".join(make_records(self.jpeg)))
        stream = V.run_on_device("fake", "pass\n", {}, timeout=30)
        info = V.validate_jpeg(stream.jpeg)
        path = V.save_photo(stream.jpeg, os.path.join(self.tmp, "photos"))
        self.assertEqual(info["width"], 1812)
        with open(path, "rb") as handle:
            self.assertEqual(handle.read(), self.jpeg)

    def test_camera_error_stage(self):
        self._fake(V.REC_ERROR + json.dumps(
            {"stage": "camera", "message": "相机响应 status=3", "hint": ""}) + "\n", rc=1)
        with self.assertRaises(V.DemoError) as ctx:
            V.run_on_device("fake", "pass\n", {}, timeout=30)
        self.assertEqual(ctx.exception.stage, "camera")

    def test_transport_error_stage(self):
        self._fake("".join(make_records(self.jpeg, sha="f" * 64)))
        with self.assertRaises(V.DemoError) as ctx:
            V.run_on_device("fake", "pass\n", {}, timeout=30)
        self.assertEqual(ctx.exception.stage, "transport")

    def test_battery_error_stage(self):
        self._fake(V.REC_ERROR + json.dumps(
            {"stage": "battery", "message": "10s 内没有收到 /bms_state 样本"}) + "\n",
            rc=1)
        with self.assertRaises(V.DemoError) as ctx:
            V.run_on_device("fake", "pass\n", {}, timeout=30)
        self.assertEqual(ctx.exception.stage, "battery")

    def test_speak_error_stage(self):
        self._fake(V.REC_ERROR + json.dumps(
            {"stage": "speak", "message": "success=false error_code=7"}) + "\n", rc=1)
        with self.assertRaises(V.DemoError) as ctx:
            V.run_on_device("fake", "pass\n", {}, timeout=30)
        self.assertEqual(ctx.exception.stage, "speak")

    def test_ssh_auth_failure_classification(self):
        self._fake("", "vbot@192.168.126.2: Permission denied (publickey,password).\n",
                   rc=255)
        with self.assertRaises(V.DemoError) as ctx:
            V.run_on_device("fake", "pass\n", {}, timeout=30)
        self.assertEqual(ctx.exception.stage, "ssh")
        self.assertIn("ssh-copy-id", ctx.exception.hint)

    def test_device_env_failure_classification(self):
        self._fake("", "VBOT_ENV_FAIL ros_setup\n", rc=90)
        with self.assertRaises(V.DemoError) as ctx:
            V.run_on_device("fake", "pass\n", {}, timeout=30)
        self.assertEqual(ctx.exception.stage, "device_env")

    def test_logs_never_leak_into_photo(self):
        noisy = "ros2 daemon warning\n[device-agent] op=photo\n"
        self._fake("".join(make_records(self.jpeg)), stderr_text=noisy)
        stream = V.run_on_device("fake", "pass\n", {}, timeout=30)
        self.assertEqual(stream.jpeg, self.jpeg)

    def test_meta_callback_is_streaming_not_deferred_until_exit(self):
        marker = os.path.join(self.tmp, "after_first")
        first = V.REC_META + json.dumps({"op": "tag_monitor", "seq": 1}) + "\n"
        second = V.REC_META + json.dumps({"op": "tag_monitor", "seq": 2}) + "\n"
        script = os.path.join(self.tmp, "slow_device.py")
        with open(script, "w", encoding="utf-8") as handle:
            handle.write(
                "import os, sys, time\n"
                "sys.stdout.write({!r}); sys.stdout.flush()\n"
                "time.sleep(0.1)\n"
                "open({!r}, 'w').close()\n"
                "sys.stdout.write({!r}); sys.stdout.flush()\n".format(
                    first, marker, second))
        V.ssh_command = lambda host, remote, allow_password=False: [
            sys.executable, script]
        observed = []
        stream = V.run_on_device(
            "fake", "pass\n", {}, timeout=30,
            on_meta=lambda meta: observed.append((meta["seq"], os.path.exists(marker))))
        self.assertEqual(observed[0], (1, False))
        self.assertEqual([m["seq"] for m in stream.metas], [1, 2])


class TestCommandsWithFakeDevice(unittest.TestCase):
    """覆盖用户实际会跑的 cmd_photo / cmd_battery 代码路径。不连接实机。"""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="vbot-cmd-")
        with open(FIXTURE, "rb") as handle:
            self.jpeg = handle.read()
        self._orig = V.ssh_command
        self.calls = []

    def tearDown(self):
        V.ssh_command = self._orig
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _fake_sequence(self, responses):
        """每次 SSH 调用按顺序返回 (stdout, stderr, rc)。"""
        state = {"i": 0}

        def factory(host, remote, allow_password=False):
            idx = state["i"]
            state["i"] += 1
            self.calls.append(remote)
            stdout_text, stderr_text, rc = responses[min(idx, len(responses) - 1)]
            script = os.path.join(self.tmp, "fake_%d.py" % idx)
            with open(script, "w", encoding="utf-8") as handle:
                handle.write("import sys\nsys.stderr.write({!r})\n"
                             "sys.stdout.write({!r})\nsys.exit({})\n"
                             .format(stderr_text, stdout_text, rc))
            return [sys.executable, script]

        V.ssh_command = factory

    def _args(self, argv):
        return V.build_parser().parse_args(argv)

    def _run(self, argv, responses):
        self._fake_sequence(responses)
        import io
        from contextlib import redirect_stdout
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = V.main(argv)
        return rc, buf.getvalue()

    def test_photo_success_prints_absolute_beijing_path(self):
        out = os.path.join(self.tmp, "photos")
        rc, printed = self._run(
            ["photo", "--output", out],
            [("".join(make_records(self.jpeg)), "", 0)])
        self.assertEqual(rc, 0)
        path = printed.strip()
        self.assertTrue(os.path.isabs(path))
        self.assertRegex(os.path.basename(path),
                         r"^photo_\d{8}_\d{6}\.jpg$")
        with open(path, "rb") as handle:
            self.assertEqual(handle.read(), self.jpeg)
        self.assertEqual(len(self.calls), 1)
        self.assertIn("VBOT_OP=photo", self.calls[0])

    def test_photo_zero_padding_stripped_before_save(self):
        out = os.path.join(self.tmp, "photos")
        padded = self.jpeg + b"\x00" * 256
        rc, printed = self._run(
            ["photo", "--output", out],
            [("".join(make_records(padded)), "", 0)])
        self.assertEqual(rc, 0)
        with open(printed.strip(), "rb") as handle:
            saved = handle.read()
        self.assertEqual(saved, self.jpeg)  # 零填充已剥离
        self.assertTrue(saved.endswith(b"\xff\xd9"))

    def test_photo_camera_status_nonzero_is_camera_stage(self):
        out = os.path.join(self.tmp, "photos")
        err = V.REC_ERROR + json.dumps(
            {"stage": "camera", "message": "相机响应 status=3（非 SUCCESS）"}) + "\n"
        self._fake_sequence([(err, "", 1)])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_photo(self._args(["photo", "--output", out]))
        self.assertEqual(ctx.exception.stage, "camera")
        self.assertFalse(os.path.exists(out))  # 失败不留半成品

    def test_photo_response_vs_decoded_size_mismatch_is_transport(self):
        out = os.path.join(self.tmp, "photos")
        lines = make_records(self.jpeg, width=999, height=999)
        self._fake_sequence([("".join(lines), "", 0)])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_photo(self._args(["photo", "--output", out]))
        self.assertEqual(ctx.exception.stage, "transport")

    def test_photo_request_vs_response_size_difference_is_allowed(self):
        # 请求 1920x1080，通道返回 1812x664：属正常通道选择，必须成功保存
        out = os.path.join(self.tmp, "photos")
        rc, printed = self._run(
            ["photo", "--output", out, "--width", "1920", "--height", "1080"],
            [("".join(make_records(self.jpeg, width=1812, height=664)), "", 0)])
        self.assertEqual(rc, 0)
        self.assertTrue(os.path.exists(printed.strip()))

    def test_photo_transport_corruption_is_transport_stage(self):
        out = os.path.join(self.tmp, "photos")
        self._fake_sequence([("".join(make_records(self.jpeg, sha="a" * 64)), "", 0)])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_photo(self._args(["photo", "--output", out]))
        self.assertEqual(ctx.exception.stage, "transport")

    def test_photo_save_failure_is_save_stage(self):
        blocker = os.path.join(self.tmp, "blocker")
        with open(blocker, "w") as handle:
            handle.write("x")
        self._fake_sequence([("".join(make_records(self.jpeg)), "", 0)])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_photo(self._args(["photo", "--output", blocker]))
        self.assertEqual(ctx.exception.stage, "save")

    def test_battery_display_without_speak_makes_one_call(self):
        meta = V.REC_META + json.dumps(
            {"op": "battery", "soc_percent": 58.0, "voltage_mv": 41730,
             "current_ma": -850, "charge_state": 1}) + "\n"
        rc, printed = self._run(["battery"], [(meta, "", 0)])
        self.assertEqual(rc, 0)
        self.assertIn("电量: 58%", printed)
        self.assertNotIn("播报文本", printed)
        self.assertEqual(len(self.calls), 1)

    def test_battery_speak_uses_exact_displayed_value(self):
        battery_meta = V.REC_META + json.dumps(
            {"op": "battery", "soc_percent": 57.6, "voltage_mv": 41700,
             "current_ma": -900, "charge_state": 1}) + "\n"
        speak_meta = V.REC_META + json.dumps(
            {"op": "speak", "ok": True, "status": 0, "error_code": 0,
             "message": "", "spoken_text": "当前电量百分之五十八"}) + "\n"
        rc, printed = self._run(["battery", "--speak"],
                                [(battery_meta, "", 0), (speak_meta, "", 0)])
        self.assertEqual(rc, 0)
        self.assertIn("电量: 58%", printed)          # 57.6 四舍五入为 58
        self.assertIn("播报文本: 当前电量百分之五十八", printed)
        self.assertEqual(len(self.calls), 2)
        self.assertIn("VBOT_OP=speak", self.calls[1])
        self.assertIn("五十八", self.calls[1])       # 播报文本与显示同源
        self.assertIn("VBOT_OP=battery", self.calls[0])

    def test_battery_read_failure_never_speaks(self):
        err = V.REC_ERROR + json.dumps(
            {"stage": "battery", "message": "在 10.0s 内没有收到 /bms_state 的样本"}) + "\n"
        self._fake_sequence([(err, "", 1)])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_battery(self._args(["battery", "--speak"]))
        self.assertEqual(ctx.exception.stage, "battery")
        self.assertEqual(len(self.calls), 1)  # 绝不进入播报

    def test_battery_invalid_soc_never_speaks(self):
        meta = V.REC_META + json.dumps(
            {"op": "battery", "soc_percent": None}) + "\n"
        self._fake_sequence([(meta, "", 0)])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_battery(self._args(["battery", "--speak"]))
        self.assertEqual(ctx.exception.stage, "battery")
        self.assertEqual(len(self.calls), 1)

    def test_speak_failure_is_speak_stage(self):
        battery_meta = V.REC_META + json.dumps(
            {"op": "battery", "soc_percent": 58.0}) + "\n"
        err = V.REC_ERROR + json.dumps(
            {"stage": "speak", "message": "success=false error_code=7"}) + "\n"
        self._fake_sequence([(battery_meta, "", 0), (err, "", 1)])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_battery(self._args(["battery", "--speak"]))
        self.assertEqual(ctx.exception.stage, "speak")


class TestTagMonitorAndFollow(unittest.TestCase):
    """UWB 监控和跟随命令的本地假设备测试，不加载 ROS、不联系实机。"""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="vbot-tag-")
        self._orig = V.ssh_command
        self.calls = []

    def tearDown(self):
        V.ssh_command = self._orig
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _run(self, argv, records):
        script = os.path.join(self.tmp, "fake.py")

        def factory(host, remote, allow_password=False):
            self.calls.append(remote)
            with open(script, "w", encoding="utf-8") as handle:
                handle.write("import sys\nsys.stdout.write({!r})\n".format(
                    "".join(V.REC_META + json.dumps(m) + "\n" for m in records)))
            return [sys.executable, script]

        V.ssh_command = factory
        import io
        from contextlib import redirect_stderr, redirect_stdout
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            rc = V.main(argv)
        return rc, out.getvalue(), err.getvalue()

    @staticmethod
    def _monitor_records(position=True):
        state = {"state": 2 if position else 0,
                 "state_name": "RANGING" if position else "IDLE",
                 "mode": 0, "mode_name": "BLE", "battery_percent": 87,
                 "stream_fresh": True}
        ranging = None
        if position:
            ranging = {"distance_m": 1.25, "angle_deg": 12.0, "pitch_deg": -3.0,
                       "pos_confidence": 95, "usable": True, "stream_fresh": True,
                       "source_time_known": True}
        return [
            {"op": "tag_monitor", "phase": "started", "duration_s": 10.0},
            {"op": "tag_monitor", "phase": "sample", "seq": 1,
             "tag_state": state, "tag_position": ranging,
             "robot_battery": {"soc_percent": 0.0, "voltage_mv": 40000,
                               "stream_fresh": True}},
            {"op": "tag_monitor", "phase": "summary", "ok": True,
             "state_samples": 2, "ranging_samples": 5 if position else 0,
             "battery_samples": 2},
        ]

    def test_tag_monitor_human_output_and_zero_battery(self):
        rc, out, _ = self._run(["tag-monitor"], self._monitor_records())
        self.assertEqual(rc, 0)
        self.assertIn("位置=1.250m 水平+12.0° 俯仰-3.0° 置信度=95", out)
        self.assertIn("标签电量=87%", out)
        self.assertIn("狗电量=0% 40.00V", out)  # 0% 是有效读数，不是缺失
        self.assertIn("VBOT_OP=tag_monitor", self.calls[0])
        self.assertIn("VBOT_MONITOR_RATE=5.0", self.calls[0])

    def test_tag_monitor_json_preserves_missing_position_as_null(self):
        rc, out, _ = self._run(["tag-monitor", "--json"], self._monitor_records(False))
        self.assertEqual(rc, 0)
        rows = [json.loads(line) for line in out.splitlines()]
        self.assertEqual([row["phase"] for row in rows], ["started", "sample", "summary"])
        self.assertIsNone(rows[1]["tag_position"])
        self.assertEqual(rows[1]["tag_state"]["state_name"], "IDLE")
        self.assertEqual(rows[1]["robot_battery"]["soc_percent"], 0.0)

    def test_follow_on_uses_documented_request_parameters(self):
        records = [
            {"op": "follow", "phase": "submitting", "target": "on",
             "req_id": "req-on", "pre_check": False},
            {"op": "follow", "phase": "service_reply", "target": "on",
             "req_id": "req-on", "accepted": True, "error_code": 0, "message": "ok"},
            {"op": "follow", "phase": "activation_check", "target": "on",
             "req_id": "req-on", "ranging_observed": True, "advancing_range_samples": 2,
             "latest_position": {"distance_m": 1.5, "angle_deg": -5.0,
                                 "pitch_deg": 2.0, "pos_confidence": 90}},
        ]
        rc, out, _ = self._run(["follow", "on", "--confirm-motion"], records)
        self.assertEqual(rc, 0)
        self.assertIn("VBOT_OP=follow", self.calls[0])
        self.assertIn("VBOT_FOLLOW_TARGET=on", self.calls[0])
        self.assertIn("VBOT_TARGET_STATE=1", self.calls[0])
        self.assertIn("VBOT_MODE=1", self.calls[0])
        self.assertIn("VBOT_PRE_CHECK=0", self.calls[0])
        self.assertIn("VBOT_STOP_DISTANCE=0.0", self.calls[0])
        self.assertIn("已受理；这不等于实际跟随已开始", out)

    def test_follow_on_accepted_without_ranging_is_not_success(self):
        records = [
            {"op": "follow", "phase": "service_reply", "target": "on",
             "req_id": "req-unknown", "accepted": True, "error_code": 0, "message": "ok"},
            {"op": "follow", "phase": "activation_check", "target": "on",
             "req_id": "req-unknown", "ranging_observed": False,
             "advancing_range_samples": 0},
        ]
        rc, out, err = self._run(["follow", "on", "--confirm-motion"], records)
        self.assertEqual(rc, 1)
        self.assertIn("accepted=True", out)
        self.assertIn("已受理，但观察窗口内未确认", err)
        self.assertNotIn("数据路径已确认", out)

    def test_follow_stop_distance_is_forwarded_and_bounded(self):
        records = [
            {"op": "follow", "phase": "service_reply", "target": "on",
             "req_id": "req-close", "accepted": True, "error_code": 0, "message": "ok"},
            {"op": "follow", "phase": "activation_check", "target": "on",
             "req_id": "req-close", "ranging_observed": True,
             "advancing_range_samples": 2},
        ]
        rc, _, _ = self._run(
            ["follow", "on", "--confirm-motion", "--stop-distance", "0.6"], records)
        self.assertEqual(rc, 0)
        self.assertIn("VBOT_STOP_DISTANCE=0.6", self.calls[-1])
        self.assertNotEqual(
            V.main(["follow", "on", "--confirm-motion", "--stop-distance", "0.1"]), 0)

    def test_follow_off_and_precheck_parameters(self):
        base = {"op": "follow", "phase": "service_reply", "accepted": True,
                "error_code": 0, "message": "ok"}
        rc, out, _ = self._run(
            ["follow", "off", "--confirm-motion"],
            [dict(base, target="off", req_id="req-off")])
        self.assertEqual(rc, 0)
        self.assertIn("VBOT_TARGET_STATE=0", self.calls[-1])
        self.assertIn("VBOT_MODE=1", self.calls[-1])
        self.assertIn("跟随 OFF 已受理", out)
        rc, out, _ = self._run(
            ["follow", "on", "--confirm-motion", "--pre-check"],
            [dict(base, target="on", req_id="req-check", pre_check=True)])
        self.assertEqual(rc, 0)
        self.assertIn("VBOT_PRE_CHECK=1", self.calls[-1])
        self.assertIn("预检请求成功返回", out)


class TestDeviceAgentSource(unittest.TestCase):
    """防止跟随生命周期回退到“必须先 RANGING”的旧实现。"""

    def test_follow_allows_connected_and_checks_ranging_after_request(self):
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            "device", "vbot_device_agent.py")
        with open(path, "r", encoding="utf-8") as handle:
            source = handle.read()
        self.assertNotIn("开启跟随前标签未处于 RANGING", source)
        self.assertIn("CONNECTED 或 RANGING 均可提交 ON", source)
        self.assertIn("phase\": \"activation_check", source)
        self.assertIn("advancing >= 2", source)


class TestMotionGates(unittest.TestCase):
    """运动命令必须有显式 --confirm-motion；缺省时绝不发请求。"""

    def setUp(self):
        self._orig = V.ssh_command
        self.calls = []

        def spy(host, remote, allow_password=False):
            self.calls.append(remote)
            raise AssertionError("运动命令在未确认时不应发起 SSH")

        V.ssh_command = spy

    def tearDown(self):
        V.ssh_command = self._orig

    def test_stand_requires_confirm(self):
        parser = V.build_parser()
        for argv, func in ((["stand"], V.cmd_motion), (["lie-down"], V.cmd_motion),
                           (["safe-stop"], V.cmd_motion), (["wake"], V.cmd_wake),
                           (["follow", "on"], V.cmd_follow),
                           (["follow", "off"], V.cmd_follow),
                           (["step", "0.15"], V.cmd_step)):
            with self.assertRaises(V.DemoError) as ctx:
                func(parser.parse_args(argv))
            self.assertEqual(ctx.exception.stage, "motion")
        self.assertEqual(self.calls, [])

    def test_main_returns_1_on_missing_confirm(self):
        self.assertEqual(V.main(["stand"]), 1)
        self.assertEqual(V.main(["follow", "on"]), 1)
        self.assertEqual(self.calls, [])

    def test_step_rejects_out_of_bounds_before_ssh(self):
        for argv in (["step", "0.01", "--confirm-motion"],
                     ["step", "0.6", "--confirm-motion"],
                     ["step", "0.15", "--speed", "0.3", "--confirm-motion"]):
            with self.assertRaises(V.DemoError) as ctx:
                V.cmd_step(V.build_parser().parse_args(argv))
            self.assertEqual(ctx.exception.stage, "motion")
        self.assertEqual(self.calls, [])

    def test_follow_off_rejects_precheck_before_ssh(self):
        args = V.build_parser().parse_args(
            ["follow", "off", "--confirm-motion", "--pre-check"])
        with self.assertRaises(V.DemoError) as ctx:
            V.cmd_follow(args)
        self.assertEqual(ctx.exception.stage, "motion")
        self.assertEqual(self.calls, [])


if __name__ == "__main__":
    unittest.main(verbosity=2)