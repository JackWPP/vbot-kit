"""``vbotkit.device.motion`` 的离线测试。

全部使用假 ROS 后端与假 Twist 发布器，默认不连接机器狗、不启动 rclpy。
覆盖：参数校验、只读前置（状态流新鲜/姿态/低功耗）、五个动作的请求字段与
完成度语义、服务拒绝/超时不自动重试、以及 20 Hz 速度流的限幅、deadman 与退出归零。
"""

from __future__ import annotations

import math
import time
import unittest

import support  # noqa: F401  （把 src 放进 sys.path）

from vbotkit.device import motion
from vbotkit.errors import EXIT_CODES, Code, Stage, VbotError, exit_code_for

STATUS = motion.ROUTE_LOCOMOTION_STATUS["topic"]
SM_STATUS = motion.ROUTE_SM_STATUS["topic"]
BODY_REPORT = motion.ROUTE_BODY_TASK_REPORT["topic"]
ACTION_REPORT = motion.ROUTE_ACTION_REPORT["topic"]
SET_RUN_MODE = motion.SERVICE_SET_RUN_MODE["name"]
LOWLEVEL_ACTION = motion.SERVICE_LOWLEVEL_ACTION["name"]
HEAD_ACTION = motion.SERVICE_HEAD_ACTION["name"]
POWER_SAVING = motion.SERVICE_POWER_SAVING["name"]

ALLOWED_COMPLETION = {
    "commanded_only",
    "action_continues",
    "completed_signal",
    "observation_only",
}


class FakeRos:
    """实现 RosSession 的 wait_sample/call，按队列返回构造好的样本。"""

    def __init__(self, samples=None, responses=None, errors=None):
        self.samples = {
            topic: list(items) for topic, items in (samples or {}).items()
        }
        self.responses = dict(responses or {})
        self.errors = dict(errors or {})
        self.sample_calls = []
        self.service_calls = []

    def wait_sample(self, topic, type_str, qos, timeout):
        self.sample_calls.append(
            {"topic": topic, "type": type_str, "qos": qos, "timeout": timeout}
        )
        if float(timeout) <= 0.0:
            # motion._prime 用 0 s 超时探测缓存；真实后端在这里只建订阅。
            raise VbotError(
                Code.AGENT_TIMEOUT,
                "0 s 内未收到 {} 的样本".format(topic),
                stage=Stage.SERVICE_CALL,
            )
        if topic in self.errors:
            raise self.errors[topic]
        queue = self.samples.get(topic)
        if not queue:
            raise VbotError(
                Code.AGENT_TIMEOUT,
                "在 {:.1f}s 内未收到 {} 的样本".format(timeout, topic),
                stage=Stage.SERVICE_CALL,
            )
        sample = queue[0] if len(queue) == 1 else queue.pop(0)
        return {"sample": sample, "age_ms": 7}

    def call(self, name, type_str, fields, timeout):
        self.service_calls.append(
            {
                "name": name,
                "type": type_str,
                "fields": fields,
                "timeout": timeout,
            }
        )
        if name in self.errors:
            raise self.errors[name]
        if name not in self.responses:
            raise AssertionError("测试未为服务 {} 准备响应".format(name))
        response = self.responses[name]
        if callable(response):
            response = response(fields)
        return response


class FakeClock:
    """每次调用前进 ``step`` 秒，让有界等待在测试里快速收敛。"""

    def __init__(self, start=0.0, step=0.05):
        self.now = float(start)
        self.step = float(step)
        self.calls = 0

    def __call__(self):
        value = self.now
        self.now += self.step
        self.calls += 1
        return value


class FakePublisher:
    def __init__(self):
        self.messages = []
        self.liveliness = 0
        self.closed = False

    def publish(self, twist):
        self.messages.append(
            {
                "linear": dict(twist["linear"]),
                "angular": dict(twist["angular"]),
            }
        )

    def assert_liveliness(self):
        self.liveliness += 1

    def close(self):
        self.closed = True


def _failing_publisher_factory():
    raise VbotError(
        Code.RCLPY_UNAVAILABLE,
        "测试环境没有 rclpy",
        stage=Stage.DEVICE_ENV,
    )


def locomotion(stamp_s, *, posture=2, motion_code=0, action="RL_TROT"):
    return {
        "header": {"stamp": {"sec": stamp_s, "nanosec": 100}},
        "posture": posture,
        "motion": motion_code,
        "current_action": action,
        "source": "aorta",
        "stamp_ns": stamp_s * 1_000_000_000,
    }


def status_stream(*steps, posture=2, motion_code=0, action="RL_TROT"):
    return [
        locomotion(
            step,
            posture=posture,
            motion_code=motion_code,
            action=action,
        )
        for step in steps
    ]


def sm(*, in_power_saving=False, stamp_s=100, category=0):
    leaf = "POWER_SAVING" if in_power_saving else "MOTION_ACTIVE"
    names = ["ROOT", leaf]
    return {
        "header": {"stamp": {"sec": stamp_s, "nanosec": 0}},
        "category": category,
        "state_name": leaf,
        "active_state_path_ids": list(range(len(names))),
        "active_state_path_names": names,
        "message": "",
        "data": [
            {
                "key": "in_power_saving",
                "value": "true" if in_power_saving else "false",
            }
        ],
        "severity": 0,
        "is_active": True,
    }


def ok_response():
    return {"success": True, "message": "ok", "error_code": 0}


def rejected_response(error_code=1003):
    return {
        "success": False,
        "message": "safety rejected",
        "error_code": error_code,
    }


def task_report(req_id, *, status=0, result_type=3, stage=2, reason="ok"):
    return {
        "req_id": req_id,
        "status": status,
        "reason": reason,
        "result_type": result_type,
        "result_locomotion_task_result": {
            "stage": stage,
            "action_name": "set_run_mode",
            "retryable": False,
        },
        "diagnostic": "",
    }


def action_report(
    req_id, *, family=0, terminal=0, error_code=0, reason="ok"
):
    return {
        "req_id": req_id,
        "action_family": family,
        "action_name": "SAFE_LAYDOWN_SEQUENCE",
        "terminal_status": terminal,
        "error_code": error_code,
        "reason": reason,
    }


def inject_after_service(ros, topic, payload_factory):
    """服务调用后再把报告塞进队列，模拟“先发请求、后到终态”。"""

    def responder(fields):
        ros.samples[topic] = [payload_factory(fields)]
        return ok_response()

    return responder


class MotionTestBase(unittest.TestCase):
    def assert_vbot_error(self, code, callable_obj, *args, **kwargs):
        with self.assertRaises(VbotError) as ctx:
            callable_obj(*args, **kwargs)
        exception = ctx.exception
        self.assertIs(exception.code, code, str(exception))
        return exception

    def assert_completion(self, result):
        self.assertIn(result["completion"], ALLOWED_COMPLETION)
        return result["completion"]


# -- 安全元数据 ----------------------------------------------------------


class SafetyMetadataTests(unittest.TestCase):
    def test_deadman_and_heartbeat(self):
        self.assertEqual(motion.SAFETY["deadman_ms"], 200)
        self.assertEqual(motion.SAFETY["heartbeat_ms"], 250)
        self.assertTrue(motion.SAFETY["zero_on_exit"])
        self.assertEqual(motion.SAFETY["out_of_range"], "reject")

    def test_velocity_limits_match_routes_bounds(self):
        limits = motion.SAFETY["limits"]
        self.assertEqual(limits["linear_x"]["max"], 0.5)
        self.assertEqual(limits["linear_x"]["min"], -0.5)
        self.assertEqual(limits["linear_y"]["max"], 0.5)
        self.assertEqual(limits["angular_z"]["max"], 1.0)
        self.assertEqual(limits["angular_z"]["min"], -1.0)
        self.assertEqual(limits["rate_hz"], 20)
        self.assertEqual(
            limits["exact_zero_fields"],
            ("linear.z", "angular.x", "angular.y"),
        )

    def test_publish_path_clamps_to_limits(self):
        # 公开入口拒绝越界；发布路径仍要防御性限幅，绝不发出超界速度。
        twist = motion._twist(5.0, -5.0, 9.0)
        self.assertEqual(twist["linear"]["x"], 0.5)
        self.assertEqual(twist["linear"]["y"], -0.5)
        self.assertEqual(twist["angular"]["z"], 1.0)
        self.assertEqual(twist["linear"]["z"], 0.0)
        self.assertEqual(twist["angular"]["x"], 0.0)
        self.assertEqual(twist["angular"]["y"], 0.0)

    def test_zero_twist_keeps_untouched_axes_exact_zero(self):
        for axis in ("linear", "angular"):
            for component in ("x", "y", "z"):
                if (axis, component) in (("linear", "z"), ("angular", "x"), ("angular", "y")):
                    self.assertEqual(
                        motion.ZERO_TWIST[axis][component], 0.0
                    )
        self.assertEqual(motion.ZERO_TWIST, motion._twist(0.0, 0.0, 0.0))

    def test_route_constants_come_from_routes_json_shapes(self):
        self.assertEqual(motion.ROUTE_VELOCITY["topic"], "/vel_cmd")
        self.assertEqual(
            motion.ROUTE_VELOCITY["type"], "geometry_msgs/msg/Twist"
        )
        self.assertEqual(
            motion.SERVICE_SET_RUN_MODE["type"],
            "function_msgs/srv/SetRunMode",
        )
        self.assertEqual(
            motion.SERVICE_LOWLEVEL_ACTION["type"],
            "software_msgs/srv/LowlevelAction",
        )
        self.assertEqual(
            motion.SERVICE_HEAD_ACTION["type"], "lowlevel_msg/srv/HeadAction"
        )
        self.assertEqual(
            motion.SERVICE_POWER_SAVING["type"], "std_srvs/srv/SetBool"
        )
        self.assertEqual(motion.ROUTE_SM_STATUS["qos"]["durability"], "transient_local")
        self.assertEqual(motion.ROUTE_BODY_TASK_REPORT["qos"]["depth"], 10)


# -- 只读能力 ------------------------------------------------------------


class ReadAndPrecheckTests(MotionTestBase):
    def test_read_status_is_observation_only(self):
        ros = FakeRos(samples={STATUS: [locomotion(10, posture=1)]})
        result = motion.read_status(ros)
        self.assertEqual(self.assert_completion(result), "observation_only")
        self.assertEqual(result["status"]["posture"], 1)
        self.assertEqual(result["status"]["posture_name"], "STANDING")
        self.assertEqual(result["status"]["motion_name"], "IDLE")
        self.assertEqual(len(ros.sample_calls), 1)
        self.assertEqual(ros.sample_calls[0]["topic"], STATUS)

    def test_precheck_ready_when_standing_and_awake(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=1),
                SM_STATUS: [sm(in_power_saving=False)],
            }
        )
        result = motion.precheck(ros, clock=FakeClock())
        self.assertEqual(self.assert_completion(result), "observation_only")
        self.assertFalse(result["in_power_saving"])
        self.assertTrue(result["ready_for_motion"])

    def test_precheck_not_ready_in_power_saving(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=1),
                SM_STATUS: [sm(in_power_saving=True)],
            }
        )
        result = motion.precheck(ros, clock=FakeClock())
        self.assertFalse(result["ready_for_motion"])
        self.assertTrue(result["in_power_saving"])


# -- 站起 ----------------------------------------------------------------


class StandTests(MotionTestBase):
    def _ros(self, *, posture=2, motion_code=0, power_saving=False, **kwargs):
        responses = {
            SET_RUN_MODE: inject_after_service(
                None, BODY_REPORT, lambda fields: task_report(fields["req_id"])
            )
        }
        ros = FakeRos(
            samples={
                STATUS: status_stream(
                    10, 11, posture=posture, motion_code=motion_code
                ),
                SM_STATUS: [sm(in_power_saving=power_saving)],
            },
            responses=responses,
            **kwargs
        )
        # 让注入闭包拿到同一个 ros 实例
        ros.responses[SET_RUN_MODE] = inject_after_service(
            ros, BODY_REPORT, lambda fields: task_report(fields["req_id"])
        )
        return ros

    def test_stand_request_fields_and_completion(self):
        ros = self._ros()
        result = motion.stand(
            ros,
            {"req_id": "test-stand-1", "timeout_ms": 1000},
            clock=FakeClock(),
        )
        self.assertEqual(self.assert_completion(result), "action_continues")
        self.assertEqual(result["req_id"], "test-stand-1")
        self.assertFalse(result["terminal"]["stage"] == 1)
        self.assertEqual(result["terminal"]["stage"], 2)
        self.assertEqual(len(ros.service_calls), 1)
        call = ros.service_calls[0]
        self.assertEqual(call["name"], SET_RUN_MODE)
        self.assertEqual(call["type"], "function_msgs/srv/SetRunMode")
        self.assertEqual(call["fields"]["target_state"], 1)
        self.assertEqual(call["fields"]["mode"], motion.RUN_MODE["MANUAL"])
        self.assertEqual(call["fields"]["req_id"], "test-stand-1")
        self.assertIs(call["fields"]["pre_check"], False)
        self.assertIs(call["fields"]["has_is_traction_user_param"], True)
        self.assertIs(call["fields"]["is_traction_user_param"], False)
        self.assertEqual(call["timeout"], 5.0)

    def test_stand_primes_report_subscription_before_request(self):
        ros = self._ros()
        motion.stand(ros, {"req_id": "r-prime"}, clock=FakeClock())
        primed = [
            sample
            for sample in ros.sample_calls
            if sample["topic"] == BODY_REPORT
        ]
        self.assertTrue(primed)
        self.assertEqual(primed[0]["timeout"], 0.0)
        self.assertEqual(
            primed[0]["qos"]["durability"], "volatile"
        )

    def test_stand_status_stream_must_advance(self):
        ros = FakeRos(
            samples={STATUS: [locomotion(10)], SM_STATUS: [sm()]},
            responses={SET_RUN_MODE: ok_response()},
        )
        exc = self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertEqual(ros.service_calls, [])
        self.assertIn("没有推进", exc.message)

    def test_stand_status_unavailable_is_precondition_failure(self):
        ros = FakeRos(samples={SM_STATUS: [sm()]})
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )

    def test_stand_unknown_posture_is_rejected(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=3),
                SM_STATUS: [sm()],
            },
            responses={SET_RUN_MODE: ok_response()},
        )
        exc = self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertEqual(exit_code_for(exc), EXIT_CODES[Code.PRECONDITION_FAILED])
        self.assertEqual(ros.service_calls, [])

    def test_stand_recovering_motion_is_rejected(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=1, motion_code=1),
                SM_STATUS: [sm()],
            },
            responses={SET_RUN_MODE: ok_response()},
        )
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )

    def test_stand_in_power_saving_is_rejected(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm(in_power_saving=True)],
            },
            responses={SET_RUN_MODE: ok_response()},
        )
        exc = self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertIn("低功耗", exc.message)
        self.assertEqual(ros.service_calls, [])

    def test_stand_service_rejection_is_not_retried(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
            responses={SET_RUN_MODE: rejected_response(1003)},
        )
        exc = self.assert_vbot_error(
            Code.SERVICE_REJECTED,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertFalse(exc.retryable)
        self.assertEqual(exit_code_for(exc), EXIT_CODES[Code.SERVICE_REJECTED])
        self.assertEqual(len(ros.service_calls), 1)
        self.assertEqual(exc.detail["error_code"], 1003)
        self.assertIn("REJECTED", exc.message)

    def test_stand_terminal_failure_is_reported(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
        )
        ros.responses[SET_RUN_MODE] = inject_after_service(
            ros,
            BODY_REPORT,
            lambda fields: task_report(fields["req_id"], status=5, reason="no"),
        )
        exc = self.assert_vbot_error(
            Code.SERVICE_REJECTED,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertFalse(exc.retryable)
        self.assertIn("执行阶段失败", exc.message)

    def test_stand_missing_terminal_report_is_unknown(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
            responses={SET_RUN_MODE: ok_response()},
        )
        exc = self.assert_vbot_error(
            Code.SERVICE_TIMEOUT,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 300},
            clock=FakeClock(),
        )
        self.assertFalse(exc.retryable)
        self.assertEqual(exit_code_for(exc), EXIT_CODES[Code.SERVICE_TIMEOUT])
        self.assertEqual(len(ros.service_calls), 1)

    def test_stand_only_waits_for_own_req_id(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
        )

        def responder(fields):
            ros.samples[BODY_REPORT] = [
                task_report("some-other-request"),
                task_report("another-request"),
            ]
            return ok_response()

        ros.responses[SET_RUN_MODE] = responder
        exc = self.assert_vbot_error(
            Code.SERVICE_TIMEOUT,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 400},
            clock=FakeClock(),
        )
        self.assertEqual(exc.detail["last_other_req_id"], "another-request")

    def test_stand_prepare_then_execute(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
        )

        def responder(fields):
            req_id = fields["req_id"]
            ros.samples[BODY_REPORT] = [
                task_report(req_id, stage=1),
                task_report(req_id, stage=2),
            ]
            return ok_response()

        ros.responses[SET_RUN_MODE] = responder
        result = motion.stand(
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 1000},
            clock=FakeClock(),
        )
        self.assertEqual(result["terminal"]["stage"], 2)
        self.assertEqual(self.assert_completion(result), "action_continues")

    def test_stand_wrong_result_type_is_protocol_error(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
        )
        ros.responses[SET_RUN_MODE] = inject_after_service(
            ros,
            BODY_REPORT,
            lambda fields: task_report(fields["req_id"], result_type=2),
        )
        self.assert_vbot_error(
            Code.PROTOCOL_ERROR,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 500},
            clock=FakeClock(),
        )

    def test_stand_bad_req_id_is_bad_request(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
            responses={SET_RUN_MODE: ok_response()},
        )
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            motion.stand,
            ros,
            {"req_id": 17, "precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertEqual(ros.service_calls, [])

    def test_stand_unavailable_status_type_is_explicit(self):
        error = VbotError(
            Code.CAPABILITY_UNAVAILABLE,
            "software_msgs/msg/LocomotionStatus 不可用",
            stage=Stage.DEVICE_ENV,
        )
        ros = FakeRos(
            samples={},
            responses={SET_RUN_MODE: ok_response()},
            errors={STATUS: error},
        )
        exc = self.assert_vbot_error(
            Code.CAPABILITY_UNAVAILABLE,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertEqual(exit_code_for(exc), EXIT_CODES[Code.CAPABILITY_UNAVAILABLE])

    def test_stand_unreachable_service_is_not_retried(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
            errors={
                SET_RUN_MODE: VbotError(
                    Code.AGENT_TIMEOUT,
                    "服务 /locomotion/set_run_mode 在 5.0s 内不可达",
                    stage=Stage.SERVICE_CALL,
                )
            },
        )
        self.assert_vbot_error(
            Code.AGENT_TIMEOUT,
            motion.stand,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertEqual(len(ros.service_calls), 1)  # 只尝试一次，不重试

    def test_stand_timeout_must_be_bounded(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
            responses={SET_RUN_MODE: ok_response()},
        )
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            motion.stand,
            ros,
            {"timeout_ms": 10},
            clock=FakeClock(),
        )


# -- 趴下与安全停止 ------------------------------------------------------


class LowlevelTests(MotionTestBase):
    def _ros(self, service, report_topic, *, posture=2, motion_code=0):
        ros = FakeRos(
            samples={
                STATUS: status_stream(
                    10, 11, posture=posture, motion_code=motion_code
                ),
                SM_STATUS: [sm()],
            }
        )
        ros.responses[service] = inject_after_service(
            ros,
            report_topic,
            lambda fields: action_report(fields["req_id"]),
        )
        return ros

    def test_lie_down_request_and_completion(self):
        ros = self._ros(LOWLEVEL_ACTION, ACTION_REPORT)
        result = motion.lie_down(
            ros,
            {"req_id": "test-lie-1", "timeout_ms": 1000},
            clock=FakeClock(),
        )
        self.assertEqual(self.assert_completion(result), "completed_signal")
        self.assertEqual(result["mode"], motion.LOWLEVEL_MODE["SAFE_LAYDOWN_SEQUENCE"])
        self.assertEqual(result["terminal"]["terminal_name"], "SUCCESS")
        call = ros.service_calls[0]
        self.assertEqual(call["name"], LOWLEVEL_ACTION)
        self.assertEqual(call["type"], "software_msgs/srv/LowlevelAction")
        self.assertEqual(call["fields"]["target_state"], 1)
        self.assertEqual(call["fields"]["mode"], 4)
        self.assertIs(call["fields"]["pre_check"], False)
        self.assertEqual(call["fields"]["action_path"], "")
        self.assertEqual(call["fields"]["action_params_json"], "")

    def test_lie_down_requires_known_idle_posture(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=0),
                SM_STATUS: [sm()],
            },
            responses={LOWLEVEL_ACTION: ok_response()},
        )
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.lie_down,
            ros,
            {"precheck_timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertEqual(ros.service_calls, [])

    def test_safe_stop_uses_sequence_3_and_tolerates_transition(self):
        ros = self._ros(
            LOWLEVEL_ACTION, ACTION_REPORT, posture=3, motion_code=1
        )
        result = motion.safe_stop(
            ros, {"timeout_ms": 1000}, clock=FakeClock()
        )
        self.assertEqual(self.assert_completion(result), "completed_signal")
        self.assertEqual(result["mode"], motion.LOWLEVEL_MODE["SAFE_STOP_SEQUENCE"])
        self.assertEqual(result["mode"], 3)
        self.assertEqual(ros.service_calls[0]["fields"]["mode"], 3)

    def test_lowlevel_terminal_failure_is_rejected(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
        )
        ros.responses[LOWLEVEL_ACTION] = inject_after_service(
            ros,
            ACTION_REPORT,
            lambda fields: action_report(
                fields["req_id"], terminal=1, error_code=1003, reason="fail"
            ),
        )
        exc = self.assert_vbot_error(
            Code.SERVICE_REJECTED,
            motion.lie_down,
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertFalse(exc.retryable)
        self.assertEqual(len(ros.service_calls), 1)

    def test_lowlevel_head_report_with_same_req_id_is_protocol_error(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
        )
        ros.responses[LOWLEVEL_ACTION] = inject_after_service(
            ros,
            ACTION_REPORT,
            lambda fields: action_report(fields["req_id"], family=1),
        )
        self.assert_vbot_error(
            Code.PROTOCOL_ERROR,
            motion.lie_down,
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 500},
            clock=FakeClock(),
        )

    def test_lowlevel_missing_report_is_unknown(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11),
                SM_STATUS: [sm()],
            },
            responses={LOWLEVEL_ACTION: ok_response()},
        )
        exc = self.assert_vbot_error(
            Code.SERVICE_TIMEOUT,
            motion.safe_stop,
            ros,
            {"precheck_timeout_ms": 500, "timeout_ms": 300},
            clock=FakeClock(),
        )
        self.assertEqual(exit_code_for(exc), 124)
        self.assertEqual(len(ros.service_calls), 1)


# -- 头部角度 ------------------------------------------------------------


class HeadAngleTests(MotionTestBase):
    def _ros(self, response=None):
        return FakeRos(responses={HEAD_ACTION: response or ok_response()})

    def test_head_angle_request_fields(self):
        ros = self._ros()
        result = motion.head_angle(
            ros, {"pitch": 0.3, "yaw": -0.2, "req_id": "test-head-1"}
        )
        self.assertEqual(self.assert_completion(result), "commanded_only")
        self.assertEqual(result["target_angles"], [0.3, -0.2])
        call = ros.service_calls[0]
        self.assertEqual(call["name"], HEAD_ACTION)
        self.assertEqual(call["type"], "lowlevel_msg/srv/HeadAction")
        fields = call["fields"]
        self.assertEqual(fields["target_state"], 1)
        self.assertEqual(fields["mode"], motion.HEAD_MODE["ANGLE_CONTROL"])
        self.assertEqual(fields["target_angles"], [0.3, -0.2])
        self.assertEqual(fields["duration_ms"], 0)
        self.assertIs(fields["loop_enabled"], False)
        self.assertEqual(fields["playback_rate"], 1.0)
        self.assertEqual(fields["action_path"], "")
        self.assertEqual(fields["req_id"], "test-head-1")
        self.assertEqual(len(ros.sample_calls), 0)

    def test_head_angle_accepts_duration_and_rate(self):
        ros = self._ros()
        motion.head_angle(
            ros,
            {
                "pitch": 0.1,
                "yaw": 0.1,
                "duration_ms": 800,
                "loop_enabled": True,
                "playback_rate": 0.5,
            },
        )
        fields = ros.service_calls[0]["fields"]
        self.assertEqual(fields["duration_ms"], 800)
        self.assertIs(fields["loop_enabled"], True)
        self.assertEqual(fields["playback_rate"], 0.5)

    def test_head_angle_requires_pitch_and_yaw(self):
        ros = self._ros()
        self.assert_vbot_error(
            Code.BAD_REQUEST, motion.head_angle, ros, {"pitch": 0.1}
        )
        self.assertEqual(ros.service_calls, [])

    def test_head_angle_rejects_non_finite(self):
        ros = self._ros()
        for value in (float("nan"), float("inf"), "abc", True):
            self.assert_vbot_error(
                Code.BAD_REQUEST,
                motion.head_angle,
                ros,
                {"pitch": value, "yaw": 0.0},
            )
        self.assertEqual(ros.service_calls, [])

    def test_head_angle_rejects_bad_rate_and_duration(self):
        ros = self._ros()
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            motion.head_angle,
            ros,
            {"pitch": 0.1, "yaw": 0.1, "playback_rate": 0},
        )
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            motion.head_angle,
            ros,
            {"pitch": 0.1, "yaw": 0.1, "duration_ms": -2},
        )

    def test_head_angle_service_rejection(self):
        ros = self._ros(rejected_response(1002))
        exc = self.assert_vbot_error(
            Code.SERVICE_REJECTED,
            motion.head_angle,
            ros,
            {"pitch": 0.1, "yaw": 0.1},
        )
        self.assertFalse(exc.retryable)
        self.assertIn("INVALID_MODE", exc.message)
        self.assertEqual(len(ros.service_calls), 1)


# -- 唤醒 ----------------------------------------------------------------


class WakeTests(MotionTestBase):
    def test_wake_skips_service_when_already_awake(self):
        ros = FakeRos(
            samples={SM_STATUS: [sm(in_power_saving=False)]},
            responses={POWER_SAVING: ok_response()},
        )
        result = motion.wake(ros, clock=FakeClock())
        self.assertEqual(self.assert_completion(result), "observation_only")
        self.assertTrue(result["already_awake"])
        self.assertIsNone(result["service"])
        self.assertEqual(ros.service_calls, [])

    def test_wake_sends_setbool_false_and_waits_for_fresh_state(self):
        ros = FakeRos(
            samples={
                SM_STATUS: [
                    sm(in_power_saving=True, stamp_s=100),
                    sm(in_power_saving=False, stamp_s=101),
                ]
            },
            responses={POWER_SAVING: ok_response()},
        )
        result = motion.wake(ros, clock=FakeClock())
        self.assertEqual(self.assert_completion(result), "completed_signal")
        self.assertEqual(len(ros.service_calls), 1)
        call = ros.service_calls[0]
        self.assertEqual(call["name"], POWER_SAVING)
        self.assertEqual(call["type"], "std_srvs/srv/SetBool")
        self.assertEqual(call["fields"], {"data": False})
        self.assertEqual(call["timeout"], 5.0)
        self.assertFalse(result["state_after"]["in_power_saving"])

    def test_wake_still_in_power_saving_is_internal_error(self):
        ros = FakeRos(
            samples={SM_STATUS: [sm(in_power_saving=True, stamp_s=100)]},
            responses={POWER_SAVING: ok_response()},
        )
        exc = self.assert_vbot_error(
            Code.INTERNAL,
            motion.wake,
            ros,
            {"timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertFalse(exc.retryable)
        self.assertIn("POWER_SAVING", exc.message)

    def test_wake_without_fresh_state_is_unknown(self):
        ros = FakeRos(
            samples={SM_STATUS: [sm(in_power_saving=True, stamp_s=100)]},
            responses={POWER_SAVING: ok_response()},
        )
        ros.responses[POWER_SAVING] = lambda fields: (
            ros.samples.__setitem__(SM_STATUS, []),
            ok_response(),
        )[1]
        exc = self.assert_vbot_error(
            Code.SERVICE_TIMEOUT,
            motion.wake,
            ros,
            {"timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertFalse(exc.retryable)
        self.assertIn("结果未知", exc.message)

    def test_wake_service_rejection(self):
        ros = FakeRos(
            samples={SM_STATUS: [sm(in_power_saving=True)]},
            responses={POWER_SAVING: rejected_response(1002)},
        )
        exc = self.assert_vbot_error(
            Code.SERVICE_REJECTED,
            motion.wake,
            ros,
            {"timeout_ms": 500},
            clock=FakeClock(),
        )
        self.assertFalse(exc.retryable)
        self.assertEqual(len(ros.service_calls), 1)


# -- 速度指令 ------------------------------------------------------------


class VelocityCommandTests(MotionTestBase):
    def _ros(self, *, posture=1, power_saving=False):
        return FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=posture),
                SM_STATUS: [sm(in_power_saving=power_saving)],
            }
        )

    def test_velocity_command_publishes_20hz_then_zeroes(self):
        ros = self._ros()
        publisher = FakePublisher()
        sleeps = []
        result = motion.velocity_command(
            ros,
            {"linear_x": 0.2, "linear_y": -0.1, "angular_z": 0.4, "duration_ms": 200},
            publisher=publisher,
            clock=FakeClock(),
            sleep=sleeps.append,
        )
        self.assertEqual(self.assert_completion(result), "commanded_only")
        self.assertEqual(result["frames"], 4)
        self.assertEqual(result["zero_frames"], 8)
        self.assertEqual(len(publisher.messages), 12)
        self.assertEqual(publisher.liveliness, 12)
        self.assertEqual(len(sleeps), 10)
        for gap in sleeps:
            self.assertAlmostEqual(gap, 0.05)
        for message in publisher.messages[:4]:
            self.assertEqual(message["linear"]["x"], 0.2)
            self.assertEqual(message["linear"]["y"], -0.1)
            self.assertEqual(message["linear"]["z"], 0.0)
            self.assertEqual(message["angular"]["x"], 0.0)
            self.assertEqual(message["angular"]["y"], 0.0)
            self.assertEqual(message["angular"]["z"], 0.4)
        for message in publisher.messages[4:]:
            self.assertEqual(message, motion.ZERO_TWIST)
        self.assertFalse(publisher.closed)  # 注入的发布器不由本函数关闭

    def test_velocity_command_rejects_out_of_range(self):
        ros = FakeRos()
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            motion.velocity_command,
            ros,
            {"linear_x": 0.9},
            publisher=FakePublisher(),
        )
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            motion.velocity_command,
            ros,
            {"angular_z": 1.5},
            publisher=FakePublisher(),
        )
        self.assertEqual(ros.sample_calls, [])
        self.assertEqual(ros.service_calls, [])

    def test_velocity_command_requires_standing(self):
        ros = self._ros(posture=2)
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.velocity_command,
            ros,
            {"linear_x": 0.1},
            publisher=FakePublisher(),
            clock=FakeClock(),
        )

    def test_velocity_command_requires_not_power_saving(self):
        ros = self._ros(power_saving=True)
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED,
            motion.velocity_command,
            ros,
            {"linear_x": 0.1},
            publisher=FakePublisher(),
            clock=FakeClock(),
        )

    def test_velocity_command_rclpy_unavailable_is_explicit(self):
        ros = self._ros()
        exc = self.assert_vbot_error(
            Code.RCLPY_UNAVAILABLE,
            motion.velocity_command,
            ros,
            {"linear_x": 0.1},
            publisher_factory=_failing_publisher_factory,
            clock=FakeClock(),
        )
        self.assertEqual(exit_code_for(exc), EXIT_CODES[Code.RCLPY_UNAVAILABLE])


# -- 速度流 --------------------------------------------------------------


class VelocityStreamTests(MotionTestBase):
    def test_deadman_zeroes_after_200ms_without_new_setpoint(self):
        publisher = FakePublisher()
        stream = motion.VelocityStream(
            publisher, clock=FakeClock(start=0.0, step=1.0),
            sleep=lambda value: None,
        )
        stream.start(background=False)
        set_result = stream.set_velocity(0.3, -0.2, 0.5)
        set_at = set_result["set_at"]
        fresh = stream.publish_once(now=set_at + 0.1)
        self.assertEqual(fresh["linear_x"], 0.3)
        self.assertFalse(fresh["stale"])
        edge = stream.publish_once(now=set_at + 0.2)
        self.assertFalse(edge["stale"])
        stale = stream.publish_once(now=set_at + 0.201)
        self.assertTrue(stale["stale"])
        self.assertTrue(stale["deadman_tripped"])
        self.assertEqual(
            publisher.messages[-1], motion.ZERO_TWIST
        )

    def test_publish_once_before_setpoint_publishes_zero(self):
        publisher = FakePublisher()
        stream = motion.VelocityStream(publisher)
        stream.start(background=False)
        frame = stream.publish_once(now=0.0)
        self.assertTrue(frame["stale"])
        self.assertFalse(frame["deadman_tripped"])
        self.assertEqual(publisher.messages[-1], motion.ZERO_TWIST)

    def test_start_checks_standing_posture(self):
        ros = FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=1),
                SM_STATUS: [sm()],
            }
        )
        publisher = FakePublisher()
        stream = motion.VelocityStream(
            publisher, clock=FakeClock(), sleep=lambda value: None
        )
        status = stream.start(ros, background=False)
        self.assertTrue(status["running"])
        stream.publish_once()
        self.assertEqual(publisher.messages[-1], motion.ZERO_TWIST)

        lying = FakeRos(
            samples={
                STATUS: status_stream(10, 11, posture=2),
                SM_STATUS: [sm()],
            }
        )
        stream2 = motion.VelocityStream(
            FakePublisher(), clock=FakeClock(), sleep=lambda value: None
        )
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED, stream2.start, lying, background=False
        )

    def test_set_velocity_requires_running(self):
        stream = motion.VelocityStream(FakePublisher())
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED, stream.set_velocity, 0.1, 0.0, 0.0
        )

    def test_set_velocity_rejects_out_of_range_and_non_finite(self):
        stream = motion.VelocityStream(FakePublisher(), sleep=lambda value: None)
        stream.start(background=False)
        for values in ((0.6, 0.0, 0.0), (0.0, -0.6, 0.0), (0.0, 0.0, 1.1)):
            self.assert_vbot_error(
                Code.BAD_REQUEST, stream.set_velocity, *values
            )
        self.assert_vbot_error(
            Code.BAD_REQUEST, stream.set_velocity, float("nan"), 0.0, 0.0
        )
        self.assert_vbot_error(
            Code.BAD_REQUEST,
            stream.set_velocity,
            0.0,
            0.0,
            float("inf"),
        )

    def test_double_start_is_rejected(self):
        stream = motion.VelocityStream(FakePublisher())
        stream.start(background=False)
        self.assert_vbot_error(
            Code.PRECONDITION_FAILED, stream.start, background=False
        )
        stream.stop()

    def test_stop_sends_zero_frames_and_closes(self):
        publisher = FakePublisher()
        stream = motion.VelocityStream(publisher, sleep=lambda value: None)
        stream.start(background=False)
        stream.set_velocity(0.2, 0.0, 0.0)
        publisher.messages.clear()
        result = stream.stop()
        self.assertEqual(len(publisher.messages), motion.VELOCITY_STOP_FRAMES)
        for message in publisher.messages:
            self.assertEqual(message, motion.ZERO_TWIST)
        self.assertFalse(result["running"])
        self.assertTrue(result["closed"])
        self.assertFalse(publisher.closed)  # 注入的发布器不归流所有

    def test_stop_after_stop_is_idempotent(self):
        stream = motion.VelocityStream(FakePublisher(), sleep=lambda value: None)
        stream.start(background=False)
        stream.stop()
        result = stream.stop()
        self.assertTrue(result["closed"])

    def test_rclpy_unavailable_is_explicit(self):
        stream = motion.VelocityStream(
            publisher_factory=_failing_publisher_factory
        )
        exc = self.assert_vbot_error(
            Code.RCLPY_UNAVAILABLE, stream.start, background=False
        )
        self.assertEqual(exit_code_for(exc), 7)

    def test_status_reports_limits_and_counts(self):
        publisher = FakePublisher()
        stream = motion.VelocityStream(publisher, sleep=lambda value: None)
        stream.start(background=False)
        stream.publish_once(now=0.0)
        status = stream.status()
        self.assertTrue(status["running"])
        self.assertEqual(status["rate_hz"], 20)
        self.assertEqual(status["deadman_ms"], 200)
        self.assertEqual(status["frames"], 1)
        self.assertEqual(status["zero_frames"], 1)
        self.assertEqual(status["limits"], motion.VELOCITY_LIMITS)

    def test_background_thread_publishes_and_zeroes_on_stop(self):
        publisher = FakePublisher()
        stream = motion.VelocityStream(publisher, period_s=0.005)
        stream.start()
        stream.set_velocity(0.1, 0.0, 0.0)
        time.sleep(0.03)
        stream.stop()
        self.assertGreaterEqual(len(publisher.messages), 1)
        self.assertEqual(
            publisher.messages[-motion.VELOCITY_STOP_FRAMES :],
            [motion.ZERO_TWIST] * motion.VELOCITY_STOP_FRAMES,
        )
        self.assertTrue(
            any(
                message["linear"]["x"] == 0.1
                for message in publisher.messages
            )
        )


if __name__ == "__main__":
    unittest.main()
